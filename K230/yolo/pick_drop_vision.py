"""K230 按 H7 的抓放阶段运行相应的 KPU 模型。"""

import os
import time
from h7_pick_preview import (
    WIDTH, HEIGHT, PICK_U, PICK_V, WINDOW_U, WINDOW_V,
    SEARCH_MIN_U, SEARCH_MAX_U, SEARCH_MIN_V, SEARCH_MAX_V, FIFTH_SEARCH_MIN_V,
    VISION_LEASE_MS, SAMPLE_MS, OcclusionFilter, encode_payload,
)


OFF, PICK, DROP, FINAL_DROP, DROP_SCAN, FIFTH = b"V0", b"V1", b"V2", b"V3", b"V4", b"V5"
DROP_ALIGN = b"V6"
END_MODES = (DROP_SCAN, FINAL_DROP, DROP_ALIGN)
ALIGN_HALF_WIDTH = 10  # 终点黄线间距 20 像素，与 H7 的 FRAME_WINDOW_PX 同步。
TOP_GAP = 32
MODELS = {
    PICK: ("/sdcard/H7PICK/block_top_st5.kmodel", ["block_top"]),
    DROP: ("/sdcard/H7PICK/drop_zone.kmodel", ["drop_zone"]),
    FINAL_DROP: ("/sdcard/H7PICK/drop_visibility.kmodel",
                 ["full", "missing_top", "missing_bottom", "missing_left", "missing_right"]),
}


class VisionRequest:
    def __init__(self):
        self.mode = OFF
        self.tail = b""
        self.updated = 0
        self.tag = b""
        self.end_preview = False
        self.status = ""

    def model_mode(self, idle_drop_preview):
        if self.mode in END_MODES or (self.mode == OFF and self.end_preview):
            return FINAL_DROP
        if idle_drop_preview and self.mode in (OFF, DROP):
            return FINAL_DROP
        return DROP if self.mode == DROP else PICK

    def read(self, data, now):
        if data:
            lines = (self.tail + data).split(b"\n")
            self.tail = lines.pop()
            if len(self.tail) > 22:
                self.tail = b"?"
            for line in lines:
                command = line.rstrip(b"\r")
                if command in (OFF, PICK, DROP, FINAL_DROP, DROP_SCAN, FIFTH, DROP_ALIGN):
                    if command != self.mode:
                        self.tag = b""
                    if command != OFF:
                        self.end_preview = command in END_MODES
                    self.status = "PREVIEW" if command == OFF and self.end_preview else ""
                    self.mode, self.updated = command, now
                elif (self.mode == OFF and command[:1] == b"S" and 2 <= len(command) <= 21
                      and all(32 <= c <= 126 for c in command[1:])):
                    self.end_preview = True
                    self.status = command[1:].decode()
                elif (self.mode in (PICK, FIFTH, DROP_ALIGN) and len(command) == 9 and
                      command[:1] == b"T" and all(48 <= c <= 57 or 65 <= c <= 70 for c in command[1:])):
                    self.tag = command
        if self.mode != OFF and time.ticks_diff(now, self.updated) >= VISION_LEASE_MS:
            if self.end_preview:
                self.status = "LINK TIMEOUT"
            self.mode = OFF
            self.tag = b""
        return self.mode


def box_center(box):
    x, y, w, h = box
    return round(x + w / 2), round(y + h / 2)


def fully_in_frame(box):
    x, y, w, h = box
    return x > 5 and y > 5 and x + w < WIDTH - 5 and y + h < HEIGHT - 5


# HOME1 云台朝右：图像上、下、左、右分别对应车右、左、前、后。
EDGE_MOVE = ("", "R", "L", "F", "B")
MOVE_NAME = {"F": "FORWARD", "B": "BACK", "L": "LEFT", "R": "RIGHT"}


def red_planes(rgb):
    planes = []
    for i in range(3):
        plane = rgb[0, i, ::4, ::4] if len(rgb.shape) == 4 else rgb[i, ::4, ::4]
        planes.append(plane.copy().tobytes())
    return planes


def red_edges(rgb, box):
    return edge_scores(red_planes(rgb), box)


def edge_scores(planes, box, widths=None):
    """在检测框四边各取九段，容许预测框误差和红带倾斜。"""
    step = 4
    red, green, blue = planes
    def is_red(x, y):
        if not (0 <= x < WIDTH and 0 <= y < HEIGHT):
            return False
        pos = (y // step) * (WIDTH // step) + x // step
        r = red[pos]
        return r > 60 and r - green[pos] > 32 and r - blue[pos] > 30

    x, y, w, h = box
    scores = []
    for side in range(1, 5):
        horizontal = side <= 2
        depth = 36 if widths is not None else min(32, max(16, (h if horizontal else w) // 9))
        hits = 0
        samples = []
        for i in range(1, 10):
            u, v = x + w * i // 10, y + h * i // 10
            thickness = 0
            for delta in range(-16, depth + 1, step):
                if side == 1: point = (u, y + delta)
                elif side == 2: point = (u, y + h - delta)
                elif side == 3: point = (x + delta, v)
                else: point = (x + w - delta, v)
                if is_red(*point):
                    thickness += step
                    if widths is None:
                        break
            if thickness:
                hits += 1
            if widths is not None:
                samples.append(thickness)
        if widths is not None:
            samples.sort()
            widths.append(samples[4])
        scores.append(hits)
    return scores


def thin_band(planes):
    """只剩一条长红带时，用投影恢复宽高。孤立小红标不足以产生移车指令。"""
    red, green, blue = planes
    cols, rows = [0] * (WIDTH // 4), [0] * (HEIGHT // 4)
    for pos in range(len(red)):
        r = red[pos]
        if r > 60 and r - green[pos] > 32 and r - blue[pos] > 30:
            cols[pos % (WIDTH // 4)] += 1
            rows[pos // (WIDTH // 4)] += 1
    horizontal = max(rows) >= max(cols)
    along, across = (cols, rows) if horizontal else (rows, cols)
    # 排除短红标和远处无关红点。夹爪会在下边的红带上形成两个缺口。
    hits = [i for i, n in enumerate(across) if n >= 22]
    if not hits or hits[-1] - hits[0] > 10:
        return None
    start, end = hits[0] * 4, (hits[-1] + 1) * 4
    # 只量同一条带的长度，画面另一端可能同时出现短红色循迹标记。
    length = []
    for i in range(len(along)):
        if not along[i]:
            continue
        for j in hits:
            pos = j * (WIDTH // 4) + i if horizontal else i * (WIDTH // 4) + j
            r = red[pos]
            if r > 60 and r-green[pos] > 32 and r-blue[pos] > 30:
                length.append(i)
                break
    if len(length) < (34 if horizontal else 46):
        return None
    low, high = length[0] * 4, (length[-1] + 1) * 4
    if horizontal and 172 <= high-low <= 370:
        return low, start, high-low, end-start
    if not horizontal and 224 <= high-low <= 440:
        return start, low, end-start, high-low
    return None


def same_frame(a, b):
    """不同缺边类别可能框住同一红框；只合并高度重合的区域。"""
    x, y, w, h = a
    u, v, width, height = b
    overlap_w = max(0, min(x+w, u+width) - max(x, u))
    overlap_h = max(0, min(y+h, v+height) - max(y, v))
    return overlap_w * overlap_h >= .75 * min(w*h, width*height)


def check_drop_box(planes, box, predicted):
    """返回缺边、是否出画、是否只剩角落。没有足够红带证据时拒绝候选。"""
    if min(box[2:]) < 6:
        return None
    x, y, w, h = box
    possible_full = fully_in_frame(box) and 0.98*w < h < 1.60*w and w >= 150
    widths = [] if possible_full else None
    scores = edge_scores(planes, box, widths)
    missing = [i + 1 for i, score in enumerate(scores) if score < 5]
    gaps = (0, y, HEIGHT-y-h, x, WIDTH-x-w)
    vertical = 1 if y <= 10 else 2 if gaps[2] <= 10 else 0
    horizontal = 3 if x <= 10 else 4 if gaps[4] <= 10 else 0
    corner = bool(vertical and horizontal and w < 260 and h < 340)
    # 上边刚出画时红带仍可见，模型可能给出 full。只作为向右回找的证据。
    if (y <= 5 and x > 15 and gaps[4] > 15 and gaps[2] > 15 and not missing
            and w >= 150 and 0.98*w < h < 1.60*w):
        return 1, True, False
    if corner:
        # 两条边同时出画，先沿一个方向回找，下一帧再判断剩余缺边。
        side = vertical
        opposite_y = scores[1] if vertical == 1 else scores[0]
        opposite_x = scores[3] if horizontal == 3 else scores[2]
        valid = (min(w, h) >= 40 and min(opposite_y, opposite_x) >= 3
                 and max(opposite_y, opposite_x) >= 6 and min(scores) <= 4)
    elif h < .36*w or w < .24*h:
        # 5% 时短边只有约 14～18 px，同一条红带能同时命中两侧探针。
        flat = h < w
        side = vertical if flat else horizontal
        directions = (1, 2) if flat else (3, 4)
        if not side and len(missing) == 1 and missing[0] in directions:
            side = missing[0]
        if flat and not side and gaps[2] <= 60 and min(scores[:2]) <= 7:
            side = 2  # 夹爪会在画面下沿的红带中间造成缺口。
        if flat and not side and y <= 16:
            side = 1
        if not side and predicted in directions:
            side = predicted
        valid = (172 <= w <= 370 and max(scores[:2]) >= 5 if flat else
                 224 <= h <= 440 and max(scores[2:]) >= 5)
        if valid and not side:
            return None, False, False
    else:
        # 只遮挡约 5% 时仍看得到四边，但被挡红带会比对边明显窄。
        if possible_full and not missing:
            thin = [i+1 for i in range(4) if widths[i] < .68 * widths[i ^ 1]]
            side = thin[0] if len(thin) == 1 else 0
            valid = len(thin) <= 1
        else:
            side = missing[0] if len(missing) == 1 else predicted
            others = [score for i, score in enumerate(scores, 1) if i != side]
            valid = bool(side) and min(others) >= 2 and sum(n >= 5 for n in others) >= 2
    if not valid:
        return None
    clipped = side != 0 and (gaps[side] <= 15 or (side == 2 and h < .36*w and gaps[2] <= 60))
    if side == 1 and 15 < y <= TOP_GAP and min(scores[1:]) >= 4:
        # 检测框可能向内缩。核对两根竖边是否真的延伸到画面上沿，排除内部遮挡。
        border = edge_scores(planes, (x, 0, w, 16))
        clipped = min(border[2:]) >= 4
    return side, clipped, corner


def alignment_report(planes, box, key, seq, visible):
    """V6 只报告几何信息。H7 根据目标可见比例决定行驶方向。"""
    side, clipped, corner = key
    x, y, w, h = box
    u, v = box_center(box)
    if not side:
        edge = "F"
    elif not clipped:
        return b"N\n", None, "WAIT CLEAR FRAME"
    elif corner or side in (3, 4) or x <= 15 or x+w >= WIDTH-15:
        # 一侧竖边出画时先找回宽度，不能按残框的中心停车。
        edge = "L" if x <= 15 else "R"
    elif side == 1:
        edge = "T"
    elif visible < 36:
        # 只剩窄条时允许回找，不能作为到位证据。
        edge = "S"
    else:
        top, bottom, left, right = edge_scores(planes, box)
        # 刚从完整框移到下沿时仍可能看见部分底部红带，可继续引导，不能锁定。
        if (y <= 15 or y+h < HEIGHT-15 or top < 5 or min(left, right) < 4 or max(left, right) < 5
                or (bottom >= 5 and visible < 90) or not 180 <= w <= 370):
            return b"N\n", None, "CHECK BOTTOM EDGE"
        edge = "B"
    name = {"F":"FULL", "B":"BOTTOM", "T":"TOP", "L":"LEFT", "R":"RIGHT", "S":"STRIP"}[edge]
    payload = "D4,%d,%s,%d,%d" % (seq, edge, u, visible)
    return (encode_payload(payload).encode(), (u, v),
            "%s X%d %d%%" % (name, u, visible))


class DropGuide:
    def __init__(self):
        self.key = None
        self.count = 0
        self.best = 0
        self.reverse = False
        self.outline = None

    def read(self, rgb, result, seq, home1=True, aligning=False):
        boxes = result[0] if result else []
        self.outline = None
        planes = red_planes(rgb)
        order = list(range(len(boxes)))
        if len(boxes) > 1:
            order.sort(key=lambda i: result[2][i], reverse=True)
            first = boxes[order[0]]
            primary = order[0]
            for i in order[1:]:
                if result[2][i] >= .40 and not same_frame(first, boxes[i]):
                    self.key = None
                    return b"N\n", None, "MULTIPLE FRAMES"
                # 贴边的大框比内部红带子框保留了更多出画方向信息。
                if (primary == order[0] and result[2][i] >= .40 and fully_in_frame(first) and not fully_in_frame(boxes[i])
                        and boxes[i][2] * boxes[i][3] > first[2] * first[3]):
                    primary = i
            order.remove(primary)
            order.insert(0, primary)

        # KPU 有时会同时给出红角和包住它的大框，逐个复核，避免大框挡住真目标。
        key = None
        for i in order:
            box = tuple(int(n) for n in boxes[i])
            key = check_drop_box(planes, box, int(result[1][i]))
            if key is not None:
                break
        if key is None:
            # 无候选或候选只含短红标时，在整幅画面中检查长红带。
            box = thin_band(planes)
            if box:
                key = check_drop_box(planes, box, 0)
        if key is None:
            self.key = None
            return b"N\n", None, "CHECK RED EDGES" if boxes else "WAIT RED FRAME"
        self.outline = box
        side, clipped, corner = key
        if side is None:
            self.key = None
            return b"N\n", None, "RED STRIP - SIDE UNKNOWN"
        x, y, w, h = box
        # V6 全框与缺上沿的修正方向一致。两者切换时继续引导，不能计入缺下沿确认。
        vote = (0, False, False) if aligning and (not side or (side == 1 and clipped and not corner)) else key
        if vote != self.key:
            self.key, self.count, self.best, self.reverse = vote, 0, 0, False
        self.count = min(3, self.count + 1)
        if self.count < (2 if aligning else 3):
            return b"N\n", None, "CHECK RED FRAME"
        if not side:
            if aligning:
                return alignment_report(planes, box, key, seq, 100)
            u, v = box_center(box)
            return encode_payload("D1,%d,%d,%d" % (seq, u, v)).encode(), (u, v), "FULL (%d, %d)" % (u, v)
        if not home1:
            edge = ("TOP", "BOTTOM", "LEFT", "RIGHT")[side - 1]
            return encode_payload("D3,%d,%s" % (seq, edge[0])).encode(), None, "MISSING " + edge

        # HOME1 实拍完整框约 275×359，角落出画时两条边都缩短，按面积估算。
        if corner:
            fraction = w * h / (275 * 359)
        else:
            fraction = h / (1.29 * w) if side <= 2 else 1.29 * w / h
        visible = min(99, max(1, round(100 * fraction)))
        if aligning:
            return alignment_report(planes, box, key, seq, visible)
        self.best = max(visible, self.best)
        if not clipped and visible < self.best - 12:
            self.reverse = True
        direction = EDGE_MOVE[side]
        if self.reverse:
            direction = {"F":"B", "B":"F", "L":"R", "R":"L"}[direction]
        kind = "C" if clipped else "O"
        payload = "D2,%d,%s,%s,%d" % (seq, direction, kind, visible)
        return (encode_payload(payload).encode(), None,
                "%s %s  %d%%" % ("MOVE" if clipped else "TRY", MOVE_NAME[direction], visible))


def observation(result, mode, sequence):
    dropping = mode == DROP
    candidates = result[0] if result else []
    waiting = "WAIT RED FRAME" if dropping else "WAIT BLOCK"
    # 先排除不可能是物块的框。保留贴边小框，置信度必须跟随原检测框。
    edge_score = 0.0
    if mode in (FIFTH, OFF):
        valid = [i for i, box in enumerate(candidates)
                 if 24 <= box[2] <= 115 and 24 <= box[3] <= 140]
        if len(valid) == 1:
            edge_score = result[2][valid[0]]
        candidates = [candidates[i] for i in valid]
    # 第五站在图像边缘只引导回到视野。位置完整且已入窗的目标继续走 P1。
    if edge_score >= 0.60:
        box = candidates[0]
        x, y, w, h = (int(n) for n in box)
        u, v = box_center(box)
        direction = None
        if y + h >= HEIGHT - 12 and (not fully_in_frame(box) or v > PICK_V + WINDOW_V):
            direction = "L"
        elif x <= 12:
            direction = "F"
        elif x + w >= WIDTH - 12:
            direction = "B"
        elif y <= 12 or v < FIFTH_SEARCH_MIN_V:
            direction = "R"
        if direction:
            # O2 的方向按右侧相机定义，H7 会按抓取侧映射。颜色 0 表示未分类。
            return encode_payload("O2,%d,0,%s" % (sequence, direction)).encode(), (u, v), "EDGE " + direction
    if not dropping:
        min_v = SEARCH_MIN_V if mode == PICK else FIFTH_SEARCH_MIN_V
        inside_search = []
        for box in candidates:
            u, v = box_center(box)
            if SEARCH_MIN_U <= u <= SEARCH_MAX_U and min_v <= v <= SEARCH_MAX_V:
                inside_search.append(box)
        candidates = inside_search
    if len(candidates) != 1:
        return b"N\n", None, "MULTIPLE TARGETS" if len(candidates) > 1 else waiting

    box = candidates[0]
    _, _, w, h = box
    if not fully_in_frame(box) or (not dropping and not (50 <= w <= 115 and 60 <= h <= 140)):
        return b"N\n", None, waiting
    u, v = box_center(box)
    if dropping:
        payload = "D1,%d,%d,%d" % (sequence, u, v)
        label = "FULL"
    else:
        du, dv = u - PICK_U, v - PICK_V
        inside = abs(du) <= WINDOW_U and abs(dv) <= WINDOW_V
        # 物块模型只检测顶面。颜色字段 0 表示未测颜色。
        payload = "P1,%d,0,%d,%d,%d" % (sequence, du, dv, int(inside))
        label = "PICK"
    return encode_payload(payload).encode(), (u, v), "%s (%d, %d)" % (label, u, v)


def show(overlay, dropping, center, banner, outline=None, aligning=False):
    overlay.clear()
    if outline is not None:
        x, y, w, h = (int(n) for n in outline)
        overlay.draw_rectangle(x, y, w, h, color=(0, 220, 170), thickness=2)
    if aligning:
        for x in (WIDTH//2 - ALIGN_HALF_WIDTH, WIDTH//2 + ALIGN_HALF_WIDTH):
            overlay.draw_line(x, 30, x, HEIGHT-1, color=(255, 225, 30), thickness=1)
    elif not dropping:
        overlay.draw_rectangle(PICK_U - WINDOW_U, PICK_V - WINDOW_V,
                               2 * WINDOW_U + 1, 2 * WINDOW_V + 1,
                               color=(255, 225, 30), thickness=1)
    if center is not None:
        u, v = center
        overlay.draw_line(u - 8, v, u + 8, v, color=(0, 255, 0), thickness=2)
        overlay.draw_line(u, v - 8, u, v + 8, color=(0, 255, 0), thickness=2)
    overlay.draw_rectangle(0, 0, WIDTH, 30, color=(14, 23, 31), fill=True)
    overlay.draw_string_advanced(8, 3, 23, banner, color=(255, 255, 255))


def run(preview="lcd", on_ready=None, frames=None, idle_drop_preview=True):
    import image
    from libs.YOLO import YOLOv8
    from media.display import Display
    from media.media import MediaManager
    from media.sensor import CAM_CHN_ID_0, CAM_CHN_ID_1, Sensor
    from ybUtils.YbUart import YbUart

    if preview not in ("lcd", "ide"):
        raise ValueError("preview must be lcd or ide")
    sensor = Sensor(width=1920, height=1080, fps=60)
    sensor_on = display_on = media_on = False
    model = None
    try:
        sensor.reset()
        sensor.set_framesize(width=WIDTH, height=HEIGHT, chn=CAM_CHN_ID_0)
        sensor.set_pixformat(Sensor.YUV420SP, chn=CAM_CHN_ID_0)
        sensor.set_framesize(width=WIDTH, height=HEIGHT, chn=CAM_CHN_ID_1)
        sensor.set_pixformat(Sensor.RGBP888, chn=CAM_CHN_ID_1)
        ide = preview == "ide"
        Display.init(Display.VIRT if ide else Display.ST7701, width=WIDTH, height=HEIGHT, to_ide=ide)
        display_on = True
        Display.bind_layer(**sensor.bind_info(chn=CAM_CHN_ID_0), layer=Display.LAYER_VIDEO1)
        MediaManager.init()
        media_on = True
        overlay = image.Image(WIDTH, HEIGHT, image.ARGB8888)
        sensor.run()
        sensor_on = True
        uart = YbUart(baudrate=115200).uart
        uart.write(b"N\n")
        request = VisionRequest()
        edge_filter = OcclusionFilter()
        previous_capture = None
        active_model = None
        sequence = 0
        processed = 0
        while frames is None or processed < frames:
            os.exitpoint()
            start = time.ticks_ms()
            mode = request.read(uart.read(), start)
            capture = (mode, request.tag)
            if mode in (PICK, FIFTH):
                idle_drop_preview = False
            # v2.3 在最后一次松爪后一直续约 V2。手摆 HOME1 并重启相机时也要能预览半框。
            model_mode = request.model_mode(idle_drop_preview)
            dropping = model_mode != PICK
            if active_model != model_mode:
                if model is not None:
                    previous, model = model, None
                    previous.deinit()
                    del previous
                path, labels = MODELS[model_mode]
                model = YOLOv8(task_type="detect", mode="video", kmodel_path=path, labels=labels,
                               rgb888p_size=[WIDTH, HEIGHT], model_input_size=[320, 320],
                               display_size=[WIDTH, HEIGHT], conf_thresh=.18 if model_mode == FINAL_DROP else .40,
                               max_boxes_num=5)
                model.config_preprocess()
                active_model = model_mode
                print("VISION_MODEL", labels[0])

            if capture != previous_capture:
                if not (previous_capture and previous_capture[0] == DROP_SCAN and mode == FINAL_DROP):
                    drop_guide = DropGuide()
                edge_filter = OcclusionFilter()
                if request.tag:
                    # Drain the sensor's six output buffers once per ready marker.
                    for _ in range(6):
                        sensor.snapshot(chn=CAM_CHN_ID_1)
                previous_capture = capture
            frame = sensor.snapshot(chn=CAM_CHN_ID_1)
            rgb = frame.to_numpy_ref()
            result = model.run(rgb)
            sequence = (sequence + 1) & 65535
            aligning = mode == DROP_ALIGN or (mode == OFF and request.end_preview)
            if model_mode == FINAL_DROP:
                packet, center, banner = drop_guide.read(rgb, result, sequence, mode != DROP_SCAN, aligning)
            else:
                packet, center, banner = observation(result, mode, sequence)
            request.read(uart.read(), time.ticks_ms())
            if (request.mode, request.tag) != capture:
                continue
            packet, banner = edge_filter.update(packet.decode(), banner)
            if request.tag and packet != "N\n":
                packet = encode_payload(request.tag.decode() + "," + packet.split("*", 1)[0])
            outline = drop_guide.outline if model_mode == FINAL_DROP else None
            if mode == OFF and request.status:
                banner = request.status + " | " + banner
            show(overlay, dropping, center, banner, outline, aligning)
            Display.show_image(overlay, 0, 0, Display.LAYER_OSD3)
            if mode != OFF:
                # V2 仍只上报完整中心。只有知道已回 HOME1 的 V3 接收方能使用车体方向。
                uart.write(b"N\n" if mode == DROP and packet.startswith("D2,") else packet.encode())
            if processed == 0 and on_ready is not None:
                on_ready()
            processed += 1
            remaining = SAMPLE_MS - time.ticks_diff(time.ticks_ms(), start)
            while remaining > 0:
                time.sleep_ms(min(10, remaining))
                now = time.ticks_ms()
                request.read(uart.read(), now)
                if (request.mode, request.tag) != capture:
                    break
                remaining = SAMPLE_MS - time.ticks_diff(now, start)
    finally:
        if model is not None:
            model.deinit()
        if sensor_on:
            sensor.stop()
        if display_on:
            Display.deinit()
        if media_on:
            MediaManager.deinit()


if __name__ == "__main__":
    run(preview="ide")
