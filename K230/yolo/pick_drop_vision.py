"""K230 按 H7 的抓放阶段运行相应的 KPU 模型。"""

import os
import time
from h7_pick_preview import (
    WIDTH, HEIGHT, PICK_U, PICK_V, WINDOW_U, WINDOW_V,
    SEARCH_MIN_U, SEARCH_MAX_U, SEARCH_MIN_V, SEARCH_MAX_V, FIFTH_SEARCH_MIN_V,
    VISION_LEASE_MS, SAMPLE_MS, OcclusionFilter, encode_payload,
)


OFF, PICK, DROP, FIFTH = b"V0", b"V1", b"V2", b"V5"
MODELS = {
    False: ("/sdcard/H7PICK/block_top_st5.kmodel", "block_top"),
    True: ("/sdcard/H7PICK/drop_zone.kmodel", "drop_zone"),
}


class VisionRequest:
    def __init__(self):
        self.mode = OFF
        self.tail = b""
        self.updated = 0
        self.tag = b""

    def read(self, data, now):
        if data:
            lines = (self.tail + data).split(b"\n")
            self.tail = lines.pop()
            if len(self.tail) > 10:
                self.tail = b"?"
            for line in lines:
                command = line.rstrip(b"\r")
                if command in (OFF, PICK, DROP, FIFTH):
                    if command != self.mode:
                        self.tag = b""
                    self.mode, self.updated = command, now
                elif (self.mode in (PICK, FIFTH) and len(command) == 9 and
                      command[:1] == b"T" and all(48 <= c <= 57 or 65 <= c <= 70 for c in command[1:])):
                    self.tag = command
        if self.mode != OFF and time.ticks_diff(now, self.updated) >= VISION_LEASE_MS:
            self.mode = OFF
            self.tag = b""
        return self.mode


def box_center(box):
    x, y, w, h = box
    return round(x + w / 2), round(y + h / 2)


def fully_in_frame(box):
    x, y, w, h = box
    return x > 5 and y > 5 and x + w < WIDTH - 5 and y + h < HEIGHT - 5


def observation(result, mode, sequence):
    dropping = mode == DROP
    candidates = result[0] if result else []
    waiting = "WAIT RED FRAME" if dropping else "WAIT BLOCK"
    # 第五站在图像边缘只引导回到视野。位置完整且已入窗的目标继续走 P1。
    if mode in (FIFTH, OFF) and len(candidates) == 1:
        box = candidates[0]
        x, y, w, h = (int(n) for n in box)
        u, v = box_center(box)
        direction = None
        if 24 <= w <= 115 and 24 <= h <= 140 and result[2][0] >= 0.60:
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
        label = "DROP"
    else:
        du, dv = u - PICK_U, v - PICK_V
        inside = abs(du) <= WINDOW_U and abs(dv) <= WINDOW_V
        # 物块模型只检测顶面。颜色字段 0 表示未测颜色。
        payload = "P1,%d,0,%d,%d,%d" % (sequence, du, dv, int(inside))
        label = "PICK"
    return encode_payload(payload).encode(), (u, v), "%s (%d, %d)" % (label, u, v)


def show(overlay, dropping, center, banner):
    overlay.clear()
    if not dropping:
        overlay.draw_rectangle(PICK_U - WINDOW_U, PICK_V - WINDOW_V,
                               2 * WINDOW_U + 1, 2 * WINDOW_V + 1,
                               color=(255, 225, 30), thickness=1)
    if center is not None:
        u, v = center
        overlay.draw_line(u - 8, v, u + 8, v, color=(0, 255, 0), thickness=2)
        overlay.draw_line(u, v - 8, u, v + 8, color=(0, 255, 0), thickness=2)
    overlay.draw_rectangle(0, 0, WIDTH, 30, color=(14, 23, 31), fill=True)
    overlay.draw_string_advanced(8, 3, 23, banner, color=(255, 255, 255))


def run(preview="lcd", on_ready=None, frames=None):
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
        active_drop = None
        sequence = 0
        processed = 0
        while frames is None or processed < frames:
            os.exitpoint()
            start = time.ticks_ms()
            mode = request.read(uart.read(), start)
            capture = (mode, request.tag)
            dropping = mode == DROP
            if active_drop != dropping:
                if model is not None:
                    previous, model = model, None
                    previous.deinit()
                    del previous
                path, label = MODELS[dropping]
                model = YOLOv8(task_type="detect", mode="video", kmodel_path=path, labels=[label],
                               rgb888p_size=[WIDTH, HEIGHT], model_input_size=[320, 320],
                               display_size=[WIDTH, HEIGHT], conf_thresh=0.40, max_boxes_num=5)
                model.config_preprocess()
                active_drop = dropping
                print("VISION_MODEL", label)

            if capture != previous_capture:
                edge_filter = OcclusionFilter()
                if request.tag:
                    # Drain the sensor's six output buffers once per ready marker.
                    for _ in range(6):
                        sensor.snapshot(chn=CAM_CHN_ID_1)
                previous_capture = capture
            frame = sensor.snapshot(chn=CAM_CHN_ID_1)
            result = model.run(frame.to_numpy_ref())
            request.read(uart.read(), time.ticks_ms())
            if (request.mode, request.tag) != capture:
                continue
            sequence = (sequence + 1) & 65535
            packet, center, banner = observation(result, mode, sequence)
            packet, banner = edge_filter.update(packet.decode(), banner)
            if request.tag and packet != "N\n":
                packet = encode_payload(request.tag.decode() + "," + packet.split("*", 1)[0])
            show(overlay, dropping, center, banner)
            Display.show_image(overlay, 0, 0, Display.LAYER_OSD3)
            if mode != OFF:
                uart.write(packet.encode())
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
