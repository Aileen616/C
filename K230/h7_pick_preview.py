"""K230 夹爪相机。默认输出右侧示教点的像素偏差，可切回标定板模式。"""
import math
import os
import time
try:
    import ujson as json
except ImportError:
    import json

WIDTH, HEIGHT = 640, 480
CARD = "/sdcard"
CAL_IDS = (0, 1, 2, 4)
EXTRA_ID = 5
TAG_HALF_MM = 10.8
MAX_CHECK_ERROR = 4.0


# ---- 第 1 步：标定像素坐标到机械臂 XY 的映射 ----
def center(corners):
    """取两条对角线的交点作为标签或矩形在图像中的中心。"""
    (x, y), (u, v), (a, b), (c, d) = corners
    rx, ry, sx, sy = a-x, b-y, c-u, d-v
    cross = rx*sy - ry*sx
    if abs(cross) < 1e-6:
        raise ValueError("collapsed quadrilateral")
    t = ((u-x)*sy - (v-y)*sx) / cross
    return x+t*rx, y+t*ry


def project(h, u, v):
    u, v = u/WIDTH, v/HEIGHT
    w = h[6]*u + h[7]*v + 1.0
    if abs(w) < 1e-6:
        raise ValueError("projective singularity")
    return (h[0]*u+h[1]*v+h[2])/w, (h[3]*u+h[4]*v+h[5])/w


def homography(pixels, points):
    """用带主元选择的消元法求 8 个单应矩阵系数。"""
    rows = []
    for (u, v), (x, y) in zip(pixels, points):
        u, v = u/WIDTH, v/HEIGHT
        rows.append([u, v, 1., 0., 0., 0., -u*x, -v*x, x])
        rows.append([0., 0., 0., u, v, 1., -u*y, -v*y, y])
    for col in range(8):
        pivot = max(range(col, 8), key=lambda r: abs(rows[r][col]))
        rows[col], rows[pivot] = rows[pivot], rows[col]
        value = rows[col][col]
        if abs(value) < 1e-7:
            raise ValueError("calibration anchors are degenerate")
        rows[col] = [entry/value for entry in rows[col]]
        for r in range(8):
            if r != col:
                k = rows[r][col]
                rows[r] = [a-k*b for a, b in zip(rows[r], rows[col])]
    return [row[-1] for row in rows]


def squared_distance(p, q):
    return (p[0]-q[0])**2 + (p[1]-q[1])**2


def calibration_error(h, tags, anchors):
    """用未参与拟合的标签角点核对投影误差。"""
    largest = 0.
    for tag_id in CAL_IDS:
        x, y = anchors[tag_id]
        quadrants = set()
        for corner in tags[tag_id]:
            xx, yy = project(h, *corner)
            dx, dy = xx-x, yy-y
            quadrants.add((dx > 0, dy > 0))
            corner_error = math.sqrt((abs(dx)-TAG_HALF_MM)**2 + (abs(dy)-TAG_HALF_MM)**2)
            largest = max(largest, corner_error)
        if len(quadrants) != 4:
            raise ValueError("invalid tag corners")
    if EXTRA_ID in tags:
        largest = max(largest, math.sqrt(
            squared_distance(project(h, *center(tags[EXTRA_ID])), anchors[EXTRA_ID])))
    return largest


def read_tags(frame, family, calibration=False):
    tags = {tag.id(): tag.corners()
            for tag in frame.find_apriltags(families=family) if tag.hamming() == 0}
    if calibration and not all(i in tags for i in CAL_IDS):
        # 全画面找不齐标签时，再分成四个有重叠的区域查找。
        w, h = frame.width(), frame.height()
        mx, my = w//2, h//2
        for x, y in ((0,0),(mx-64,0),(0,my-64),(mx-64,my-64)):
            roi = (x, y, min(mx+64, w-x), min(my+64, h-y))
            for tag in frame.find_apriltags(roi=roi, families=family):
                if tag.hamming() == 0 and tag.id() not in tags:
                    tags[tag.id()] = tag.corners()
    return tags

def encode_payload(payload):
    crc = 0
    for ch in payload:
        crc ^= ord(ch)
        for _ in range(8):
            crc = ((crc << 1) ^ (0x07 if crc & 0x80 else 0)) & 0xff
    return "%s*%02X\n" % (payload, crc)

PREVIEW = "ide"  # 板载屏用 lcd，仅在 CanMV IDE 预览时用 ide。
PIXEL_PICK = True
# 640×480，HOME (180,155,105,0) 观察。粉块留在夹取位 (180,160,110,50)，取 24 帧质心中位数。
PICK_U, PICK_V = 317, 399
# 完整目标质心的搜索区。触边的候选另作遮挡引导。
SEARCH_MIN_U, SEARCH_MAX_U = 25, WIDTH-25
SEARCH_MIN_V, SEARCH_MAX_V = 195, 465
# 第五站右转后，实测粉块质心可高至第 97 行，绿块质心约在第 171 行。
FIFTH_SEARCH_MIN_V = 80
# 仅此窗口允许闭爪流程开始。
WINDOW_U, WINDOW_V = 16, 16
# 完整物块须同时满足外形、实际着色像素数和填充率。示教外框约 80×98。
MIN_PICK_PIXELS = 1800
MIN_PICK_FILL = 0.45
VISION_LEASE_MS = 1000
AUTO_AREA_ONLY = True
# 在当前停车观察姿态下采集新矩阵，独立保存到 H7 专用文件。
DISPLAY_FPS = 60
IDE_JPEG_QUALITY = 75
P72_FORCE_CALIBRATION = False
P72_CAL_FILE = CARD + "/h7_pick_calibration.json"
SAMPLE_MS = 140
MAX_SHIFT_PX = 3.0
CAL_FRAMES = 6
# 在 HOME1 标定。纸上 +Y 始终朝观察方向，两侧共用相机到纸面的映射。
# 填标定图近边中点沿 +Y 到主转轴的实测距离。纸面与方块顶面同高。
BOARD_NEAR_Y_MM = 150
P72_ANCHORS = {
    0: (-80, BOARD_NEAR_Y_MM + 20),
    1: (80, BOARD_NEAR_Y_MM + 20),
    2: (80, BOARD_NEAR_Y_MM + 130),
    4: (0, BOARD_NEAR_Y_MM + 110),
    5: (-80, BOARD_NEAR_Y_MM + 130),
}
# 取货区边界仍以主转轴为基准。
CAL_WIDTH_MM = 200
CAL_NEAR_Y_MM = 100
CAL_FAR_Y_MM = 350

# 来自短臂交接包的视觉观察区域，单位 mm。
OBSERVE_BOUNDS = (-120, -4, 107, 190)
PICK_HOMES = (1,)


def pick_area_bounds(home):
    return OBSERVE_BOUNDS

def on_calibration_plane(x, y):
    return abs(x) <= CAL_WIDTH_MM / 2 and CAL_NEAR_Y_MM <= y <= CAL_FAR_Y_MM

def in_pick_area_auto(x, y, home, margin=0):
    min_x, max_x, min_y, max_y = pick_area_bounds(home)
    return (min_x - margin <= x <= max_x + margin and
            min_y - margin <= y <= max_y + margin)


def fit_sample(tags, samples):
    """拟合一组稳定的标定帧，角点及可见的 ID 5 独立核验。"""
    if not all(tag_id in tags for tag_id in P72_ANCHORS):
        samples.clear()
        return None
    world = [P72_ANCHORS[tag_id] for tag_id in CAL_IDS]
    try:
        pixels = [center(tags[tag_id]) for tag_id in CAL_IDS]
        trial = homography(pixels, world)
        if calibration_error(trial, tags, P72_ANCHORS) > MAX_CHECK_ERROR:
            samples.clear()
            return None
        if samples and any(squared_distance(p, q) > MAX_SHIFT_PX**2
                           for p, q in zip(pixels, samples[0])):
            samples.clear()
        samples.append(pixels)
        if len(samples) < CAL_FRAMES:
            return None
        average = [(sum(p[0] for p in points)/CAL_FRAMES, sum(p[1] for p in points)/CAL_FRAMES)
                   for points in zip(*samples)]
        fitted = homography(average, world)
        error = calibration_error(fitted, tags, P72_ANCHORS)
        if error <= MAX_CHECK_ERROR:
            return fitted, error
    except ValueError:
        pass
    samples.clear()
    return None


YELLOW_CORE_THRESHOLD = (38, 99, -24, 7, 34, 85)
ORANGE_THRESHOLD = (26, 99, 24, 75, 24, 83)
BLUE_FALLBACK_THRESHOLD = (28, 82, -17, 7, -58, -15)
COLOR_PROFILES = (
    ("PURPLE", (18, 78, 8, 50, -75, -20), (162, 124, 255)),
    ("YELLOW", (26, 99, -24, 7, 26, 85), (255, 230, 76)),
    ("BLUE", (28, 69, -17, 7, -58, -18), (74, 184, 255)),
    ("GREEN", (26, 95, -68, -21, 13, 74), (65, 255, 107)),
    ("PINK", (26, 99, 14, 65, -19, 35), (255, 146, 195)),
)
COLOR_IDS = {name: index + 1 for index, (name, _, _) in enumerate(COLOR_PROFILES)}
CUBE_MM = 35.
ESTIMATED_LENS_TO_TOP_MM = 280.
AXES = tuple((math.cos(math.radians(a)), math.sin(math.radians(a)))
             for a in range(0, 90, 5))


def inverse_map(h):
    a, b, c, d, e, f, g, i = h
    return (e-f*i, c*i-b, b*f-c*e, f*g-d, a-c*g, c*d-a*f,
            d*i-e*g, b*g-a*i, a*e-b*d)


def p72_calibration_from_inverse(inverse):
    if len(inverse) != 9 or not all(math.isfinite(value) for value in inverse):
        raise ValueError("invalid P72 calibration coefficients")
    a, b, c, d, e, f, g, j, k = inverse
    norm = a*e-b*d
    if norm == 0:
        raise ValueError("singular P72 calibration")
    h = [(e*k-f*j)/norm, (c*j-b*k)/norm, (b*f-c*e)/norm,
         (f*g-d*k)/norm, (a*k-c*g)/norm, (c*d-a*f)/norm,
         (d*j-e*g)/norm, (b*g-a*j)/norm]
    for x, y in P72_ANCHORS.values():
        u, v = image_pixel(inverse, x, y)
        xx, yy = project(h, u, v)
        if not (0 <= u < WIDTH and 0 <= v < HEIGHT and abs(xx-x) < .1 and abs(yy-y) < .1):
            raise ValueError("P72 calibration does not round trip inside the image")
    return h, inverse


def save_p72_calibration(inverse):
    temp = P72_CAL_FILE + ".tmp"
    backup = P72_CAL_FILE + ".bak"
    with open(temp, "w") as config:
        json.dump({"version": 2, "size": [WIDTH, HEIGHT], "board_near_y": BOARD_NEAR_Y_MM,
                   "inverse": inverse}, config)
    try:
        os.stat(P72_CAL_FILE)
    except OSError:
        pass
    else:
        try:
            os.remove(backup)
        except OSError:
            pass
        os.rename(P72_CAL_FILE, backup)
    os.rename(temp, P72_CAL_FILE)
    print("P72 CALIBRATION SAVED | " + P72_CAL_FILE)


def load_p72_calibration():
    if P72_FORCE_CALIBRATION:
        return None
    for path in (P72_CAL_FILE, P72_CAL_FILE + ".bak"):
        try:
            with open(path) as config:
                saved = json.load(config)
            if (saved["version"] == 2 and saved["size"] == [WIDTH, HEIGHT] and
                    saved["board_near_y"] == BOARD_NEAR_Y_MM):
                calibration = p72_calibration_from_inverse(saved["inverse"])
                print("P72 CALIBRATION LOADED | " + path)
                return calibration
        except (OSError, ValueError, KeyError, TypeError, ZeroDivisionError):
            pass
    return None


def p72_projection(h, inverse):
    print("CALIBRATION MAP %d %d %s" %
          (WIDTH, HEIGHT, " ".join("%.10g" % value for value in inverse)))
    outlines = {home: report_short_arm_projection(inverse, home) for home in PICK_HOMES}
    return (inverse, camera_foot(h, inverse)), outlines


def image_pixel(inverse, x, y):
    a, b, c, d, e, f, g, j, k = inverse
    depth = g*x+j*y+k
    return WIDTH*(a*x+b*y+c)/depth, HEIGHT*(d*x+e*y+f)/depth


def report_short_arm_projection(inverse, home):
    # 用半对角线扩张中心区，检查任意转角的 35 mm 方块顶面。
    pad = CUBE_MM / math.sqrt(2)
    min_x, max_x, min_y, max_y = pick_area_bounds(home)
    corners = ((min_x, min_y), (max_x, min_y), (max_x, max_y), (min_x, max_y))
    bounds = [(x, y) for x in (min_x-pad, max_x+pad) for y in (min_y-pad, max_y+pad)]
    g, j, k = inverse[-3:]
    depths = [g*x+j*y+k for x, y in bounds]
    if min(depths) <= 0 <= max(depths):
        print("SHORT ARM ROI | HOME%d | projection crosses horizon" % home)
        return ()
    pixels = [image_pixel(inverse, x, y) for x, y in corners]
    us, vs = zip(*pixels)
    in_view = all(5 <= u < WIDTH - 5 and 5 <= v < HEIGHT - 5
                  for u, v in (image_pixel(inverse, x, y) for x, y in bounds))
    print("SHORT ARM ROI | HOME%d | pixels %s | bounds %.1f x %.1f px | 35 mm top face %s" %
          (home, " ".join("(%.1f, %.1f)" % p for p in pixels), max(us)-min(us), max(vs)-min(vs),
           "IN VIEW" if in_view else "CLIPPED OR WITHIN 5 PX OF EDGE"))
    rounded = tuple((round(u), round(v)) for u, v in pixels)
    if all(0 <= u < WIDTH and 0 <= v < HEIGHT for u, v in rounded):
        return rounded
    return ()


def camera_foot(h, inverse):
    x, y = project(h, WIDTH/2, HEIGHT/2)
    g, j, k = inverse[-3:]
    depth = g*x+j*y+k
    gx, gy = g/depth, j/depth
    gradient = math.sqrt(gx*gx+gy*gy)
    if gradient < 1e-7:
        return x, y
    tilt = math.asin(min(0.96, 2*ESTIMATED_LENS_TO_TOP_MM*gradient))/2
    shift = ESTIMATED_LENS_TO_TOP_MM*math.tan(tilt)/gradient
    return x-shift*gx, y-shift*gy


def outline(points):
    points.sort()
    sides = []
    for direction in (points, reversed(points)):
        side = []
        for p in direction:
            while len(side) >= 2:
                a, b = side[-2:]
                if (b[0]-a[0])*(p[1]-a[1]) > (b[1]-a[1])*(p[0]-a[0]):
                    break
                side.pop()
            side.append(p)
        sides.extend(side[:-1])
    return sides


def fit_cube_outline(hull, foot):
    cx, cy = foot
    half = CUBE_MM/2
    shrink = ESTIMATED_LENS_TO_TOP_MM/(ESTIMATED_LENS_TO_TOP_MM+CUBE_MM)
    best = None
    for cosine, sine in AXES:
        for scale in (1., shrink):
            inverse_scale = 1/scale
            errors, locations = [], []
            for u, v in ((cosine, sine), (-sine, cosine)):
                seen = [x*u+y*v for x, y in hull]
                low, high = min(seen), max(seen)
                camera = cx*u+cy*v
                lower_center = max(low, (low-(1-scale)*camera)*inverse_scale)+half
                upper_center = min(high, (high-(1-scale)*camera)*inverse_scale)-half
                errors.append((lower_center-upper_center)**2)
                locations.append((lower_center+upper_center)/2)
            error = math.sqrt(sum(errors))
            if scale == 1.:
                error += 0.8  # Whole-cube model is preferred when both fit similarly.
            if best is None or error < best[0]:
                m, n = locations
                best = (error, m*cosine-n*sine, m*sine+n*cosine, cosine, sine)
    return best


COLOR_RECIPES = tuple((name, [threshold, BLUE_FALLBACK_THRESHOLD] if name == "BLUE"
                       else [threshold, ORANGE_THRESHOLD] if name == "PINK" else [threshold], rgb)
                      for name, threshold, rgb in COLOR_PROFILES)
SCAN_PROFILES = tuple((name, band) for name, bands, _ in COLOR_RECIPES for band in bands)
SCAN_THRESHOLDS = [band for _, band in SCAN_PROFILES]


def clipped_box(box):
    x, y, w, h = box
    # 给二值形态学处理后收缩的边缘留出余量。
    return x <= 5 or y <= 5 or x+w >= WIDTH-5 or y+h >= HEIGHT-5


def plausible_box(box, pixels, for_pick=False):
    x, y, w, height = box
    # 示教模式保留窄残片，交给上层报告遮挡；滤掉孤立噪点。
    return ((5 if for_pick else 16) <= min(w, height) <= max(w, height) <= 155
            and (for_pick or pixels >= w*height*0.30)
            and (for_pick or (x >= 2 and y >= 2 and x+w < WIDTH-2 and y+height < HEIGHT-2)))


def collect_colored_boxes(frame, for_pick=False):
    # Find which colors are present before building any full-size masks.
    raw = frame.find_blobs(SCAN_THRESHOLDS, x_stride=3, y_stride=3,
                           pixels_threshold=60 if for_pick else 170,
                           area_threshold=80 if for_pick else 260, merge=False)
    active = set()
    for blob in raw:
        if plausible_box(blob.rect(), blob.pixels(), for_pick):
            for index, (name, _) in enumerate(SCAN_PROFILES):
                if blob.code() & (1 << index):
                    active.add(name)
    boxes = []
    for name, bounds, rgb in COLOR_RECIPES:
        if name not in active:
            continue
        mask = frame.copy()
        mask.binary(bounds)
        mask = mask.to_grayscale()
        mask.open(1)
        mask.close(2)
        for blob in mask.find_blobs([(240, 255)], x_stride=2, y_stride=2,
                                    pixels_threshold=60 if for_pick else 230,
                                    area_threshold=80 if for_pick else 380, merge=False):
            if not plausible_box(blob.rect(), blob.pixels(), for_pick):
                continue
            x, y, w, height = blob.rect()
            if name == "YELLOW" and not frame.find_blobs([YELLOW_CORE_THRESHOLD],
                    roi=blob.rect(), pixels_threshold=max(40, blob.pixels()//8),
                    area_threshold=40, merge=False):
                continue
            points = [(u, v) for v in range(y, y+height, 3)
                      for u in range(x, x+w, 3) if mask.get_pixel(u, v) >= 240]
            if len(points) >= (5 if for_pick else 36):
                boxes.append((name, rgb, blob.rect(), points, blob.pixels()))
        del mask
    return boxes


def box_overlap(a, b):
    x, y, w, h = a
    u, v, p, q = b
    overlap_x = max(0, min(x+w, u+p)-max(x, u))
    overlap_y = max(0, min(y+h, v+q)-max(y, v))
    return overlap_x*overlap_y/min(w*h, p*q)


def read_pixel_blocks(frame):
    results = []
    boxes = collect_colored_boxes(frame, for_pick=PIXEL_PICK)
    boxes.sort(key=lambda item: len(item[3]), reverse=True)
    for name, rgb, box, points, pixels in boxes:
        # 仅合并不同颜色阈值对同一片区域的重复命中。同色小片留给抓取判定与主块关联。
        if any(name != old[1] and box_overlap(box, old[3]) > 0.52 for old in results):
            continue
        x, y, w, height = box
        corners = ((x, y), (x+w-1, y), (x+w-1, y+height-1), (x, y+height-1))
        u = sum(p[0] for p in points)/len(points)
        v = sum(p[1] for p in points)/len(points)
        results.append((pixels, name, rgb, box, None, None, u, v, corners))
    return results


def complete_pick_block(block, reference):
    pixels, name, _, (_, _, w, h), _, _, _, _, _ = block
    if clipped_box(block[3]) or not (50 <= w <= 115 and 60 <= h <= 140 and pixels >= MIN_PICK_PIXELS
            and pixels >= MIN_PICK_FILL*w*h):
        return False
    if reference is not None and name == reference[1]:
        old_w, old_h = reference[3][2:]
        return w >= 0.75*old_w and h >= 0.75*old_h
    return True


def attached_fragment(main, other):
    """只关联贴近主框的同色小片；主块的质心始终单独计算。"""
    x, y, w, h = main[3]
    a, b, fw, fh = other[3]
    gap_x = max(0, a-x-w, x-a-fw)
    gap_y = max(0, b-y-h, y-b-fh)
    return (other[1] == main[1] and other[0] <= 0.40*main[0]
            and fw*fh <= 0.45*w*h and gap_x <= 0.18*w and gap_y <= 0.18*h)


def pick_observation(detections, sequence, reference=None, min_v=SEARCH_MIN_V):
    """先选完整主块，只有剩下的每个框都是它的小碎片时才采用该质心。"""
    nearby = [item for item in detections
              if (SEARCH_MIN_U <= item[6] <= SEARCH_MAX_U and min_v <= item[7] <= SEARCH_MAX_V)
              or (clipped_box(item[3]) and item[7] >= min_v)]
    if not nearby:
        return "N\n", "WAIT BLOCK", None
    complete = [item for item in nearby if complete_pick_block(item, reference)]
    if len(complete) == 1 and all(item is complete[0] or attached_fragment(complete[0], item)
                                  for item in nearby):
        block = complete[0]
    else:
        main = max(nearby, key=lambda item: item[0])
        if any(other is not main and not attached_fragment(main, other) for other in nearby):
            return "N\n", "MULTIPLE BLOCKS", None
        x, y, w, h = main[3]
        if main[0] < 350 or min(w,h) < 12 or w > 115 or h > 140:
            return "N\n", "CHECK BLOCK SIZE", None
        # 先离开被截断的边缘。只给车身方向，不把残块质心用作夹取目标。
        if y+h >= HEIGHT-5:
            direction = "L"
        elif x <= 5 or x+w < PICK_U-WINDOW_U:
            direction = "F"
        elif x+w >= WIDTH-5 or x > PICK_U+WINDOW_U:
            direction = "B"
        elif y+h < PICK_V-WINDOW_V:
            direction = "R"
        elif y > PICK_V+WINDOW_V:
            direction = "L"
        else:
            direction = "F"  # 夹爪附近的原有前移避挡动作
        return encode_payload("O2,%d,%d,%s" % (sequence, COLOR_IDS[main[1]], direction)), "UNCOVER "+direction, None
    name, u, v = block[1], block[6], block[7]
    du, dv = round(u) - PICK_U, round(v) - PICK_V
    inside = abs(du) <= WINDOW_U and abs(dv) <= WINDOW_V
    payload = "P1,%d,%d,%d,%d,%d" % (sequence, COLOR_IDS[name], du, dv, int(inside))
    return encode_payload(payload), "%s (%d,%d) err(%d,%d) %s" % (
        name, round(u), round(v), du, dv, "IN" if inside else "ALIGN"), block


class OcclusionFilter:
    """连续三次收到遮挡证据才准许前移；前两次发 N 停车，不沿用旧坐标。"""
    def __init__(self):
        self.count = 0
        self.hint = None

    def update(self, packet, banner):
        if packet.startswith("O2,"):
            hint = packet.split("*", 1)[0].split(",", 2)[2]
            if hint != self.hint:
                self.count = 0
            self.hint = hint
            self.count = min(3, self.count + 1)
            if self.count < 3:
                return "N\n", "CHECK %d/3 %s" % (self.count, banner)
        else:
            self.count = 0
        return packet, banner


def read_colored_blocks(frame, h, geometry):
    candidates = []
    possible_target = False
    inverse, foot = geometry
    for name, rgb, box, points, _ in collect_colored_boxes(frame):
        if AUTO_AREA_ONLY:
            u, v, w, height = box
            box_x, box_y = project(h, u+w/2, v+height/2)
            if not any(in_pick_area_auto(box_x, box_y, home, margin=CUBE_MM) for home in PICK_HOMES):
                continue
        hull = outline([project(h, u, v) for u, v in points])
        if len(hull) < 4:
            possible_target = True
            continue
        error, x, y, c, s = fit_cube_outline(hull, foot)
        if error > 11:
            # Do not clear the previous pickup just because a nearby shape fit failed.
            possible_target = True
            continue
        inside = (any(in_pick_area_auto(x, y, home) for home in PICK_HOMES) if AUTO_AREA_ONLY
                  else on_calibration_plane(x, y))
        if not inside:
            continue
        half = CUBE_MM/2
        corners = tuple((round(a), round(b)) for a, b in
                        (image_pixel(inverse, x+i*c-j*s, y+i*s+j*c)
                         for i, j in ((-half, -half), (half, -half), (half, half), (-half, half))))
        u, v = image_pixel(inverse, x, y)
        candidates.append((error, name, rgb, box, x, y, u, v, corners))
    candidates.sort()
    accepted = []
    for candidate in candidates:
        if not any(box_overlap(candidate[3], old[3]) > 0.52 for old in accepted):
            accepted.append(candidate)
    return accepted, possible_target


STABLE_MS = 900
MIN_STABLE_FRAMES = 5
MAX_GAP_MS = 480
MAX_SHIFT_MM = 3.0
MAX_AREA_RATIO = 1.22
TX_KEEPALIVE_MS = 260


def track_target(samples, now, observation):
    if observation is None:
        samples.clear()
        return "LOST", None
    name, x, y, area = observation
    if samples and time.ticks_diff(now, samples[-1][0]) > MAX_GAP_MS:
        samples.clear()
        samples.append((now, name, x, y, area))
        return "SAMPLEGAP", None
    if any(name != old_name or (x-px)**2+(y-py)**2 > MAX_SHIFT_MM**2 or
           max(area, old_area) > min(area, old_area)*MAX_AREA_RATIO
           for _, old_name, px, py, old_area in samples):
        samples.clear()
        samples.append((now, name, x, y, area))
        return "MOVING", None
    samples.append((now, name, x, y, area))
    while len(samples) > MIN_STABLE_FRAMES and time.ticks_diff(now, samples[1][0]) >= STABLE_MS:
        samples.pop(0)
    if len(samples) < MIN_STABLE_FRAMES or time.ticks_diff(now, samples[0][0]) < STABLE_MS:
        return "SETTLING", None
    cx, cy = [], []
    for _, _, px, py, _ in samples:
        cx.append(px)
        cy.append(py)
    cx.sort()
    cy.sort()
    middle = len(samples)//2
    return "STABLE", ((cx[middle] + cx[(len(cx)-1)//2])/2,
                      (cy[middle] + cy[(len(cy)-1)//2])/2)


class PickupTrack:
    def __init__(self, home):
        self.home = home
        self.samples = []
        self.last_state = self.last_send = None

    def update(self, detections, possible_target, now, inverse, uart):
        observation = None
        name = "-"
        if len(detections) == 1:
            _, name, _, (_, _, w, height), x, y, _, _, _ = detections[0]
            observation = name, x, y, w*height
        state, point = track_target(self.samples, now, observation)
        if len(detections) > 1:
            state = "AMBIGUOUS"
        elif self.home and not detections:
            state = "UNRESOLVED" if possible_target else "EMPTY"

        changed = state != self.last_state
        due = changed or self.last_send is None or time.ticks_diff(now, self.last_send) >= TX_KEEPALIVE_MS
        payload = None
        if point is not None and due:
            x, y = point
            u, v = image_pixel(inverse, x, y)
            # H7 使用 A1，像素和毫米都放大十倍编码为整数。
            fields = (COLOR_IDS[name], round(u*10), round(v*10), round(x*10), round(y*10))
            payload = encode_payload("A1,%d,%d,%d,%d,%d" % fields)
        elif state == "EMPTY" and due:
            payload = encode_payload("E1")
        elif point is None and changed:
            payload = "N\n"
        if payload is not None:
            packet = payload.encode()
            written = uart.write(packet)
            if written != len(packet):
                print("UART SHORT WRITE", written, len(packet))
            self.last_send = now
        if changed:
            print("GATE %d HOME%d %s %s" % (now, self.home, name, state))
        self.last_state = state
        return "%s %s" % (name, state)


class PickVisionGate:
    """V1 普通抓取，V5 第五站抓取，V0 待机。主控须周期续约。"""
    def __init__(self):
        self.tail = b""
        self.enabled_at = None
        self.min_v = SEARCH_MIN_V

    def update(self, data, now):
        if data:
            lines = (self.tail + data).split(b"\n")
            self.tail = lines.pop()
            if len(self.tail) > 4:
                self.tail = b"?"
            for line in lines:
                if line in (b"V1", b"V5"):
                    self.enabled_at = now
                    self.min_v = FIFTH_SEARCH_MIN_V if line == b"V5" else SEARCH_MIN_V
                elif line == b"V0":
                    self.enabled_at = None
        if self.enabled_at is not None and time.ticks_diff(now, self.enabled_at) >= VISION_LEASE_MS:
            self.enabled_at = None
        return self.enabled_at is not None


def run(preview=PREVIEW, on_ready=None):
    import image
    from media.sensor import CAM_CHN_ID_0, CAM_CHN_ID_1, Sensor
    from media.display import Display
    from media.media import MediaManager
    from ybUtils.YbUart import YbUart

    sensor = Sensor(width=1920, height=1080, fps=DISPLAY_FPS)
    camera_on = display_on = media_on = False
    uart = None
    try:
        sensor.reset()
        # 视频硬件直出。识别通道保留相同分辨率和 RGB565，叠加层只随识别更新。
        sensor.set_framesize(width=WIDTH, height=HEIGHT, chn=CAM_CHN_ID_0)
        sensor.set_pixformat(Sensor.YUV420SP, chn=CAM_CHN_ID_0)
        sensor.set_framesize(width=WIDTH, height=HEIGHT, chn=CAM_CHN_ID_1)
        sensor.set_pixformat(Sensor.RGB565, chn=CAM_CHN_ID_1)
        if preview == "lcd":
            Display.init(Display.ST7701, width=WIDTH, height=HEIGHT, to_ide=False)
        elif preview == "ide":
            Display.init(Display.VIRT, width=WIDTH, height=HEIGHT, to_ide=True,
                         fps=DISPLAY_FPS, quality=IDE_JPEG_QUALITY)
        else:
            raise ValueError("preview must be lcd or ide")
        display_on = True
        Display.bind_layer(**sensor.bind_info(chn=CAM_CHN_ID_0), layer=Display.LAYER_VIDEO1)
        MediaManager.init()
        media_on = True
        overlay = image.Image(WIDTH, HEIGHT, image.ARGB8888)
        sensor.run()
        camera_on = True
        uart = YbUart(baudrate=115200)
        uart.uart.write(b"N\n")
        print("H7 VISION | 640x480 | UART1 115200 |", "P1/O2/N" if PIXEL_PICK else "A1/E1/N")
        if on_ready is not None:
            on_ready()
        h = None
        geometry = None
        calibration_samples = []
        tracks = [PickupTrack(1)]
        wait_for_removal = 0
        last_sample = None
        detections = []
        pick_outlines = {}
        banner = "Show calibration board"
        sequence = 0
        reference = None
        reference_seq = 0
        vision_gate = PickVisionGate()
        occlusion = OcclusionFilter()
        cached = None if PIXEL_PICK else load_p72_calibration()
        if cached is not None:
            h, inverse = cached
            geometry, pick_outlines = p72_projection(h, inverse)
            banner = "CALIBRATION LOADED"
        while True:
            os.exitpoint()
            if last_sample is not None:
                remaining = SAMPLE_MS - time.ticks_diff(time.ticks_ms(), last_sample)
                if remaining > 0:
                    time.sleep_ms(remaining)
            now = last_sample = time.ticks_ms()
            observing = not PIXEL_PICK or vision_gate.update(uart.uart.read(), now)
            if observing:
                frame = sensor.snapshot(chn=CAM_CHN_ID_1)
            if not observing:
                # 视频仍可在 IDE 观看。循迹、夹取和回线期间不识别、不发位置。
                detections, reference, banner = [], None, "VISION STANDBY"
                occlusion.count = 0
            elif PIXEL_PICK:
                detections = read_pixel_blocks(frame)
                sequence = (sequence + 1) & 65535
                # 保留约 0.84 秒的关联机会，与 H7 的 0.9 秒停车等待相配。
                if ((sequence - reference_seq) & 65535) > 6:
                    reference = None
                packet, banner, seen = pick_observation(detections, sequence, reference, vision_gate.min_v)
                packet, banner = occlusion.update(packet, banner)
                if seen is not None:
                    reference, reference_seq = seen, sequence
                data = packet.encode()
                if uart.uart.write(data) != len(data):
                    print("UART SHORT WRITE")
            elif h is None or wait_for_removal:
                tags = read_tags(frame, image.TAG36H11, calibration=True)
                if h is None:
                    banner = "CALIBRATION tags %d/5" % sum(i in tags for i in P72_ANCHORS)
                    detections = read_pixel_blocks(frame)
                    calibration = fit_sample(tags, calibration_samples)
                    if calibration is not None:
                        h, error = calibration
                        inverse = inverse_map(h)
                        wait_for_removal = 2
                        print("CALIBRATION OK | check error %.2f mm" % error)
                        geometry, pick_outlines = p72_projection(h, inverse)
                        try:
                            save_p72_calibration(inverse)
                        except OSError as error:
                            print("P72 CALIBRATION SAVE FAILED", error)
                else:
                    wait_for_removal = 2 if any(i in tags for i in P72_ANCHORS) else wait_for_removal-1
                if wait_for_removal:
                    detections = []
                    banner = "CALIBRATION OK | Remove the board"
            else:
                detections, possible_target = read_colored_blocks(frame, h, geometry)
                states = []
                for track in tracks:
                    targets = [d for d in detections if not track.home or
                               in_pick_area_auto(d[4], d[5], track.home)]
                    state = track.update(targets, possible_target, now, geometry[0], uart.uart)
                    states.append("HOME%d %s" % (track.home, state) if track.home else state)
                banner = " | ".join(states)
            overlay.clear()
            if PIXEL_PICK:
                overlay.draw_rectangle(PICK_U-WINDOW_U, PICK_V-WINDOW_V,
                                       2*WINDOW_U+1, 2*WINDOW_V+1,
                                       color=(255, 225, 30), thickness=1)
            if not wait_for_removal:
                for home, corners in pick_outlines.items():
                    color = (65, 255, 107)
                    label = "H7 ROI"
                    for j, (u, v) in enumerate(corners):
                        end_u, end_v = corners[(j+1) % len(corners)]
                        overlay.draw_line(u, v, end_u, end_v, color=color, thickness=2)
                    if corners:
                        u, v = corners[0]
                        overlay.draw_string_advanced(u, max(30, v-30), 16, label, color=color)
            for _, name, rgb, _, x, y, u, v, corners in detections:
                for j, (a, b) in enumerate(corners):
                    c, d = corners[(j+1) % 4]
                    overlay.draw_line(a, b, c, d, color=rgb, thickness=2)
                overlay.draw_cross(round(u), round(v), color=rgb)
                overlay.draw_string_advanced(round(u)-24, round(v)+11, 16, name, color=rgb)
            overlay.draw_rectangle(0, 0, WIDTH, 30, color=(14, 23, 31), fill=True)
            overlay.draw_string_advanced(8, 4, 18, banner, color=(224, 248, 239))
            Display.show_image(overlay, layer=Display.LAYER_OSD0)
    finally:
        if uart is not None:
            uart.uart.write(b"N\n")
            uart.deinit()
        if camera_on:
            sensor.stop()
        if display_on:
            Display.deinit()
        if media_on:
            MediaManager.deinit()


if __name__ == "__main__":
    run()
