"""CanMV YOLOv8 检测预览，支持检测框或中心坐标。"""

import os
import time
from libs.PipeLine import PipeLine
from libs.YOLO import YOLOv8
from media.sensor import Sensor


MODEL = "/sdcard/H7PICK/block_top_st5.kmodel"
CONFIDENCE = 0.40
FRAME_SIZE = [640, 480]


def best_center(result):
    if not result or not len(result[0]):
        return None
    index = max(range(len(result[2])), key=lambda i: result[2][i])
    x, y, width, height = result[0][index]
    return (round(x + width / 2), round(y + height / 2), round(result[2][index], 3))


def run(model_path=MODEL, frames=None, display_mode="virt", confidence=CONFIDENCE,
        label="block_top", center_only=False, on_ready=None, report_interval=15):
    if center_only:
        from h7_pick_preview import PICK_U, PICK_V, WINDOW_U, WINDOW_V
        reference_box = (PICK_U - WINDOW_U, PICK_V - WINDOW_V, 2 * WINDOW_U + 1, 2 * WINDOW_V + 1)
    pipeline = PipeLine(rgb888p_size=FRAME_SIZE, display_size=FRAME_SIZE, display_mode=display_mode)
    model = None
    try:
        pipeline.create(sensor=Sensor(width=1920, height=1080, fps=60), fps=30)
        model = YOLOv8(task_type="detect", mode="video", kmodel_path=model_path,
                       labels=[label], rgb888p_size=FRAME_SIZE, model_input_size=[320, 320],
                       display_size=pipeline.get_display_size(), conf_thresh=confidence, max_boxes_num=5)
        model.config_preprocess()
        print("YOLO_READY", model_path, confidence)
        sequence = 0
        while frames is None or sequence < frames:
            os.exitpoint()
            start = time.ticks_ms()
            frame = pipeline.get_frame()
            if frame is None:
                raise RuntimeError("K230 camera frame unavailable")
            result = model.run(frame)
            elapsed = time.ticks_diff(time.ticks_ms(), start)
            center = None
            if center_only:
                overlay = pipeline.osd_img
                overlay.clear()
                overlay.draw_rectangle(*reference_box, color=(255, 225, 30), thickness=1)
                center = best_center(result)
                if center is not None:
                    u, v, _ = center
                    overlay.draw_line(u - 10, v, u + 10, v, color=(0, 255, 0), thickness=3)
                    overlay.draw_line(u, v - 10, u, v + 10, color=(0, 255, 0), thickness=3)
                    overlay.draw_string_advanced(8, 8, 24, "center (%d, %d)" % (u, v), color=(0, 255, 0))
                else:
                    overlay.draw_string_advanced(8, 8, 24, "Waiting for red frame", color=(255, 255, 255))
            else:
                model.draw_result(result, pipeline.osd_img)
            pipeline.show_image()
            if sequence == 0:
                if center_only:
                    print("YOLO_REFERENCE", reference_box)
                if on_ready is not None:
                    on_ready(center)
            if frames is not None or (report_interval and sequence % report_interval == 0):
                if center_only:
                    print("YOLO_CENTER", sequence, elapsed, center)
                else:
                    boxes = [(tuple(int(v) for v in box), round(score, 3))
                             for box, score in zip(result[0], result[2])] if result else []
                    print("YOLO_FRAME", sequence, elapsed, boxes)
            sequence += 1
    finally:
        try:
            if model is not None:
                model.deinit()
        finally:
            pipeline.destroy()
    print("YOLO_DONE", sequence)


if __name__ == "__main__":
    run()
