"""在 CanMV IDE 中单独运行，采集无识别框的 640×480 JPEG。"""

import os
import time
from media.media import MediaManager
from media.sensor import CAM_CHN_ID_1, Sensor


SCENE = "st5_empty_01"
FRAMES = 16
INTERVAL_MS = 700
CAPTURE_DIR = "/sdcard/yolo_capture"


def run():
    allowed = "abcdefghijklmnopqrstuvwxyz0123456789_-"
    if not SCENE or any(character not in allowed for character in SCENE):
        raise ValueError("SCENE 只允许小写字母、数字、下划线和短横线")
    if "yolo_capture" not in os.listdir("/sdcard"):
        os.mkdir(CAPTURE_DIR)
    output = CAPTURE_DIR + "/" + SCENE
    if SCENE in os.listdir(CAPTURE_DIR):
        raise ValueError("采集目录已存在，请为下一组设置新的 SCENE")

    sensor = Sensor(width=1920, height=1080, fps=60)
    media_ready = camera_running = False
    try:
        sensor.reset()
        sensor.set_framesize(width=640, height=480, chn=CAM_CHN_ID_1)
        sensor.set_pixformat(Sensor.RGB565, chn=CAM_CHN_ID_1)
        MediaManager.init()
        media_ready = True
        sensor.run()
        camera_running = True
        time.sleep_ms(2500)
        os.mkdir(output)
        for index in range(FRAMES):
            os.exitpoint()
            frame = sensor.snapshot(chn=CAM_CHN_ID_1)
            path = "%s/%04d.jpg" % (output, index)
            frame.save(path, quality=92)
            print(path)
            time.sleep_ms(INTERVAL_MS)
    finally:
        try:
            if camera_running:
                sensor.stop()
        finally:
            if media_ready:
                MediaManager.deinit()


if __name__ == "__main__":
    run()
