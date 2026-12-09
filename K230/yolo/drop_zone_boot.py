"""K230 上电入口，默认在屏幕上显示存放区红框中心。"""

import sys
import time
from ybUtils.YbKey import YbKey


APP_DIR = "/sdcard/H7PICK"
MODEL = APP_DIR + "/drop_zone.kmodel"
STATUS = APP_DIR + "/DROPBOOT.TXT"


def boot_status(message):
    print(message)
    for path in (STATUS, "/data/DROPBOOT.TXT"):
        try:
            with open(path, "w") as report:
                report.write(message + "\n")
            break
        except OSError:
            pass


def camera_ready(center):
    boot_status("DROP_ZONE_READY LCD 640x480 FIRST_CENTER %s" % (center,))


def main():
    key = YbKey()
    if key.is_pressed():
        time.sleep_ms(10)
        if key.is_pressed():
            from yahboom_gui import start_factory
            start_factory()
            return

    boot_status("DROP_ZONE_STARTING")
    try:
        sys.path.insert(0, APP_DIR)
        from drop_zone_preview import run
        run(model_path=MODEL, display_mode="lcd", label="drop_zone", center_only=True,
            on_ready=camera_ready, report_interval=0)
    except Exception as error:
        boot_status("DROP_ZONE_ERROR %s" % error)
        raise


if __name__ == "__main__":
    main()
