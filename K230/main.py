"""车载上电入口。首次取块请求前可在 HOME1 静态预览红框。"""
import sys
import time
from ybUtils.YbKey import YbKey

APP_DIR = "/sdcard/H7PICK"
STATUS = APP_DIR + "/BOOT.TXT"


def boot_status(message):
    try:
        with open(STATUS, "w") as log:
            log.write(message + "\n")
    except OSError:
        pass


def camera_ready():
    # 初始化完成后才留下回执，拔掉 IDE 也可核对这次开机。
    boot_status("PICK_DROP_READY LCD 640x480 UART1 115200")


key = YbKey()
factory = key.is_pressed()
if factory:
    time.sleep_ms(10)
    factory = key.is_pressed()

if factory:
    from yahboom_gui import start_factory
    start_factory()
else:
    try:
        sys.path.insert(0, APP_DIR)
        boot_status("STARTING")
        from pick_drop_vision import run
        run(preview="lcd", on_ready=camera_ready)
    except Exception as error:
        try:
            with open(STATUS, "w") as log:
                sys.print_exception(error, log)
        except OSError:
            pass
        raise
