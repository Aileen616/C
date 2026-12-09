"""香橙派端：识别同一 USB 口上的 H7，读取遥测或执行 DFU。仅依赖 Python 标准库。"""
import contextlib
import fcntl
import hashlib
from itertools import chain
import os
from pathlib import Path
import select
import struct
import subprocess
import sys
import tempfile
import termios
import time
import tty


USB = Path("/sys/bus/usb/devices")
CDC = "0483:5740"
DFU = "0483:df11"
COLUMNS = ("ms,track_valid,track_seq,track_ms,black_mask,gyro_valid,gx_mdps,gy_mdps,gz_mdps,"
           "enc_lf,enc_lb,enc_rf,enc_rb,pwm_lf,pwm_lb,pwm_rf,pwm_rb")
ROUTE_COLUMNS = ",route_state,travel_mm,yaw_cdeg"
HEADERS = {17: COLUMNS, 20: COLUMNS + ROUTE_COLUMNS,
           22: COLUMNS + ROUTE_COLUMNS + ",station_count,target_station"}
HEADERS[23] = HEADERS[22] + ",grab_active"
RUN_TARGETS = {"first-run": 1, "third-run": 2, "full-run": 5}


def devices():
    result = {}
    for dev in USB.iterdir():
        try:
            ident = ":".join((dev / name).read_text().strip() for name in ("idVendor", "idProduct"))
        except FileNotFoundError:
            continue
        if ident in (CDC, DFU):
            result[dev.name] = ident
    return result


def one_device():
    found = devices()
    if len(found) != 1:
        raise RuntimeError(f"需要连接一块 H7，当前匹配设备为 {found}。旧固件首次烧录请先进入 DFU。")
    return next(iter(found.items()))


def wait_mode(port, ident, seconds):
    end = time.monotonic() + seconds
    while time.monotonic() < end:
        if devices().get(port) == ident:
            return
        time.sleep(0.2)
    raise RuntimeError(f"USB {port} 等待 {ident} 超时，请检查 BOOT0 和复位状态。")


@contextlib.contextmanager
def serial_port(port):
    end = time.monotonic() + 4
    parent = (USB / port).resolve()
    while True:
        nodes = [p for p in Path("/sys/class/tty").glob("ttyACM*") if parent in p.resolve().parents]
        if len(nodes) == 1:
            try:
                fd = os.open("/dev/" + nodes[0].name, os.O_RDWR | os.O_NOCTTY | os.O_NONBLOCK)
                break
            except (FileNotFoundError, PermissionError):
                # DFU 切回串口时节点可能先出现，随后 udev 才赋予 dialout 权限。
                if time.monotonic() >= end:
                    raise
        if time.monotonic() >= end:
            raise RuntimeError(f"USB {port} 未出现唯一的 CDC 串口")
        time.sleep(0.1)
    try:
        tty.setraw(fd, termios.TCSANOW)
        termios.tcflush(fd, termios.TCIFLUSH)
        yield fd
    finally:
        os.close(fd)


def rows(fd, seconds):
    end = time.monotonic() + seconds
    partial = b""
    route = None
    station = None
    while time.monotonic() < end:
        ready, _, _ = select.select([fd], [], [], max(0, end - time.monotonic()))
        if not ready:
            break
        data = os.read(fd, 4096)
        if not data:
            raise RuntimeError("CDC 已断开")
        lines = (partial + data).split(b"\n")
        partial = lines.pop()
        if len(partial) > 256:
            partial = b""
        for line in lines:
            values = line.rstrip(b"\r").split(b",")
            if (values[0] == b"H7S1" and len(values) == 4 or
                    values[0] == b"H7S2" and len(values) == 5):
                try:
                    station = [int(value) for value in values[1:]]
                except ValueError:
                    station = None
            elif values[0] == b"H7R1" and len(values) == 5:
                try:
                    route = [int(value) for value in values[1:]]
                except ValueError:
                    route = None
            if values[0] == b"H7T1" and len(values) == 18:
                try:
                    sample = [int(x) for x in values[1:]]
                    if route is not None and route[0] == sample[0]:
                        sample.extend(route[1:])
                        if station is not None and station[0] == sample[0]:
                            sample.extend(station[1:])
                    yield ",".join(map(str, sample))
                except ValueError:
                    continue


def telemetry_stream(fd, seconds):
    stream = rows(fd, seconds)
    first = next(stream, None)
    if first is None:
        raise RuntimeError("采集期内未读到有效的 H7T1 遥测帧")
    head = [first]
    if first.count(",") < 22:
        # 打开串口时可能只有半组数据，按随后一个完整周期确定列数。
        second = next(stream, None)
        if second is not None:
            head.append(second)
    fields = max(row.count(",") for row in head) + 1
    return fields, (row for row in chain(head, stream) if row.count(",") + 1 == fields)


def capture(port, seconds):
    count = 0
    with serial_port(port) as fd:
        fields, stream = telemetry_stream(fd, seconds)
        print(HEADERS[fields])
        for row in stream:
            print(row, flush=True)
            count += 1
    print(f"收到 {count} 帧", file=sys.stderr)


def run_to_station(port, target):
    # 状态号对应 station_route.c。全程试跑需要带模拟抓取标志的固件。
    with serial_port(port) as fd:
        stable = 0
        fields, stream = telemetry_stream(fd, 25)
        if fields < {1: 20, 2: 22, 5: 23}[target]:
            raise RuntimeError(f"固件未提供第 {target} 站试跑所需的遥测，本次未发车")
        print(HEADERS[fields], flush=True)
        for row in stream:
            data = [int(x) for x in row.split(",")]
            print(row, flush=True)
            if 1 <= data[17] <= 5 or any(data[13:17]):
                raise RuntimeError("车辆已有运动任务")
            bits = [i for i in range(8) if data[4] & (1 << i)]
            centered = (1 <= len(bits) <= 4 and bits[-1] - bits[0] + 1 == len(bits)
                        and abs(sum(bits) / len(bits) - 3.5) <= 1.5)
            ready = (data[1] and data[5] and (data[0] - data[3]) % 2**32 < 45
                     and (data[4] == 0xFF if target == 2 else centered)
                     and max(map(abs, data[6:9])) <= 3000)
            stable = stable + 1 if ready else 0
            if stable >= 5:
                initial_state = data[17]
                break
        else:
            raise RuntimeError("探头或 IMU 未就绪，本次未发车")

        print("起点检查通过，发送一次启动", file=sys.stderr, flush=True)
        start = {1: b"\nH7-FIRST-START\n", 2: b"\nH7-THIRD-START\n", 5: b"\nH7-FULL-START\n"}[target]
        finished = False
        entered = False
        try:
            if os.write(fd, start) != len(start):
                raise RuntimeError("启动命令写入不完整")
            termios.tcdrain(fd)
            for row in rows(fd, {1: 18, 2: 50, 5: 100}[target]):
                data = [int(x) for x in row.split(",")]
                if len(data) != fields:
                    continue
                print(row, flush=True)
                state = data[17]
                entered |= 1 <= state <= 5
                if state >= 6 and (entered or state != initial_state) and not any(data[13:17]):
                    finished = True
                    print(f"停车状态 {state}，里程 {data[18]} mm", file=sys.stderr)
                    if state != 6 or (len(data) >= 22 and data[20:22] != [target, target]):
                        raise RuntimeError(f"本次未确认停在第 {target} 条横线")
                    return
            raise RuntimeError("未收到本次试跑的结束状态")
        finally:
            if not finished:
                os.write(fd, b"\nH7-FIRST-STOP\n")


def flash(port, mode, image, checksum):
    base = 0x08000000
    if not 8 <= len(image) <= 1024 * 1024 or hashlib.sha256(image).hexdigest() != checksum:
        raise ValueError("固件长度或传输校验错误")
    sp, reset = struct.unpack_from("<II", image)
    if not (0x20000000 < sp <= 0x20020000 and sp % 8 == 0 and
            reset & 1 and base <= (reset & ~1) < base + len(image)):
        raise ValueError("固件向量表与当前 H7 工程不符")
    if mode == CDC:
        with serial_port(port) as fd:
            if next(rows(fd, 3), None) is None:
                raise RuntimeError("未识别到本工程的遥测协议，未发送升级命令")
            # 先结束主机打开串口前可能残留的半帧，保持端口打开直到 H7 复位。
            os.write(fd, b"\nH7-ENTER-DFU\n")
            termios.tcdrain(fd)
            wait_mode(port, DFU, 15)
    args = ["dfu-util", "-d", DFU, "-p", port, "-a", "0"]
    layout = subprocess.check_output(args + ["-l"], text=True)
    if not any(f'path="{port}"' in l and "alt=0," in l and "@Internal Flash" in l and "0x08000000" in l.lower()
               for l in layout.splitlines()):
        raise RuntimeError("DFU alt 0 未报告预期的内部 Flash 地址")
    # H7 以 32 字节的 Flash 字为单位编程，末尾补擦除态。
    image += b"\xff" * (-len(image) % 32)
    with tempfile.TemporaryDirectory() as tmp:
        firmware = Path(tmp) / "C.bin"
        readback = Path(tmp) / "readback.bin"
        firmware.write_bytes(image)
        subprocess.run(args + ["-s", hex(base), "-D", str(firmware)], check=True)
        subprocess.run(args + ["-s", f"{hex(base)}:{len(image)}", "-U", str(readback)], check=True)
        if image != readback.read_bytes():
            raise RuntimeError("Flash 读回校验失败，保留 DFU 状态")
        print(f"Flash 已逐字节核对，共 {len(image)} 字节", flush=True)
        # H7 启动应用时会断开 DFU，dfu-util 0.9 的最后一次状态查询可能因此失败。
        leave = subprocess.run(args + ["-s", f"{hex(base)}:4:leave", "-U", tmp + "/leave.bin"])
    try:
        wait_mode(port, CDC, 18)
    except RuntimeError as exc:
        if leave.returncode:
            raise RuntimeError(f"Flash 已校验，退出 DFU 返回 {leave.returncode}，同一 USB 口未出现 CDC") from exc
        raise
    with serial_port(port) as fd:
        if next(rows(fd, 5), None) is None:
            raise RuntimeError("已写入并校验，启动后尚未收到 H7T1 数据")
    print("同一 USB 口的 CDC 已恢复并收到 H7T1 数据")


def main():
    action = sys.argv[1]
    if action == "status":
        print("香橙派", os.uname().nodename, "USB", devices() or "未发现 H7 CDC/DFU 设备")
        return
    lockdir = Path.home() / ".cache" / "h7-usb"
    lockdir.mkdir(parents=True, exist_ok=True)
    with (lockdir / "session.lock").open("a") as lock:
        try:
            fcntl.flock(lock, fcntl.LOCK_EX | fcntl.LOCK_NB)
        except BlockingIOError:
            raise RuntimeError("已有烧录或采集会话正在使用 H7")
        port, mode = one_device()
        if action == "capture" and mode == CDC:
            capture(port, float(sys.argv[2]))
        elif action in RUN_TARGETS and mode == CDC:
            run_to_station(port, RUN_TARGETS[action])
        elif action == "flash":
            flash(port, mode, sys.stdin.buffer.read(), sys.argv[2])
        else:
            raise RuntimeError("采集需要 H7 处于 CDC 应用模式")


if __name__ == "__main__":
    try:
        main()
    except (OSError, ValueError, RuntimeError, subprocess.CalledProcessError) as exc:
        print(str(exc), file=sys.stderr)
        sys.exit(1)
