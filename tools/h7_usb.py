"""电脑端：沿用工程 CMake 预设，经 SSH 在香橙派上烧录或接收 CSV。"""
import argparse
from datetime import datetime
import hashlib
import os
from pathlib import Path
import shlex
import shutil
import subprocess
import sys

ROOT = Path(__file__).resolve().parents[1]


def build(preset):
    env = os.environ.copy()
    bundles = Path(env.get("LOCALAPPDATA", ".")) / "stm32cube" / "bundles"
    bins = []
    for name in ("cmake", "ninja", "gnu-tools-for-stm32"):
        matches = sorted((bundles / name).glob("*/bin"), key=lambda p: p.stat().st_mtime)
        if matches:
            bins.append(str(matches[-1]))
    env["PATH"] = os.pathsep.join(bins + [env.get("PATH", "")])
    cmake = shutil.which("cmake", path=env["PATH"])
    objcopy = shutil.which("arm-none-eabi-objcopy", path=env["PATH"])
    if not cmake or not objcopy:
        raise RuntimeError("未找到 CMake 或 arm-none-eabi-objcopy")
    for args in (["--preset", preset], ["--build", "--preset", preset]):
        subprocess.run([cmake, *args], cwd=ROOT, env=env, check=True)
    directory = ROOT / "build" / preset
    output = directory / "C.bin"
    # 链接脚本在 DTCM 中含零长度 TLS 节。全地址填充会把虚拟 RAM 空洞也写进文件。
    subprocess.run([objcopy, "-O", "binary", directory / "C.elf", output],
                   env=env, check=True)
    if not 8 <= output.stat().st_size <= 512 * 1024:
        raise RuntimeError("镜像超出工程当前使用的首个 512 KiB Flash 区域")
    print(output, flush=True)
    return output


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("action", choices=["build", "status", "flash", "capture", "first-run", "third-run", "full-run"])
    parser.add_argument("--board", default=os.environ.get("H7_ORANGEPI", "orangepi@10.225.21.53"))
    parser.add_argument("--preset", choices=["Debug", "Release", "PickDebug", "FifthPickDebug"], default="Debug")
    parser.add_argument("--seconds", type=int, default=30)
    opts = parser.parse_args()
    if opts.seconds <= 0:
        parser.error("--seconds 应为正数")
    image = b""
    args = [opts.action]
    if opts.action in ("build", "flash"):
        binary = build(opts.preset)
        if opts.action == "build":
            return 0
        image = binary.read_bytes()
        args.append(hashlib.sha256(image).hexdigest())
    if opts.action == "capture":
        args.append(str(opts.seconds))
    worker = (ROOT / "tools/h7_usb_board.py").read_bytes()
    payload = str(len(worker)).encode() + b"\n" + worker + image
    # 同一个 SSH 会话传程序和固件，避免混用香橙派上残留的旧脚本或旧镜像。
    bootstrap = "import sys;s=sys.stdin.buffer;exec(compile(s.read(int(s.readline())), 'h7_usb_board.py', 'exec'))"
    ssh = ["ssh", "-T", "-o", "ConnectTimeout=8", "-o", "ServerAliveInterval=5",
           "-o", "ServerAliveCountMax=3", "--", opts.board,
           "python3 -u -c " + shlex.quote(bootstrap) + " " + shlex.join(args)]
    if opts.action not in ("capture", "first-run", "third-run", "full-run"):
        return subprocess.run(ssh, input=payload).returncode
    folder = ROOT / "build" / "telemetry"
    folder.mkdir(parents=True, exist_ok=True)
    suffix = ".csv" if opts.action == "capture" else f"-{opts.action}.csv"
    dest = folder / (datetime.now().strftime("%Y%m%d-%H%M%S-%f") + suffix)
    with dest.open("xb") as f:
        status = subprocess.run(ssh, input=payload, stdout=f).returncode
    if dest.stat().st_size:
        print(dest)
    else:
        dest.unlink()
    return status


if __name__ == "__main__":
    try:
        sys.exit(main())
    except (OSError, RuntimeError, subprocess.CalledProcessError) as exc:
        sys.exit(str(exc))
