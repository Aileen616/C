"""PC -> Pico 2 W Wi-Fi -> STM32H743: build, flash, probe and CSV capture."""
import argparse
from datetime import datetime
import hashlib
import json
import os
from pathlib import Path
import socket
import sys
from h7_usb import build, ROOT
from pico2w.stm32rom import validate_image

COLUMNS = ("ms,track_valid,track_seq,track_ms,black_mask,gyro_valid,gx_mdps,gy_mdps,gz_mdps,"
           "enc_lf,enc_lb,enc_rf,enc_rb,pwm_lf,pwm_lb,pwm_rf,pwm_rb")


def response(stream):
    line = stream.readline(4096)
    if not line:
        raise RuntimeError("Pico disconnected before completing the operation")
    value = json.loads(line)
    if not value.get("ok"):
        raise RuntimeError(value.get("error", str(value)))
    return value


def main():
    p = argparse.ArgumentParser(description=__doc__)
    p.add_argument("action", choices=("build", "status", "probe", "flash", "capture", "reset", "command"))
    p.add_argument("--host", help="Pico IP; defaults to the saved client configuration")
    p.add_argument("--port", type=int, default=6333)
    p.add_argument("--config", type=Path, default=ROOT / "build/pico2w/client.json")
    p.add_argument("--entry", choices=("software", "button", "manual", "pins"), default="software")
    p.add_argument("--preset", choices=("Debug", "Release", "PickDebug", "FifthPickDebug"), default="Debug")
    p.add_argument("--bin", type=Path, help="Use an existing binary instead of building")
    p.add_argument("--no-reset", action="store_true", help="Verify flash and wait for a manual H7 reset")
    p.add_argument("--seconds", type=int, default=30)
    p.add_argument("--command", choices=("stop", "first", "third", "full"), default="stop")
    a = p.parse_args()
    if not 1 <= a.seconds <= 3600:
        p.error("--seconds must be 1..3600")
    if a.action == "build":
        build(a.preset)
        return
    config = json.loads(a.config.read_text(encoding="utf-8")) if a.config.exists() else {}
    token = os.environ.get("H7_PICO_TOKEN", config.get("token"))
    host = a.host or config.get("host", "192.168.4.1")
    if not token:
        p.error("Missing token: deploy the Pico or set H7_PICO_TOKEN")
    req = {"action": a.action, "token": token, "entry": a.entry,
           "seconds": a.seconds, "command": a.command, "reset": not a.no_reset}
    data = None
    if a.action == "flash":
        binary = a.bin or build(a.preset)
        data = binary.read_bytes()
        validate_image(data[:8], len(data))
        req.update(size=len(data), sha256=hashlib.sha256(data).hexdigest())
    with socket.create_connection((host, a.port), timeout=8) as sock:
        sock.settimeout(max(90, a.seconds + 10) if a.action == "capture" else 90)
        sock.sendall((json.dumps(req) + "\n").encode())
        with sock.makefile("rb") as stream:
            result = response(stream)
            if a.action == "flash":
                if result.get("stage") != "upload":
                    raise RuntimeError("Unexpected upload handshake")
                sock.sendall(data)
                while True:
                    result = response(stream)
                    print(json.dumps(result, ensure_ascii=False), flush=True)
                    if result.get("stage") == "complete":
                        return
            elif a.action == "capture":
                folder = ROOT / "build/telemetry"
                folder.mkdir(parents=True, exist_ok=True)
                base = folder / (datetime.now().strftime("%Y%m%d-%H%M%S-%f") + "-pico")
                count = 0
                with base.with_suffix(".log").open("xb") as raw, base.with_suffix(".csv").open("x", encoding="utf-8", newline="") as csv:
                    csv.write(COLUMNS + "\n")
                    while True:
                        line = stream.readline(1024)
                        if not line:
                            break
                        raw.write(line)
                        fields = line.strip().split(b",")
                        if len(fields) == 18 and fields[0] == b"H7T1":
                            try:
                                values = [str(int(v)) for v in fields[1:]]
                            except ValueError:
                                continue
                            csv.write(",".join(values) + "\n")
                            count += 1
                print(base.with_suffix(".csv"), "rows:", count)
                print("Full telemetry:", base.with_suffix(".log"))
                if not count:
                    raise RuntimeError("No H7 telemetry received; check H7 firmware, wiring and power")
            else:
                print(json.dumps(result, ensure_ascii=False, indent=2))


if __name__ == "__main__":
    try:
        main()
    except (OSError, ValueError, RuntimeError) as exc:
        sys.exit(str(exc))
