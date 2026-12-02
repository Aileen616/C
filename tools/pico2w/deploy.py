"""Install bridge scripts on an already MicroPython-equipped Pico 2 W over USB."""
import argparse
import json
from pathlib import Path
import secrets
import subprocess
import sys

ROOT = Path(__file__).resolve().parents[2]


def main():
    p = argparse.ArgumentParser(description=__doc__)
    p.add_argument("--port", required=True)
    a = p.parse_args()
    folder = ROOT / "build/pico2w"
    folder.mkdir(parents=True, exist_ok=True)
    client = folder / "client.json"
    if client.exists():
        settings = json.loads(client.read_text(encoding="utf-8"))
    else:
        settings = {"ssid": "H7-Pico2W-AD15", "password": secrets.token_hex(6),
                    "token": secrets.token_hex(24), "host": "192.168.4.1"}
        client.write_text(json.dumps(settings, indent=2) + "\n", encoding="utf-8")
    device_config = folder / "config.py"
    device_config.write_text("AP_SSID = %r\nAP_PASSWORD = %r\nTOKEN = %r\nWIFI_MODE = %r\nSTA_SSID = %r\nSTA_PASSWORD = %r\n" %
                             (settings["ssid"], settings["password"], settings["token"],
                              settings.get("mode", "ap"), settings.get("sta_ssid", ""),
                              settings.get("sta_password", "")), encoding="utf-8")
    prefix = [sys.executable, "-m", "mpremote", "connect", a.port]
    subprocess.run(prefix + ["exec", "import os; assert 'Pico 2 W' in os.uname().machine"], check=True)
    for source, dest in [(device_config, ":config.py"),
                         (Path(__file__).with_name("stm32rom.py"), ":stm32rom.py"),
                         (Path(__file__).with_name("main.py"), ":main.py")]:
        subprocess.run(prefix + ["fs", "cp", str(source), dest], check=True)
    subprocess.run(prefix + ["reset"], check=True)
    print("Installed. Mode:", settings.get("mode", "ap"), "Local configuration:", client)


if __name__ == "__main__":
    main()
