"""Verify the PC-connected C__ screen; restore its H7 WAIT page afterwards.

Run after downloading C__.tft, with the display connected only to the PC's
USB-UART adapter. The fixture comes from tools/tests/hmi/test_hmi.c.
"""
import argparse
from pathlib import Path
import time
import serial

END = b"\xff\xff\xff"
ROOT = Path(__file__).resolve().parents[1]


def command(port, text):
    port.write(text.encode("ascii") + END)
    port.flush()


def read_quiet(port):
    received = bytearray()
    while True:
        chunk = port.read(512)
        received.extend(chunk)
        if not chunk:
            return bytes(received)


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--port", default="COM12")
    args = parser.parse_args()
    with serial.Serial(args.port, 115200, timeout=.2, write_timeout=2) as port:
        port.reset_input_buffer()
        command(port, "connect")
        identity = read_quiet(port)
        assert b"TJC3224T124_011R" in identity, repr(identity)
        print("MODEL:", identity.rstrip(b"\xff").decode("ascii"))
        command(port, "get sys0")
        project = read_quiet(port)
        assert b"\x71" + (732024).to_bytes(4, "little") + END in project, repr(project)
        print("PASS: project 732024 at 115200 8N1")
        try:
            command(port, "bkcmd=3")
            read_quiet(port)
            fixture = (ROOT / "output/hmi-small/fixture_small.bin").read_bytes()
            port.write(fixture)
            port.flush()
            received = read_quiet(port)
            expected = b"\x01" + END
            # Five drawings and sys1 assignment succeed, followed by a numeric ACK.
            assert received == expected * 6 + b"\x71\xff\xff\xff\x7f" + END, received.hex()
            print("PASS: five drawings + sequence assignment, no screen command errors")
            print("PASS: sequence ACK 2147483647 (byte-exact)")
            for index in range(3):
                # Serial 'click' executes event code but does not generate the
                # automatic physical-touch ID packet on this display. Read back
                # geometry here; release packets are checked in the simulator.
                for attribute, value in (("id", index + 1), ("x", 8 + 76 * index),
                                         ("y", 270), ("w", 72), ("h", 42)):
                    command(port, f"get m{index}.{attribute}")
                    received = read_quiet(port)
                    assert received == b"\x71" + value.to_bytes(4, "little") + END, received.hex()
                print(f"PASS: button {index + 1} ID and touch rectangle")
        finally:
            command(port, "bkcmd=2")
            command(port, "page 0")
            time.sleep(.1)
            restored = read_quiet(port)
            assert restored in (b"", b"\x01" + END), restored.hex()
            print("RESTORED: startup page (-- / H7 WAIT), error-only replies")


if __name__ == "__main__":
    main()
