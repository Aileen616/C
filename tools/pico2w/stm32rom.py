"""STM32H743 USART ROM protocol (ST AN3155). Runs on MicroPython or CPython."""
import struct
import time

BASE = 0x08000000
LIMIT = 512 * 1024  # This project's linker region; never touch bank 2.
SECTOR = 128 * 1024


def millis():
    return time.ticks_ms() if hasattr(time, "ticks_ms") else int(time.monotonic() * 1000)


def elapsed(start):
    return time.ticks_diff(millis(), start) if hasattr(time, "ticks_diff") else millis() - start


def checksum(data):
    result = 0
    for byte in data:
        result ^= byte
    return result


def validate_image(header, size):
    if not 8 <= size <= LIMIT or len(header) < 8:
        raise ValueError("Image must be 8..524288 bytes")
    sp, entry = struct.unpack("<II", header[:8])
    ram = ((0x20000000, 0x20020000), (0x24000000, 0x24080000),
           (0x30000000, 0x30048000), (0x38000000, 0x38010000))
    if sp % 8 or not any(lo < sp <= hi for lo, hi in ram):
        raise ValueError("Invalid H743 initial stack pointer")
    if not entry & 1 or not BASE <= (entry & ~1) < BASE + size:
        raise ValueError("Image must be linked at 0x08000000, with a Thumb reset vector")


class Rom:
    def __init__(self, uart):
        self.uart = uart
        self.step = "sync"

    def receive(self, size, timeout=2000):
        result = bytearray()
        start = millis()
        while len(result) < size:
            data = self.uart.read(size - len(result))
            if data:
                result.extend(data)
            if elapsed(start) > timeout:
                raise RuntimeError("H7 ROM timeout at %s (%d/%d bytes): check wiring, power and boot mode" %
                                   (self.step, len(result), size))
            if not data:
                time.sleep(0.001)
        return bytes(result)

    def send(self, data):
        if self.uart.write(data) != len(data):
            raise RuntimeError("UART short write")

    def ack(self, timeout=2000):
        value = self.receive(1, timeout)[0]
        if value != 0x79:
            raise RuntimeError("H7 ROM expected ACK, got 0x%02x" % value)

    def command(self, code):
        self.step = "command 0x%02x" % code
        self.send(bytes((code, code ^ 0xFF)))
        self.ack()

    def packet(self, data):
        self.send(data + bytes((checksum(data),)))

    def address(self, addr):
        self.step = "address 0x%08x" % addr
        self.packet(struct.pack(">I", addr))
        self.ack()

    def connect(self):
        self.send(b"\x7f")
        self.ack()
        self.command(0x00)
        size = self.receive(1)[0] + 1
        capabilities = self.receive(size)
        self.ack()
        self.command(0x02)
        ident = self.receive(self.receive(1)[0] + 1)
        self.ack()
        chip = int.from_bytes(ident, "big")
        if chip != 0x450:
            raise RuntimeError("Unexpected chip 0x%03x; expected H743 family 0x450" % chip)
        if any(code not in capabilities[1:] for code in (0x11, 0x31, 0x44)):
            raise RuntimeError("ROM must support read, write and extended erase")
        flash_kib = struct.unpack("<H", self.read(0x1FF1E880, 2))[0]
        if flash_kib not in (1024, 2048):
            raise RuntimeError("Expected H743 1024/2048 KiB Flash, found %d" % flash_kib)
        return {"chip": hex(chip), "rom": hex(capabilities[0]), "flash_kib": flash_kib}

    def read(self, address, size):
        if not 1 <= size <= 256:
            raise ValueError("Read size")
        self.command(0x11)
        self.address(address)
        self.send(bytes((size - 1, (size - 1) ^ 0xFF)))
        self.ack()
        return self.receive(size)

    def erase(self, size):
        if not 8 <= size <= LIMIT:
            raise ValueError("Erase range")
        count = (size + SECTOR - 1) // SECTOR
        self.command(0x44)
        self.packet(struct.pack(">H", count - 1) + b"".join(struct.pack(">H", n) for n in range(count)))
        self.ack(60000)

    def write(self, address, data):
        if not data or len(data) > 256 or len(data) % 32 or address % 32:
            raise ValueError("H743 writes require 32-byte alignment")
        if address < BASE or address + len(data) > BASE + LIMIT:
            raise ValueError("Write outside application region")
        self.command(0x31)
        self.address(address)
        self.packet(bytes((len(data) - 1,)) + data)
        self.ack(3000)

    def program(self, path, size, progress):
        with open(path, "rb") as source:
            validate_image(source.read(8), size)
            source.seek(0)
            progress("erase", 0, size)
            self.erase(size)
            offset = 0
            while offset < size:
                block = source.read(min(256, size - offset))
                if not block:
                    raise RuntimeError("Truncated staged image")
                padded = block + b"\xff" * (-len(block) % 32)
                self.write(BASE + offset, padded)
                if self.read(BASE + offset, len(padded)) != padded:
                    raise RuntimeError("Readback mismatch at 0x%08x" % (BASE + offset))
                offset += len(block)
                if offset % 4096 == 0 or offset == size:
                    progress("verified", offset, size)
