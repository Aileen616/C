import collections
import functools
import operator
from pathlib import Path
import struct
import sys
import tempfile
import unittest

sys.path.insert(0, str(Path(__file__).resolve().parents[2] / "pico2w"))
from stm32rom import BASE, LIMIT, Rom, validate_image


class ScriptedUart:
    """An independent UART transcript, including fragmented target responses."""
    def __init__(self, transcript):
        self.transcript = collections.deque(transcript)
        self.pending = bytearray()
        self.writes = []

    def write(self, data):
        data = bytes(data)
        expected, reply = self.transcript.popleft()
        if data != expected:
            raise AssertionError((data, expected))
        self.writes.append(data)
        self.pending.extend(reply)
        return len(data)

    def read(self, size):
        size = min(size, 3, len(self.pending))
        value = bytes(self.pending[:size])
        del self.pending[:size]
        return value or None


def packet(payload):
    return payload + bytes((functools.reduce(operator.xor, payload, 0),))


def image(size=300):
    return struct.pack("<II", 0x20020000, BASE + 9) + bytes(n % 251 for n in range(size - 8))


class RomTests(unittest.TestCase):
    def test_reject_invalid_vectors_and_ranges(self):
        valid = image()
        validate_image(valid, len(valid))
        for header, size in [(valid, LIMIT + 1), (valid, 7), (bytes(8), 32),
                             (struct.pack('<II', 0x20020004, BASE+9), 32),
                             (struct.pack('<II', 0x20020000, BASE+8), 32),
                             (struct.pack('<II', 0x20020000, BASE+101), 32)]:
            with self.assertRaises(ValueError):
                validate_image(header, size)

    def test_identify_and_check_flash_density(self):
        for density in (1024, 2048, 512, 65535):
            with self.subTest(density=density):
                uart = ScriptedUart([
                    (b'\x7f', b'\x79'),
                    (b'\x00\xff', b'\x79\x05\x31\x00\x02\x11\x31\x44\x79'),
                    (b'\x02\xfd', b'\x79\x01\x04\x50\x79'),
                    (b'\x11\xee', b'\x79'),
                    (b'\x1f\xf1\xe8\x80\x86', b'\x79'),
                    (b'\x01\xfe', b'\x79' + struct.pack('<H', density)),
                ])
                if density in (1024, 2048):
                    self.assertEqual(Rom(uart).connect()['flash_kib'], density)
                else:
                    with self.assertRaisesRegex(RuntimeError, 'Flash'):
                        Rom(uart).connect()
                self.assertFalse(uart.transcript)

    def test_program_padding_and_full_readback(self):
        data = image()
        transcript = [(b'\x44\xbb', b'\x79'), (bytes(5), b'\x79')]
        for offset in (0, 256):
            block = data[offset:offset+256]
            block += b'\xff' * (-len(block) % 32)
            addr = packet(struct.pack('>I', BASE+offset))
            count = len(block)-1
            transcript.extend([
                (b'\x31\xce', b'\x79'), (addr, b'\x79'),
                (packet(bytes((count,))+block), b'\x79'),
                (b'\x11\xee', b'\x79'), (addr, b'\x79'),
                (bytes((count,count^255)), b'\x79'+block),
            ])
        uart = ScriptedUart(transcript)
        with tempfile.TemporaryDirectory() as folder:
            source = Path(folder)/'firmware.bin'
            source.write_bytes(data)
            progress = []
            Rom(uart).program(str(source), len(data), lambda *x: progress.append(x))
        self.assertEqual(progress[-1], ('verified', 300, 300))
        self.assertFalse(uart.transcript)

    def test_nack_aborts_without_later_writes(self):
        uart = ScriptedUart([(b'\x44\xbb', b'\x1f')])
        with self.assertRaisesRegex(RuntimeError, 'ACK'):
            Rom(uart).erase(300)
        self.assertEqual(len(uart.writes), 1)

    def test_protected_ranges_never_emit_uart_bytes(self):
        uart = ScriptedUart([])
        rom = Rom(uart)
        for address, data in [(BASE-32, bytes(32)), (BASE+LIMIT, bytes(32)),
                              (BASE+1, bytes(32)), (BASE, bytes(31))]:
            with self.assertRaises(ValueError):
                rom.write(address, data)
        with self.assertRaises(ValueError):
            rom.erase(LIMIT+1)
        self.assertFalse(uart.writes)


if __name__ == '__main__':
    unittest.main()
