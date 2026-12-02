"""Pico 2 W Wi-Fi + staged STM32H743 flashing + telemetry, MicroPython."""
import gc
import hashlib
import json
import machine
import network
import os
import socket
import time
import config
from stm32rom import Rom, validate_image, LIMIT, millis, elapsed

uart = machine.UART(0, baudrate=230400, bits=8, parity=None, stop=1,
                    tx=machine.Pin(12), rx=machine.Pin(1), rxbuf=16384,
                    timeout=0, timeout_char=2)
# Use H743's permanent internal NRST pull-up, plus the board's existing 1k R2.
# RP2350 PADS_BANK0 GPIO3: disable IE/PUE/PDE while released (E9 workaround).
RESET_PAD = 0x40038000 + 4 + 4 * 3
reset_pin = machine.Pin(3, machine.Pin.IN, pull=None)
machine.mem32[RESET_PAD] &= ~0x4C
led = machine.Pin("LED", machine.Pin.OUT)
state = "idle"
last_error = ""


def drain():
    while uart.any():
        uart.read(1024)


def runtime_uart():
    uart.init(baudrate=230400, bits=8, parity=None, stop=1)
    drain()


def reset_target():
    reset_pin.init(machine.Pin.OUT, value=0)
    time.sleep_ms(60)
    reset_pin.init(machine.Pin.IN, pull=None)
    machine.mem32[RESET_PAD] &= ~0x4C
    time.sleep_ms(300)


def enter_rom(method):
    global state
    if method not in ("software", "button", "manual", "pins"):
        raise ValueError("Invalid entry method")
    runtime_uart()
    if method == "software":
        uart.write(b"\nH7-ENTER-DFU\n")
        uart.flush()
        # H7 waits 100 ms before resetting. On this board 150..250 ms worked;
        # 100/120 ms was too early, while 350 ms let USB claim the ROM first.
        time.sleep_ms(200)
    elif method == "button":
        # Operator holds H7 BOOT button while this pulse occurs.
        reset_target()
    elif method == "pins":
        boot = machine.Pin(2, machine.Pin.OUT, value=1)
        try:
            reset_target()
        finally:
            boot.value(0)
            boot.init(machine.Pin.IN)
    uart.init(baudrate=115200, bits=8, parity=0, stop=1)
    drain()
    state = "rom"
    rom = Rom(uart)
    return rom, rom.connect()


def send_all(conn, data):
    view = memoryview(data)
    while view:
        count = conn.write(view)
        if not count:
            raise OSError("Socket short write")
        view = view[count:]


def reply(conn, **values):
    send_all(conn, (json.dumps(values) + "\n").encode())


def request_line(conn):
    line = bytearray()
    while len(line) < 1024:
        part = conn.recv(1)
        if not part:
            raise OSError("Client disconnected")
        if part == b"\n":
            return json.loads(line)
        line.extend(part)
    raise ValueError("Request too long")


def receive_image(conn, size, expected):
    if not isinstance(size, int) or not 8 <= size <= LIMIT:
        raise ValueError("Image size out of range")
    if not isinstance(expected, str) or len(expected) != 64:
        raise ValueError("Missing SHA256")
    reply(conn, ok=True, stage="upload")
    digest = hashlib.sha256()
    with open("h7.pending.bin", "wb") as dest:
        remaining = size
        while remaining:
            data = conn.recv(min(4096, remaining))
            if not data:
                raise OSError("Upload interrupted; H7 unchanged")
            dest.write(data)
            digest.update(data)
            remaining -= len(data)
            drain()
    if digest.digest().hex() != expected:
        raise ValueError("SHA256 mismatch; H7 unchanged")
    with open("h7.pending.bin", "rb") as source:
        validate_image(source.read(8), size)
    return "h7.pending.bin"


def handle(conn, ap):
    global state, last_error
    conn.settimeout(15)
    req = request_line(conn)
    if req.get("token") != config.TOKEN:
        raise ValueError("Authentication failed")
    action = req.get("action")
    if action == "status":
        reply(conn, ok=True, board="Pico 2 W", ip=ap.ifconfig()[0],
              state=state, last_error=last_error, free=gc.mem_free(),
              pins={"tx": 12, "rx": 1, "reset": 3, "optional_boot": 2})
    elif action == "reset":
        reset_target()
        runtime_uart()
        state = "idle"
        last_error = ""
        reply(conn, ok=True)
    elif action == "probe":
        _, info = enter_rom(req.get("entry", "software"))
        reset_target()
        runtime_uart()
        state = "idle"
        reply(conn, ok=True, target=info)
    elif action == "flash":
        if req.get("entry", "software") not in ("software", "button", "manual", "pins"):
            raise ValueError("Invalid entry method")
        path = receive_image(conn, req.get("size"), req.get("sha256"))
        rom, info = enter_rom(req.get("entry", "software"))
        reply(conn, ok=True, stage="identified", target=info)
        # After erasing starts, finish and verify even if Wi-Fi disappears.
        connected = [True]

        def progress(stage, done, total):
            global state
            state = stage
            if connected[0]:
                try:
                    reply(conn, ok=True, stage=stage, done=done, total=total)
                except OSError:
                    connected[0] = False
            led.toggle()

        rom.program(path, req["size"], progress)
        reset_sent = req.get("reset", True)
        if reset_sent:
            reset_target()
            runtime_uart()
        state = "idle" if reset_sent else "verified_waiting_reset"
        last_error = ""
        reply(conn, ok=True, stage="complete", target=info, sha256=req["sha256"], reset_sent=reset_sent)
    elif action == "capture":
        seconds = req.get("seconds", 30)
        if not isinstance(seconds, int) or not 1 <= seconds <= 3600:
            raise ValueError("Capture duration must be 1..3600 seconds")
        runtime_uart()
        reply(conn, ok=True, stage="stream")
        start = millis()
        while elapsed(start) < seconds * 1000:
            data = uart.read(1024)
            if data:
                send_all(conn, data)
            else:
                time.sleep_ms(1)
    elif action == "command":
        commands = {"stop": b"H7-FIRST-STOP\n", "first": b"H7-FIRST-START\n",
                    "third": b"H7-THIRD-START\n", "full": b"H7-FULL-START\n"}
        data = commands[req.get("command")]
        runtime_uart()
        uart.write(data)
        uart.flush()
        reply(conn, ok=True, sent=req["command"])
    else:
        raise ValueError("Unknown action")


def serve():
    global last_error, state
    if config.WIFI_MODE == "sta":
        network.WLAN(network.AP_IF).active(False)
        ap = network.WLAN(network.STA_IF)
        ap.active(True)
        ap.connect(config.STA_SSID, config.STA_PASSWORD)
        connect_started = millis()
        # Keep retrying when the hotspot is temporarily unavailable at power-on.
        while not ap.isconnected():
            if elapsed(connect_started) > 15000 or (ap.status() < 0 and elapsed(connect_started) > 2000):
                ap.active(False)
                time.sleep_ms(200)
                ap.active(True)
                ap.connect(config.STA_SSID, config.STA_PASSWORD)
                connect_started = millis()
            led.toggle()
            time.sleep_ms(500)
        name = config.STA_SSID
    else:
        network.WLAN(network.STA_IF).active(False)
        ap = network.WLAN(network.AP_IF)
        ap.config(essid=config.AP_SSID, password=config.AP_PASSWORD, security=3)
        ap.active(True)
        ap.ifconfig(("192.168.4.1", "255.255.255.0", "192.168.4.1", "192.168.4.1"))
        name = config.AP_SSID
    server = socket.socket()
    server.setsockopt(socket.SOL_SOCKET, socket.SO_REUSEADDR, 1)
    server.bind(("0.0.0.0", 6333))
    server.listen(1)
    server.settimeout(1)
    print("H7 bridge", name, ap.ifconfig()[0], "TCP 6333")
    led.on()
    connect_started = millis()
    while True:
        if config.WIFI_MODE == "sta" and not ap.isconnected():
            if elapsed(connect_started) > 15000 or (ap.status() < 0 and elapsed(connect_started) > 2000):
                ap.active(False)
                time.sleep_ms(200)
                ap.active(True)
                ap.connect(config.STA_SSID, config.STA_PASSWORD)
                connect_started = millis()
            led.toggle()
            time.sleep_ms(500)
            continue
        connect_started = millis()
        gc.collect()
        drain()  # No client: never accumulate stale telemetry.
        try:
            conn, _ = server.accept()
        except OSError:
            continue
        try:
            handle(conn, ap)
        except Exception as exc:
            last_error = str(exc)
            print("H7 bridge error:", last_error)
            # Never reset H7 following a programming failure.
            try:
                reply(conn, ok=False, error=last_error, state=state)
            except OSError:
                pass
        finally:
            conn.close()
            led.on()


if __name__ == "__main__":
    serve()
