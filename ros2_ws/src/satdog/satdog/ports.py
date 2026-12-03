"""Work out which USB serial port is the Lidar and which is the servo ESP32 by asking each one.

    python3 -m satdog.ports        prints what is plugged in where

- RPLidar: answers its GET_INFO request (0xA5 0x50) with the descriptor 0xA5 0x5A 0x14. Tried at 256000 baud
  (A2M12/A3/S-series) and 115200 (A1/A2M8), so the baud is detected too.
- Servo ESP32: opening the port resets it and it prints a start-up line at 115200 baud.
Ports are reported by their /dev/serial/by-id name when there is one (stable across reboots).
"""
import glob
import os
import time

import serial

LIDAR_BAUDS = (256000, 115200)
ESP_BAUD = 115200
ESP_WAIT = 3.0   # seconds for the ESP32 to reboot and print its banner


def candidates():
    """Every USB serial device, preferring by-id names, without duplicates."""
    by_id = {os.path.realpath(p): p for p in glob.glob("/dev/serial/by-id/*")}
    ttys = sorted(glob.glob("/dev/ttyUSB*") + glob.glob("/dev/ttyACM*"))
    return [by_id.get(t, t) for t in ttys]


def is_lidar(port):
    """Lidar baud rate if an RPLidar answers on port, else None."""
    for baud in LIDAR_BAUDS:
        try:
            with serial.Serial(port, baud, timeout=0.5) as s:
                s.dtr = False            # DTR high stops the RPLidar's motor on some adapters
                s.write(b"\xa5\x25")   # STOP: it may still be streaming a scan from a killed driver
                time.sleep(0.1)
                s.reset_input_buffer()
                s.write(b"\xa5\x50")   # GET_INFO; the reply starts with the descriptor A5 5A 14
                if b"\xa5\x5a\x14" in s.read(64):
                    return baud
        except (serial.SerialException, OSError):
            return None
    return None


def esp_banner(port):
    """What an ESP32 on port prints after being reset (b"" if it isn't one): the servo firmware's
    banner starts with "robodog"."""
    try:
        with serial.Serial(port, ESP_BAUD, timeout=0.2) as s:
            s.dtr, s.rts = False, True    # pulse EN: reset the ESP32 even if opening the port didn't
            time.sleep(0.1)
            s.rts = False
            text, end = b"", time.time() + ESP_WAIT
            while time.time() < end:
                text += s.read(256)
            return text if looks_like_text(text) else b""
    except (serial.SerialException, OSError):
        return b""


def looks_like_text(data):
    """At least one line of mostly printable ASCII (the ESP32's boot ROM spam counts too)."""
    printable = sum(32 <= b < 127 or b in (9, 10, 13) for b in data)
    return b"\n" in data and printable >= 0.8 * len(data)


def detect():
    """{"lidar": port or None, "lidar_baud": int or None, "servo": port or None}"""
    found = {"lidar": None, "lidar_baud": None, "servo": None}
    talkers = []                     # (is the servo firmware, port) for every port that printed text
    for port in candidates():
        if found["lidar"] is None and (baud := is_lidar(port)):
            found["lidar"], found["lidar_baud"] = port, baud
        elif banner := esp_banner(port):
            talkers.append((b"robodog" in banner.lower(), port))
    # the servo firmware's banner wins; otherwise any ESP (ponytail: tell ESPs apart by banner once the IMU one exists)
    if talkers:
        found["servo"] = max(talkers, key=lambda t: t[0])[1]
    return found


if __name__ == "__main__":
    assert looks_like_text(b"robodog forward/backward ... servos LIMP. Type stand\r\n")
    assert not looks_like_text(bytes(range(128, 256)) + b"\n")
    assert not looks_like_text(b"")
    import os, sys
    found = detect()
    if "--env" in sys.argv:   # for systemd: python3 -m satdog.ports --env > /run/satdog/ports.env
        lidar = os.path.realpath(found["lidar"] or "")
        # no ESP found: wait on the first ttyUSB the Lidar isn't using; the bridge retries (as in the launch file)
        servo = found["servo"] or next(t for t in (f"/dev/ttyUSB{i}" for i in range(4)) if t != lidar)
        print(f"LIDAR_PORT={found['lidar'] or ''}\nLIDAR_BAUD={found['lidar_baud'] or 256000}\nSERVO_PORT={servo}")
    else:
        print(found)
