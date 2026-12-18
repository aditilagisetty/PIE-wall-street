"""Runs on the Pi 5 (started by flash_via_pi.sh): flash this robot's Teensy over USB.

Refuses if a panel is connected, the ESCs are armed, or another Teensy is
already waiting in its bootloader. Always starts pi_bridge again at the end."""
import os
import subprocess
import sys
import time

import serial

PORT = "/dev/serial/by-id/usb-Teensyduino_USB_Serial_16728930-if00"


def systemctl(action):
    subprocess.run(["sudo", "-n", "systemctl", action, "pi_bridge"], check=True)


def telemetry(seconds=3.0):
    """Latest T line's fields, or None."""
    latest = None
    with serial.Serial(PORT, 115200, timeout=0.2, exclusive=True) as port:
        port.reset_input_buffer()
        port.readline()                       # may be a partial line
        end = time.monotonic() + seconds
        while time.monotonic() < end and latest is None:
            fields = port.readline().decode("ascii", "replace").strip().split(",")
            if fields[0] == "T" and len(fields) >= 16:
                latest = fields
    return latest


def flash(hex_path):
    fields = telemetry()
    if fields is None:
        sys.exit("No telemetry from the Teensy; not flashing.")
    if fields[6] != "0":
        sys.exit("The ESCs are armed; not flashing.")
    if subprocess.run(["lsusb", "-d", "16c0:0478"], stdout=subprocess.DEVNULL).returncode == 0:
        sys.exit("Another Teensy is already in its bootloader; not flashing.")
    with serial.Serial(PORT, 134):            # 134 baud = reboot into the bootloader
        time.sleep(0.2)
    subprocess.run(["teensy_loader_cli", "--mcu=TEENSY40", "-w", "-v", hex_path], check=True, timeout=40)
    end = time.monotonic() + 15
    while not os.path.exists(PORT):
        if time.monotonic() > end:
            sys.exit("Flashed, but the Teensy did not come back on USB.")
        time.sleep(0.2)
    time.sleep(1)
    print("Flashed. Teensy is back:", ",".join(telemetry(8) or ["no telemetry yet"]))


if __name__ == "__main__":
    busy = subprocess.run(["ss", "-Htn", "state", "established", "( sport = :8765 )"],
                          capture_output=True, text=True, check=True).stdout.strip()
    if busy:
        sys.exit("A panel is connected to the robot. Disconnect it first.")
    systemctl("stop")
    try:
        flash(sys.argv[1])
    finally:
        systemctl("start")
