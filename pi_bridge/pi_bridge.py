"""
Pi Bridge: runs on the Raspberry Pi Zero 2 W on the car.

Passes text lines between rig_control.py on the laptop (over Wi-Fi) and the
Teensy (over UART). The Teensy runs test_rig.ino and reads the Pi on Serial2.

    laptop rig_control.py  --SSH tunnel--> pi_bridge.py --UART--> Teensy
                           <--telemetry--                <--------

Wiring (see wiring/wallstreet_wiring.kicad_sch):
    Pi pin 8  (GPIO14 TXD) -> Teensy 7 (RX2)
    Pi pin 10 (GPIO15 RXD) <- Teensy 8 (TX2)
    Pi GND -> common GND. Both sides are 3.3 V, no level shifter needed.

Pi setup (once):
    1. sudo raspi-config -> Interface Options -> Serial Port:
         "login shell over serial?" -> No
         "serial port hardware enabled?" -> Yes
       Then reboot. (If the login shell stays on, the Pi's boot messages get
       sent to the Teensy as commands.)
    2. sudo apt install python3-serial
    3. Copy this folder to the Pi, e.g. /home/pi/pi_bridge
    4. Test:  python3 pi_bridge.py
    5. Start on boot:
         sudo cp pi_bridge.service /etc/systemd/system/
         sudo systemctl enable --now pi_bridge

In rig_control.py, pick "Wi-Fi: Pi ..." in the port list and Connect.

Safety:
    - Only one laptop at a time. A new connection replaces the old one.
    - When the laptop disconnects (or Wi-Fi drops and the socket dies), the
      bridge sends STOP (x) to the Teensy right away.
    - Even if this bridge hangs, the Teensy stops the props by itself after
      0.5 s without commands.
    - The TCP listener is bound to Pi loopback; connect through the SSH tunnel
      started by test_rig/run_control.sh.

Pi commands (handled here, not sent to the Teensy):
    !shutdown   stop the props, then power the Pi off safely
                (rig_control.py "Shut down Pi" button)
"""

import argparse
import os
import socket
import subprocess
import threading

import serial

UART_PORT = "/dev/serial0"     # the Pi's GPIO14/15 UART
BAUD = 115200                  # same as test_rig.ino
TCP_PORT = 8765                # same as PI_PORT in rig_control.py
TCP_BIND = "127.0.0.1"         # SSH tunnel only


class Bridge:
    def __init__(self, uart_port, baud, tcp_port):
        self.uart = serial.Serial(uart_port, baud, timeout=0.1)
        self.tcp_port = tcp_port
        self.client = None
        self.lock = threading.Lock()

    def uart_to_client(self):
        """Teensy -> laptop, line by line (telemetry and messages)."""
        while True:
            try:
                line = self.uart.readline()
            except serial.SerialException as e:
                print(f"UART error: {e}; exiting so systemd restarts us", flush=True)
                os._exit(1)
            if not line:
                continue
            with self.lock:
                c = self.client
            if c is None:
                continue
            try:
                c.sendall(line)
            except OSError:
                self.drop(c, "send failed")

    def drop(self, c, why):
        with self.lock:
            if self.client is not c:
                return
            self.client = None
        self.uart.write(b"x\n")        # props off
        try:
            c.close()
        except OSError:
            pass
        print(f"laptop gone ({why}), sent STOP", flush=True)

    def client_to_uart(self, c, addr):
        """Laptop -> Teensy, line by line. Lines starting with "!" are for the Pi itself."""
        buf = b""
        try:
            while True:
                data = c.recv(1024)
                if not data:
                    break
                buf += data
                while b"\n" in buf:
                    line, buf = buf.split(b"\n", 1)
                    if line.strip().startswith(b"!"):
                        self.pi_command(c, line.strip().decode(errors="replace"))
                    else:
                        self.uart.write(line + b"\n")
        except OSError:
            pass
        self.drop(c, "disconnected")

    def pi_command(self, c, cmd):
        """Commands for the Pi, not the Teensy: !shutdown (safe power-off)."""
        if cmd == "!shutdown":
            self.uart.write(b"x\n")    # props off first
            try:
                c.sendall(b"# pi: shutting down now. Unplug power when the green light stays off.\n")
            except OSError:
                pass
            print("shutdown requested by the laptop", flush=True)
            subprocess.Popen(["sudo", "-n", "/usr/sbin/shutdown", "now"])
        else:
            try:
                c.sendall(f"# pi: unknown command {cmd} (try !shutdown)\n".encode())
            except OSError:
                pass

    def serve(self):
        threading.Thread(target=self.uart_to_client, daemon=True).start()
        srv = socket.socket(socket.AF_INET, socket.SOCK_STREAM)
        srv.setsockopt(socket.SOL_SOCKET, socket.SO_REUSEADDR, 1)
        srv.bind((TCP_BIND, self.tcp_port))
        srv.listen(1)
        print(f"pi_bridge: {self.uart.port} @ {self.uart.baudrate} <-> TCP port {self.tcp_port}",
              flush=True)
        while True:
            c, addr = srv.accept()
            c.setsockopt(socket.IPPROTO_TCP, socket.TCP_NODELAY, 1)
            c.setsockopt(socket.SOL_SOCKET, socket.SO_KEEPALIVE, 1)
            with self.lock:
                old, self.client = self.client, c
            if old is not None:
                self.uart.write(b"x\n")
                try:
                    old.close()
                except OSError:
                    pass
                print("new laptop replaced the old one, sent STOP", flush=True)
            print(f"laptop connected from {addr[0]}", flush=True)
            threading.Thread(target=self.client_to_uart, args=(c, addr), daemon=True).start()


def main():
    ap = argparse.ArgumentParser(description="Wi-Fi <-> Teensy UART bridge for the car.")
    ap.add_argument("--uart", default=UART_PORT)
    ap.add_argument("--baud", type=int, default=BAUD)
    ap.add_argument("--port", type=int, default=TCP_PORT)
    args = ap.parse_args()
    Bridge(args.uart, args.baud, args.port).serve()   # systemd restarts it if it dies


if __name__ == "__main__":
    main()
