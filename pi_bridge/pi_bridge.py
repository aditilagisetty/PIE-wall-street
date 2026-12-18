"""
Pi Bridge: runs on the Raspberry Pi 5 on the car.

Passes text lines between the laptop (over Wi-Fi) and the Teensy (over USB).
For the small wall panel, it also maps each raw IMU pitch sample to the two
saved servo zeros locally, avoiding laptop GUI and Wi-Fi scheduling jitter.
The Teensy runs test_rig.ino and reads the Pi on its USB port.

    laptop rig_control.py  --SSH tunnel--> pi_bridge.py --USB--> Teensy
                           <--telemetry--                <--------

Wiring: one USB cable, Pi 5 USB-A port -> Teensy micro-USB. It carries the
commands, the telemetry and firmware flashing (test_rig/flash_via_pi.sh).

Pi setup (once), from the laptop:  pi_bridge/setup_pi5.sh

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
import queue
import socket
import subprocess
import threading
import time

import serial
from wall_tracker import WallTracker

# This robot's Teensy, by USB serial number, so another Teensy is never driven by mistake.
UART_PORT = "/dev/serial/by-id/usb-Teensyduino_USB_Serial_16728930-if00"
BAUD = 1000000                 # ignored over USB
TCP_PORT = 8765                # same as PI_PORT in rig_control.py
TCP_BIND = "127.0.0.1"         # SSH tunnel only


class Bridge:
    def __init__(self, uart_port, baud, tcp_port):
        self.uart = serial.Serial(uart_port, baud, timeout=0.1, write_timeout=0.2, exclusive=True)
        self.uart.reset_input_buffer()
        self.tcp_port = tcp_port
        self.client = None
        self.lock = threading.Lock()
        self.uart_lock = threading.Lock()
        self.wall_tracker = None
        self.latest_armed = False
        self.last_teensy_telemetry_s = None
        # Pi -> laptop data goes through this queue and its own thread, so a slow
        # Wi-Fi link can never stall the UART/control loop. Oldest lines are dropped.
        self.out_q = queue.Queue(maxsize=200)

    def to_client(self, data):
        """Never blocks: queue a line for the laptop, dropping the oldest if backed up."""
        while True:
            try:
                self.out_q.put_nowait(data)
                return
            except queue.Full:
                try: self.out_q.get_nowait()
                except queue.Empty: pass

    def client_sender(self):
        """Only thread that sends telemetry/messages to the laptop."""
        while True:
            data = self.out_q.get()
            with self.lock:
                c = self.client
            if c is None:
                continue
            try:
                c.sendall(data)
            except OSError:
                self.drop(c, "send failed")

    def write_uart(self, line):
        with self.uart_lock:
            self.uart.write(line)

    def stop_wall(self, reason):
        with self.lock:
            was_active = self.wall_tracker is not None
            self.wall_tracker = None
            client = self.client
        if was_active:
            self.write_uart(b"x\n")
            print(f"wall tracking STOP: {reason}", flush=True)
            if client is not None:
                self.to_client(f"# pi: wall tracking stopped: {reason}\n".encode())

    def uart_to_client(self):
        """Teensy -> laptop, line by line (telemetry and messages)."""
        while True:
            try:
                line = self.uart.readline()
            except serial.SerialException as e:
                print(f"UART error: {e}; exiting so systemd restarts us", flush=True)
                os._exit(1)
            if not line:
                with self.lock:
                    tracker = self.wall_tracker
                if tracker is not None and tracker.expired():
                    self.stop_wall("client heartbeat or IMU stale")
                continue
            if line.startswith(b"T,"):
                received_s = time.monotonic()
                if self.last_teensy_telemetry_s is not None:
                    gap_s = received_s - self.last_teensy_telemetry_s
                    if gap_s > .12:
                        print(f"Teensy telemetry gap: {gap_s*1000:.0f} ms", flush=True)
                self.last_teensy_telemetry_s = received_s
                parts = line.decode("ascii", "replace").strip().split(",")
                if len(parts) >= 16:
                    self.latest_armed = parts[6] == "1"
                with self.lock:
                    tracker = self.wall_tracker
                if tracker is not None:
                    try:
                        if tracker.expired():
                            raise ValueError("client heartbeat or IMU stale")
                        if not self.latest_armed and (tracker.rear_pct > 0 or tracker.front_pct > 0):
                            raise ValueError("Teensy ESC arm lost")
                        self.write_uart(tracker.command_for_telemetry(line))
                        if tracker.climb_note:
                            note, tracker.climb_note = tracker.climb_note, None
                            self.to_client(f"# pi: climb {note}\n".encode())
                            print(f"wall climb {note}", flush=True)
                    except (ValueError, OSError) as error:
                        self.stop_wall(str(error))
            elif line.startswith(b"# gimbal track"):
                print(line.decode("ascii", "replace").strip(), flush=True)
            elif line.startswith(b"# softfall") or line.startswith(b"# unknown command"):
                self.softfall_message(line.decode("ascii", "replace").strip())
            with self.lock:
                c = self.client
            if c is not None:
                self.to_client(line)   # never waits on the laptop

    def softfall_message(self, text):
        """The Teensy runs soft fall; turn its reports into the laptop's "# pi:" messages."""
        with self.lock:
            tracker = self.wall_tracker
        if tracker is None or not tracker.softfall_on_teensy:
            return
        if text.startswith("# softfall active"):
            self.to_client(b"# pi: softfall active\n")
            print(f"soft fall running on the Teensy{' (dry)' if 'dry' in text else ''}", flush=True)
        elif text.startswith("# softfall switched"):
            self.to_client(b"# pi: softfall switched\n")
            print("soft fall: below trigger angle, gimbals switched", flush=True)
        elif text.startswith("# softfall front jump"):
            print("soft fall: " + text[len("# softfall "):], flush=True)
        elif text.startswith("# softfall rear cut"):
            print("soft fall: tipping, rear cut", flush=True)
        elif text.startswith("# softfall done:"):
            self.stop_wall("soft fall finished: " + text.split(":", 1)[1].strip())
        elif text.startswith(("# softfall aborted:", "# softfall refused:")):
            self.stop_wall("Teensy soft fall " + text[len("# softfall "):])
        elif text.startswith("# unknown command"):
            self.stop_wall("Teensy firmware has no soft fall (f); flash the updated test_rig.ino")

    def drop(self, c, why):
        with self.lock:
            if self.client is not c:
                return
            self.client = None
        self.stop_wall("laptop disconnected")
        self.write_uart(b"x\n")        # props off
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
                        if line.strip() == b"x":
                            self.stop_wall("operator stop")
                        with self.lock:
                            wall_active = self.wall_tracker is not None
                        if wall_active and line.strip().startswith(b"s "):
                            self.to_client(b"# pi: direct servo commands refused while wall tracking\n")
                        else:
                            self.write_uart(line + b"\n")
        except OSError:
            pass
        self.drop(c, "disconnected")

    def pi_command(self, c, cmd):
        """Pi-local tracking commands and safe power-off."""
        parts = cmd.split()
        if parts[:2] == ["!wall", "start"]:
            try:
                if len(parts) != 11:
                    raise ValueError("expected seven calibration numbers, IMU zero, and front mode")
                if self.latest_armed:
                    raise ValueError("disarm ESCs before starting wall tracking")
                tracker = WallTracker(*(float(v) for v in parts[2:9]),
                                      front_mode=parts[10],
                                      imu_zero_raw_deg=float(parts[9]))
                with self.lock:
                    self.wall_tracker = tracker
                self.to_client(b"# pi: wall tracking active\n")
            except ValueError as error:
                self.to_client(f"# pi: wall tracking refused: {error}\n".encode())
        elif parts[:2] == ["!wall", "thrust"]:
            try:
                if len(parts) != 4:
                    raise ValueError("expected rear and front ESC percentages")
                with self.lock:
                    if self.wall_tracker is None:
                        raise ValueError("wall tracking is not active")
                    self.wall_tracker.set_thrust(float(parts[2]), float(parts[3]))
            except ValueError as error:
                self.stop_wall(str(error))
        elif parts[:2] == ["!wall", "steer"]:
            try:
                if len(parts) != 3:
                    raise ValueError("expected one steering angle")
                with self.lock:
                    if self.wall_tracker is None:
                        raise ValueError("wall tracking is not active")
                    self.wall_tracker.set_steer(float(parts[2]))
            except ValueError as error:      # never stop the motors over steering
                self.to_client(f"# pi: steering refused: {error}\n".encode())
        elif parts == ["!wall", "flipdown"]:
            with self.lock:                  # done on the next IMU sample; refusal keeps the climb running
                if self.wall_tracker is not None:
                    self.wall_tracker.flipdown_requested = True
        elif parts == ["!wall", "toclimb"]:
            with self.lock:                  # done on the next IMU sample; refusal keeps the flip-up running
                if self.wall_tracker is not None:
                    self.wall_tracker.climb_requested = True
        elif parts[:2] == ["!wall", "climb"]:
            try:
                if len(parts) != 3:
                    raise ValueError("expected one climb angle")
                with self.lock:
                    if self.wall_tracker is None:
                        raise ValueError("wall tracking is not active")
                    self.wall_tracker.set_climb_angle(float(parts[2]))
            except ValueError as error:      # keep the current angle: stopping would drop the robot
                self.to_client(f"# pi: climb angle refused: {error}\n".encode())
        elif parts[:2] == ["!wall", "pflip"]:
            try:
                if len(parts) != 4 + 91:
                    raise ValueError("expected rear %, ramp s and 91 front % values")
                with self.lock:
                    if self.wall_tracker is None:
                        raise ValueError("wall tracking is not active")
                    if not self.latest_armed:
                        raise ValueError("ESCs are not armed")
                    self.wall_tracker.set_pflip(float(parts[2]), float(parts[3]),
                                                [float(v) for v in parts[4:]])
                self.to_client(b"# pi: pflip active\n")
                print("P flip-up started", flush=True)
            except ValueError as error:
                self.stop_wall(str(error))
        elif parts[:2] == ["!wall", "softfall"]:
            try:
                if len(parts) != 10:
                    raise ValueError("expected front %, rear %, front ramp, rear ramp, final front %, "
                                     "final ramp, final delay, rear hold")
                with self.lock:
                    if self.wall_tracker is None:
                        raise ValueError("wall tracking is not active")
                    values = [float(v) for v in parts[2:10]]
                    # Dry run (all thrusts 0) is allowed disarmed: servos only.
                    if not self.latest_armed and any(values[i] != 0 for i in (0, 1, 4)):
                        raise ValueError("ESCs are not armed")
                    self.wall_tracker.set_softfall(*values)
                    command = self.wall_tracker.teensy_softfall_command()
                # The Teensy runs it from here; it answers "# softfall active",
                # which softfall_message passes on to the laptop.
                self.write_uart(command)
                print("soft fall sent to the Teensy", flush=True)
            except ValueError as error:
                self.stop_wall(str(error))
        elif parts == ["!wall", "heartbeat"]:
            with self.lock:
                if self.wall_tracker is not None:
                    self.wall_tracker.heartbeat()
        elif parts == ["!wall", "stop"]:
            self.stop_wall("operator stop")
        if cmd == "!shutdown":
            self.stop_wall("Pi shutdown")
            self.write_uart(b"x\n")    # props off first
            try:
                self.to_client(b"# pi: shutting down now. Unplug power when the green light stays off.\n")
            except OSError:
                pass
            print("shutdown requested by the laptop", flush=True)
            subprocess.Popen(["sudo", "-n", "/usr/sbin/shutdown", "now"])
        elif parts[:1] != ["!wall"]:
            try:
                self.to_client(f"# pi: unknown command {cmd} (try !shutdown)\n".encode())
            except OSError:
                pass

    def serve(self):
        threading.Thread(target=self.uart_to_client, daemon=True).start()
        threading.Thread(target=self.client_sender, daemon=True).start()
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
            while True:                      # don't replay stale lines to a new laptop
                try: self.out_q.get_nowait()
                except queue.Empty: break
            if old is not None:
                self.stop_wall("new laptop connection")
                self.write_uart(b"x\n")
                try:
                    old.close()
                except OSError:
                    pass
                print("new laptop replaced the old one, sent STOP", flush=True)
            print(f"laptop connected from {addr[0]}", flush=True)
            threading.Thread(target=self.client_to_uart, args=(c, addr), daemon=True).start()


def main():
    ap = argparse.ArgumentParser(description="Wi-Fi <-> Teensy USB bridge for the car.")
    ap.add_argument("--uart", default=UART_PORT)
    ap.add_argument("--baud", type=int, default=BAUD)
    ap.add_argument("--port", type=int, default=TCP_PORT)
    args = ap.parse_args()
    Bridge(args.uart, args.baud, args.port).serve()   # systemd restarts it if it dies


if __name__ == "__main__":
    main()
