"""
Pretend pi_bridge + Teensy, for trying the phone controller without the robot.

Listens on 127.0.0.1:8765 like pi_bridge.py and answers like test_rig.ino:
20 Hz telemetry, s / a / x / z / e commands, gliding gimbals and steering, and the
0.5 s command watchdog. A toy car moves with the props (rear pushes +x, front -x)
so speed mode has something to control. Nothing here touches hardware.

    python pi_bridge/rc_fake_bridge.py        # terminal 1
    python pi_bridge/rc_server.py             # terminal 2
    open http://localhost:8080 and enter the code rc_server prints
"""
import math
import socket
import threading
import time

WATCHDOG_S = 0.5
STEER_LIMIT = 30.6


class FakeTeensy:
    def __init__(self):
        self.gimbal = [0.0, 0.0]
        self.gimbal_target = [0.0, 0.0]
        self.throttle = [0.0, 0.0]
        self.throttle_target = [0.0, 0.0]
        self.steer = 0.0
        self.steer_target = 0.0
        self.zeros = [10.0, -20.0, 0.0, 0.0, 0.0, 0.0]
        self.armed = False
        self.last_cmd = 0.0
        self.yaw = 0.0
        self.speed = 0.0          # toy car, m/s along +x
        self.accel = 0.0
        self.speed_reports = False

    def handle(self, line):
        parts = line.split()
        if not parts:
            return []
        c = parts[0]
        if c == "s":
            v = [float(x) for x in parts[1:]]
            self.gimbal_target = v[0:2]
            self.throttle_target = [max(0.0, min(100.0, x)) for x in v[2:4]]
            if len(v) > 4:
                self.steer_target = max(-STEER_LIMIT, min(STEER_LIMIT, v[4]))
            self.last_cmd = time.monotonic()
            return []
        if c == "a":
            if any(self.throttle_target):
                return ["# not armed: set throttle to 0 first"]
            self.armed, self.last_cmd = True, time.monotonic()
            return ["# ARMED"]
        if c == "x":
            out = ["# DISARMED: stop command"] if self.armed else []
            self.armed = False
            self.throttle = [0.0, 0.0]
            self.throttle_target = [0.0, 0.0]
            return out + ["# stopped"]
        if c == "z":
            if len(parts) == 3:
                which, deg = int(parts[1]), float(parts[2])
                if 3 <= which <= 4:
                    self.zeros[which - 1] = max(-30.0, min(30.0, deg))
            return ["# zero: " + " ".join(f"{z:.1f}" for z in self.zeros),
                    f"# steering limit: {STEER_LIMIT:.1f}"]
        if c == "e":
            self.speed_reports = len(parts) > 1 and parts[1] != "0"
            return ["# speed reports " + ("on" if self.speed_reports else "off")]
        return [f"# unknown command ({c})"]

    def step(self, dt):
        if self.armed and time.monotonic() - self.last_cmd > WATCHDOG_S:
            self.armed = False
            self.throttle = [0.0, 0.0]
            return ["# DISARMED: no command for 0.5 s"]
        for i in range(2):
            step = max(-200 * dt, min(200 * dt, self.gimbal_target[i] - self.gimbal[i]))
            self.gimbal[i] += step
            target = self.throttle_target[i] if self.armed else 0.0
            self.throttle[i] += max(-100 * dt, min(100 * dt, target - self.throttle[i]))
        self.steer += max(-180 * dt, min(180 * dt, self.steer_target - self.steer))
        self.yaw += (self.throttle[0] - self.throttle[1]) * 0.02 * self.steer * dt
        # 20 % thrust ~ 1 m/s^2; rolling friction 0.3 m/s^2; drag 0.5 /s
        th = self.throttle if self.armed else [0.0, 0.0]
        push = (th[0] - th[1]) * 0.05
        friction = 0.3 * (1 if self.speed > 0 else -1) if abs(self.speed) > 1e-3 else 0.0
        self.accel = push - friction - 0.5 * self.speed
        new = self.speed + self.accel * dt
        if abs(self.speed) > 1e-3 and new * self.speed < 0 and abs(push) < 0.3:
            new = 0.0                     # friction stops it, never pushes it backwards
        if abs(new) < 1e-3 and abs(push) < 0.3:
            new, self.accel = 0.0, 0.0
        self.speed = new
        return []

    def speed_line(self):
        idle = 1 if self.throttle[0] == self.throttle[1] and 0 < self.throttle[0] <= 15 else 0
        still = 1 if self.speed == 0 and (idle or not any(self.throttle)) else 0
        return f"E,{self.speed:.3f},{self.accel:.2f},{still},0.0050,0.20,{idle}"

    def telemetry(self):
        t = int(time.monotonic() * 1000)
        p = 2 * math.sin(t / 900)
        th = self.throttle if self.armed else [0.0, 0.0]
        return (f"T,{t},{self.gimbal[0]:.1f},{self.gimbal[1]:.1f},{th[0]:.1f},{th[1]:.1f},"
                f"{1 if self.armed else 0},{self.steer:.1f},0.0,0.0,{p:.1f},0.3,{self.yaw:.1f},"
                f"0.010,-0.020,1.000,0.000")


def serve(port=8765):
    teensy = FakeTeensy()
    lock = threading.Lock()
    client = {"sock": None}

    def send(lines):
        sock = client["sock"]
        if sock is None or not lines:
            return
        try:
            sock.sendall("".join(line + "\n" for line in lines).encode())
        except OSError:
            client["sock"] = None

    def ticker():
        last = time.monotonic()
        while True:
            time.sleep(0.05)
            now = time.monotonic()
            with lock:
                out = teensy.step(now - last) + [teensy.telemetry()]
                if teensy.speed_reports:
                    out.append(teensy.speed_line())
            last = now
            send(out)

    threading.Thread(target=ticker, daemon=True).start()
    srv = socket.socket()
    srv.setsockopt(socket.SOL_SOCKET, socket.SO_REUSEADDR, 1)
    srv.bind(("127.0.0.1", port))
    srv.listen(1)
    print(f"fake bridge on 127.0.0.1:{port}", flush=True)
    while True:
        sock, _ = srv.accept()
        if client["sock"] is not None:
            with lock:
                teensy.handle("x")
            client["sock"].close()
        client["sock"] = sock
        print("client connected", flush=True)

        def reader(sock=sock):
            buf = b""
            try:
                while True:
                    data = sock.recv(1024)
                    if not data:
                        break
                    buf += data
                    while b"\n" in buf:
                        line, buf = buf.split(b"\n", 1)
                        text = line.decode().strip()
                        if text and not text.startswith("s "):
                            print(f"<- {text}", flush=True)
                        with lock:
                            out = teensy.handle(text)
                        send(out)
            except OSError:
                pass
            if client["sock"] is sock:
                client["sock"] = None
                with lock:
                    teensy.handle("x")
                print("client gone, STOP", flush=True)

        threading.Thread(target=reader, daemon=True).start()


if __name__ == "__main__":
    serve()
