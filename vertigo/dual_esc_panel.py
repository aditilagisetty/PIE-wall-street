"""Manual two-ESC pulse test. No IMU angle is used for control."""

import queue
import threading
import time
import tkinter as tk
from tkinter import messagebox, ttk

from .hardware import HardwareError, PoweredPiLink


MIN_US = 1000
MAX_US = 2000


class DualEscPanel:
    def __init__(self, root):
        self.root = root
        root.title("ESC test — pins 12 and 11")
        root.geometry("660x310")
        self.link = None
        self.events = queue.Queue()
        self.stop_event = threading.Event()
        self.command_lock = threading.Lock()
        self.state = "DISCONNECTED"
        self.closed = False
        self.pulses = [tk.DoubleVar(value=MIN_US), tk.DoubleVar(value=MIN_US)]
        self.requested_pulses = [MIN_US, MIN_US]
        self.values = [tk.StringVar(value="1000 µs (0%)") for _ in range(2)]
        self.status = tk.StringVar(value="Disconnected. ESC outputs off.")
        self.telemetry = tk.StringVar(value="Teensy telemetry: waiting")

        frame = ttk.Frame(root, padding=18)
        frame.pack(fill="both", expand=True)
        row = ttk.Frame(frame)
        row.pack(fill="x")
        self.connect_button = ttk.Button(row, text="Connect", command=self.connect)
        self.connect_button.pack(side="left", padx=(0, 8))
        self.arm_button = ttk.Button(row, text="Arm both ESCs", command=self.arm, state="disabled")
        self.arm_button.pack(side="left", padx=(0, 8))
        ttk.Button(row, text="STOP / Disarm", command=self.stop).pack(side="left")
        ttk.Label(frame, textvariable=self.status, wraplength=620).pack(fill="x", pady=(15, 12))
        self.sliders = []
        for index, pin in enumerate((12, 11)):
            ttk.Label(frame, text=f"Pin {pin} ESC").pack(anchor="w")
            ttk.Label(frame, textvariable=self.values[index]).pack(anchor="e")
            slider = ttk.Scale(frame, from_=MIN_US, to=MAX_US,
                               variable=self.pulses[index], state="disabled",
                               command=lambda value, i=index: self._changed(i, value))
            slider.pack(fill="x", pady=(2, 10))
            self.sliders.append(slider)
        ttk.Label(frame, textvariable=self.telemetry).pack(anchor="w")
        root.protocol("WM_DELETE_WINDOW", self.close)
        root.after(50, self._tick)

    def _changed(self, index, value):
        pulse = round(float(value))
        self.requested_pulses[index] = pulse
        self.values[index].set(f"{pulse} µs ({(pulse - MIN_US) / 10:.1f}%)")

    def connect(self):
        if self.state != "DISCONNECTED":
            return
        self.state = "CONNECTING"
        self.connect_button.configure(state="disabled")
        self.status.set("Connecting; both ESCs remain disarmed…")

        def worker():
            link = PoweredPiLink()
            try:
                link.connect()  # Sends STOP before accepting a new test session.
                deadline = time.monotonic() + 4
                while time.monotonic() < deadline:
                    try:
                        link.assert_telemetry()
                        break
                    except HardwareError:
                        time.sleep(.05)
                link.assert_telemetry()
                if link.latest["armed"]:
                    raise HardwareError("Teensy already armed; stop the other dashboard first")
                self.events.put(("connected", link))
            except Exception as error:
                link.disconnect()
                self.events.put(("error", str(error)))

        threading.Thread(target=worker, daemon=True).start()

    def arm(self):
        if self.state != "DISARMED" or self.link is None:
            return
        if any(v.get() > MIN_US + 1 for v in self.pulses):
            self.status.set("Set both sliders to 1000 µs before arming.")
            return
        if not messagebox.askyesno("Arm both ESCs", "Both ESCs will be armed. Is the robot restrained, "
                "the prop area clear, and an independent power cutoff ready?"):
            return
        self.state = "ARMING"
        self.arm_button.configure(state="disabled")
        self.stop_event.clear()
        threading.Thread(target=self._run, daemon=True).start()

    def _run(self):
        try:
            self.link.assert_telemetry()
            if self.link.servo_only_confirmed:
                raise HardwareError("Teensy is locked in servo-only mode; reboot before ESC testing")
            rear_servo, front_servo = self.link.latest["gimbal_deg"]
            self.link.arm_escs()
            self.events.put(("arming", None))
            ready_at = time.monotonic() + 3.0
            while not self.stop_event.is_set():
                self.link.assert_telemetry()
                if not self.link.latest["armed"]:
                    raise HardwareError("Teensy ESC arm was lost")
                ready = time.monotonic() >= ready_at
                with self.command_lock:
                    if self.stop_event.is_set():
                        break
                    rear_us, front_us = self.requested_pulses if ready else (MIN_US, MIN_US)
                    self.link.send_actuators(rear_servo, front_servo, rear_us, front_us)
                if ready and self.state == "ARMING":
                    self.events.put(("ready", None))
                self.stop_event.wait(.1)
        except Exception as error:
            if not self.stop_event.is_set():
                self.events.put(("abort", str(error)))
        finally:
            with self.command_lock:
                try:
                    self.link.send_stop()
                except (HardwareError, AttributeError):
                    pass

    def stop(self):
        self.stop_event.set()
        for slider, pulse, value in zip(self.sliders, self.pulses, self.values):
            slider.configure(state="disabled")
            pulse.set(MIN_US)
            value.set("1000 µs (0%)")
        self.requested_pulses = [MIN_US, MIN_US]
        if self.link and not self.link.closed:
            with self.command_lock:
                try:
                    self.link.send_stop()
                except HardwareError as error:
                    self.status.set(f"STOP send failed: {error}")
                    return
        if self.state not in ("DISCONNECTED", "ABORT"):
            self.state = "DISARMED"
            self.arm_button.configure(state="normal" if self.link and not self.link.closed else "disabled")
            self.status.set("Stopped; both ESCs disarmed.")

    def _tick(self):
        if self.closed:
            return
        while True:
            try:
                event, payload = self.events.get_nowait()
            except queue.Empty:
                break
            if event == "connected":
                self.link = payload
                self.state = "DISARMED"
                self.arm_button.configure(state="normal")
                self.status.set("Connected. Both sliders unlock after arming.")
            elif event == "error":
                self.state = "DISCONNECTED"
                self.connect_button.configure(state="normal")
                self.status.set(f"Connection failed: {payload}")
            elif event == "arming":
                self.status.set("Arming: both ESCs held at 1000 µs for 3 seconds…")
            elif event == "ready" and self.state == "ARMING":
                self.state = "ACTIVE"
                for slider in self.sliders:
                    slider.configure(state="normal")
                self.status.set("Both ESC sliders active. STOP disarms both.")
            elif event == "abort":
                self.stop_event.set()
                self.state = "ABORT"
                for slider in self.sliders:
                    slider.configure(state="disabled")
                self.status.set(f"ABORT: {payload}. Both ESCs disarmed; reconnect before retesting.")
                self.arm_button.configure(state="disabled")
        if self.link and self.link.latest:
            sample = self.link.latest
            rear, front = sample["esc_pct"]
            self.telemetry.set(f"Teensy reports rear pin 12: {rear:.1f}%  |  front pin 11: {front:.1f}%  |  "
                               f"{'ARMED' if sample['armed'] else 'disarmed'}")
        self.root.after(50, self._tick)

    def close(self):
        self.stop()
        self.closed = True
        if self.link:
            self.link.disconnect()
        self.root.destroy()


def main():
    root = tk.Tk()
    DualEscPanel(root)
    root.mainloop()
