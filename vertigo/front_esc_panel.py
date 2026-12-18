"""Minimal front ESC (Teensy pin 11) test panel with command latency probes.

The Teensy has one shared ESC arm state. Pin 12 receives its minimum 1000 us
pulse while this panel is armed, so disconnect the rear motor for a true
single-motor test.
"""
import csv
from datetime import datetime
import math
from pathlib import Path
import queue
import statistics
import threading
import time
import tkinter as tk
from tkinter import messagebox, ttk

from .hardware import HardwareError, PoweredPiLink


MIN_US = 1000
MAX_US = 2000
ARM_HOLD_S = 3.0


def send_timed_front_command(link, rear_servo, front_servo, pulse_us, sequence):
    """Send pin 11 command then a receipt probe, preserving UART line order."""
    link.send_actuators(rear_servo, front_servo, MIN_US, pulse_us)
    sent_ns = time.monotonic_ns()
    link.send_timing_probe(sequence)
    return sent_ns


class FrontEscPanel:
    def __init__(self, root):
        self.root = root
        root.title("Front ESC pin 11 test")
        root.geometry("690x365")
        self.link = None
        self.events = queue.Queue()
        self.stop_event = threading.Event()
        self.command_lock = threading.Lock()
        self.worker = None
        self.closed = False
        self.state = "DISCONNECTED"
        self.pulse = tk.DoubleVar(value=MIN_US)
        self.requested_pulse = MIN_US
        self.change_sequence = 0
        self.latest_change = None
        self.last_probed_sequence = 0
        self.pending_probes = {}
        self.timing_rows = []
        self.missed_probes = 0
        self.timing_file = None

        frame = ttk.Frame(root, padding=18)
        frame.pack(fill="both", expand=True)
        row = ttk.Frame(frame)
        row.pack(fill="x")
        self.connect_button = ttk.Button(row, text="Connect", command=self.connect)
        self.connect_button.pack(side="left", padx=(0, 8))
        self.arm_button = ttk.Button(row, text="Arm pin 11 ESC", command=self.arm, state="disabled")
        self.arm_button.pack(side="left", padx=(0, 8))
        ttk.Button(row, text="STOP / Disarm", command=self.stop).pack(side="left")

        self.status = tk.StringVar(value="Disconnected. No ESC PWM output.")
        ttk.Label(frame, textvariable=self.status, font=("TkDefaultFont", 11, "bold"),
                  wraplength=610).pack(fill="x", pady=(18, 12))

        self.pulse_text = tk.StringVar(value="Pin 11 command: 1000 µs (minimum)")
        ttk.Label(frame, textvariable=self.pulse_text).pack(anchor="w")
        self.slider = ttk.Scale(frame, from_=MIN_US, to=MAX_US, variable=self.pulse,
                                command=self._pulse_changed, state="disabled")
        self.slider.pack(fill="x", pady=(5, 15))

        self.telemetry = tk.StringVar(value="Teensy telemetry: waiting")
        ttk.Label(frame, textvariable=self.telemetry, wraplength=610).pack(anchor="w")
        self.timing_text = tk.StringVar(value="Latency: change the slider after arming to measure")
        ttk.Label(frame, textvariable=self.timing_text, wraplength=650,
                  font=("TkDefaultFont", 10, "bold")).pack(anchor="w", pady=(10, 0))
        ttk.Label(frame, text="Pin 12 remains at 1000 µs while armed. This is a commanded pulse, not measured motor thrust.",
                  wraplength=610).pack(anchor="w", pady=(12, 0))
        root.protocol("WM_DELETE_WINDOW", self.close)
        root.after(50, self._tick)

    def _pulse_changed(self, value):
        new_pulse = round(float(value))
        if new_pulse != self.requested_pulse and self.state == "ACTIVE":
            self.change_sequence += 1
            self.latest_change = (self.change_sequence, time.monotonic_ns(), new_pulse)
        self.requested_pulse = new_pulse
        self.pulse_text.set(f"Pin 11 command: {self.requested_pulse:.0f} µs")

    def connect(self):
        if self.state != "DISCONNECTED":
            return
        self.state = "CONNECTING"
        self.connect_button.configure(state="disabled")
        self.status.set("Connecting; ESCs remain disarmed…")

        def work():
            link = PoweredPiLink()
            try:
                link.connect()  # Sends STOP before requesting telemetry.
                deadline = time.monotonic() + 4
                while time.monotonic() < deadline:
                    try:
                        link.assert_telemetry()
                        break
                    except HardwareError:
                        time.sleep(.05)
                link.assert_telemetry()
                if link.latest["armed"]:
                    raise HardwareError("Teensy is already armed; stop it before this test")
                if self.closed:
                    link.disconnect()
                else:
                    self.events.put(("connected", link))
            except Exception as error:
                link.disconnect()
                self.events.put(("error", str(error)))

        threading.Thread(target=work, daemon=True).start()

    def arm(self):
        if self.state != "DISARMED" or self.link is None:
            return
        if self.pulse.get() > MIN_US + 1:
            messagebox.showerror("Pin 11 ESC", "Set the slider to 1000 µs before arming.")
            return
        if not messagebox.askyesno("Arm front ESC on pin 11",
                "The Teensy arms both ESC outputs together. Is the rear motor disconnected, "
                "the front prop guarded, the rig restrained, and an independent power cutoff ready?\n\n"
                "Pin 11 will hold 1000 µs for 3 seconds before the slider is enabled."):
            return
        self.state = "ARMING"
        self.arm_button.configure(state="disabled")
        self.stop_event.clear()
        self.timing_rows.clear()
        self.pending_probes.clear()
        self.missed_probes = 0
        self.latest_change = None
        self.timing_file = Path("experiments") / ("front_esc_latency_" + datetime.now().strftime("%Y_%m_%d_%H_%M_%S") + ".csv")
        self.timing_text.set("Latency: change the slider after the 3-second arm hold")
        self.status.set("Arming at 1000 µs; waiting 3 seconds…")
        self.worker = threading.Thread(target=self._run, daemon=True)
        self.worker.start()

    def _run(self):
        try:
            self.link.assert_telemetry()
            if self.link.servo_only_confirmed:
                raise HardwareError("Teensy is locked in servo-only mode; reboot before ESC testing")
            rear_servo, front_servo = self.link.latest["gimbal_deg"]
            self.link.arm_escs()
            if self.stop_event.is_set():
                return
            ready_at = time.monotonic() + ARM_HOLD_S
            while not self.stop_event.is_set():
                self.link.assert_telemetry()
                if not self.link.latest["armed"]:
                    raise HardwareError("Teensy ESC arm was lost")
                ready = time.monotonic() >= ready_at
                pulse = self.requested_pulse if ready else MIN_US
                with self.command_lock:
                    if self.stop_event.is_set():
                        break
                    change = self.latest_change
                    if ready and change is not None and change[0] != self.last_probed_sequence:
                        sequence, changed_ns, changed_pulse = change
                        sent_ns = send_timed_front_command(
                            self.link, rear_servo, front_servo, pulse, sequence)
                        self.pending_probes[sequence] = (changed_ns, sent_ns, changed_pulse)
                        self.last_probed_sequence = sequence
                    else:
                        self.link.send_actuators(rear_servo, front_servo, MIN_US, pulse)
                if ready and self.state == "ARMING":
                    self.events.put(("ready",))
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
        self.slider.configure(state="disabled")
        self.pulse.set(MIN_US)
        self.requested_pulse = MIN_US
        self.pulse_text.set("Pin 11 command: 1000 µs (minimum)")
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
            self.status.set("Stopped; ESCs disarmed.")
        self._save_timings()

    def _save_timings(self):
        if not self.timing_rows or self.timing_file is None:
            return
        self.timing_file.parent.mkdir(parents=True, exist_ok=True)
        with self.timing_file.open("w", newline="") as file:
            writer = csv.DictWriter(file, fieldnames=self.timing_rows[0].keys())
            writer.writeheader()
            writer.writerows(self.timing_rows)

    def _tick(self):
        if self.closed:
            return
        while True:
            try:
                event = self.events.get_nowait()
            except queue.Empty:
                break
            if event[0] == "connected":
                self.link = event[1]
                self.state = "DISARMED"
                self.arm_button.configure(state="normal")
                self.status.set("Connected; ESCs disarmed. Pin 11 slider stays locked until armed.")
            elif event[0] == "error":
                self.state = "DISCONNECTED"
                self.connect_button.configure(state="normal")
                self.status.set(f"Connection failed: {event[1]}")
            elif event[0] == "ready" and self.state == "ARMING":
                self.state = "ACTIVE"
                self.slider.configure(state="normal")
                self.status.set("Pin 11 ready. Raise the pulse slider slowly; pin 12 stays at minimum.")
            elif event[0] == "abort":
                self.stop_event.set()
                self.state = "ABORT"
                self.slider.configure(state="disabled")
                self.pulse.set(MIN_US)
                self.requested_pulse = MIN_US
                self.status.set(f"ABORT: {event[1]}; ESCs disarmed. Reconnect before another test.")
                self.arm_button.configure(state="disabled")
                self._save_timings()
        if self.link:
            while True:
                try:
                    sequence, teensy_us, received_ns = self.link.timing_queue.get_nowait()
                except queue.Empty:
                    break
                sent = self.pending_probes.pop(sequence, None)
                if sent is None:
                    continue
                changed_ns, sent_ns, pulse = sent
                gui_ms = (sent_ns - changed_ns) / 1e6
                receipt_ms = (received_ns - changed_ns) / 1e6
                if not (math.isfinite(gui_ms) and math.isfinite(receipt_ms)
                        and 0 <= gui_ms <= receipt_ms):
                    continue
                self.timing_rows.append(dict(sequence=sequence, pin11_pulse_us=pulse,
                                             slider_monotonic_ns=changed_ns,
                                             socket_send_monotonic_ns=sent_ns,
                                             ack_received_monotonic_ns=received_ns,
                                             teensy_micros=teensy_us,
                                             gui_to_send_ms=round(gui_ms, 3),
                                             gui_to_teensy_ack_ms=round(receipt_ms, 3)))
                self._save_timings()
                latencies = sorted(row["gui_to_teensy_ack_ms"] for row in self.timing_rows)
                p95 = latencies[math.ceil(.95 * len(latencies)) - 1]
                median = statistics.median(latencies)
                self.timing_text.set(
                    f"Latency: GUI→send {gui_ms:.1f} ms; GUI→Teensy ACK {receipt_ms:.1f} ms "
                    f"(median {median:.1f}, p95 {p95:.1f} ms, n={len(latencies)}). "
                    "ACK includes return path; it is an upper bound on command receipt.")
            expired = [seq for seq, (_, sent_ns, _) in self.pending_probes.items()
                       if time.monotonic_ns() - sent_ns > 1_000_000_000]
            for seq in expired:
                self.pending_probes.pop(seq, None)
                self.missed_probes += 1
            if self.missed_probes:
                self.timing_text.set(self.timing_text.get() +
                                     f"  Missing ACKs: {self.missed_probes} (check Teensy firmware).")
        if self.link and not self.link.closed and self.link.latest:
            sample = self.link.latest
            self.telemetry.set(f"IMU pitch {sample['pitch_deg']:.1f}°  |  "
                               f"pin 11 reported {sample['esc_pct'][1]:.1f}%  |  "
                               f"pin 12 reported {sample['esc_pct'][0]:.1f}%  |  "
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
    FrontEscPanel(root)
    root.mainloop()
