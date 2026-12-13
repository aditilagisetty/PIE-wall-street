# Phone RC controller

Drive the car on the floor from a phone browser. Use the left stick for throttle and the right stick for steering.

```
phone --Wi-Fi--> rc_server.py (Pi, port 8080) --127.0.0.1:8765--> pi_bridge.py --UART--> Teensy
```

`rc_server.py` connects to `pi_bridge.py` the same way the laptop apps do. All
of the bridge's safety rules still apply, and `pi_bridge.py` is unchanged.
**Use only one at a time:** if a laptop dashboard connects to the bridge, it
takes over and the phone shows "No robot link". Tap **Retry link** to take the
link back.

## Files

| File | What it is |
| --- | --- |
| `rc_server.py` | Web server and all safety logic. Python standard library only. |
| `rc_web/` | The phone page: `index.html`, `style.css`, `app.js` |
| `rc_server.service` | systemd unit so it starts on boot |
| `rc_config.json` | Made on first start. Holds the access code and settings. Not in git. |
| `rc_fake_bridge.py` | A pretend Teensy for trying the page without the robot |

## 1. Teensy firmware (steering)

`test_rig/test_rig.ino` now drives the two front steering servos:

| Servo | Teensy pin |
| --- | ---: |
| Left front wheel | 4 |
| Right front wheel | 5 |

Before you flash, set these at the top of the sketch:

- `TRACK_MM`: distance between the two front steering pivots. **It is a 250 mm placeholder right now, so measure it.**
- `WHEELBASE_MM`: front axle to rear axle (set to 481 mm from `vertigo/config.py`; check it).
- `WHEEL_LIMIT_DEG` = 35: the most either wheel may turn. With the numbers above, the full stick gives a 30.6° turn of the car's center line. The inner wheel turns about 27° and the outer wheel `OUTER_WHEEL_MAX_DEG` = 42° (`REVERSE_ACKERMANN = true`: the outer wheel's angle is scaled up by 42/35. Set it to `false` for normal Ackermann, where the inner wheel turns 35° and the outer about 27°).

Then check on the bench:

1. **Direction.** Push the steering stick a little to the left. Both wheels should turn left. If a wheel turns right, flip its sign in `STEER_DIR`.
2. **Scale.** Command a turn and measure the wheel angle. Then set `STEER_US_PER_DEG[i] = old × asked / measured`. The value starts low on purpose (8 µs/°), so until it is calibrated the wheels turn *less* than asked, not more.
3. **Straight.** Open ⚙ Settings → Steering trim and nudge each wheel until it points straight. The trim is saved on the Teensy, like the gimbal zeros. You can also use `z 3 <deg>` / `z 4 <deg>` in the Serial Monitor. The trim can go up to ±60°. If a wheel needs a big trim, move it into `STEER_CENTER_US` (new center = old center + trim × `STEER_US_PER_DEG`), change `STEER_EEPROM_MAGIC` so the saved trims reset to 0, and reflash.

The servo pulse is always held inside 1000–2000 µs.

## 2. Pi setup

```bash
# copy the folder (from the repo root on the laptop)
scp -r pi_bridge/rc_server.py pi_bridge/rc_server.service pi_bridge/thrust_curve.csv pi_bridge/rc_web pi@<pi>:/home/pi/pi_bridge/

# on the Pi: try it once
python3 /home/pi/pi_bridge/rc_server.py
#   -> rc_server: http://<pi address>:8080  access code 123456

# start on boot
sudo cp /home/pi/pi_bridge/rc_server.service /etc/systemd/system/
sudo systemctl enable --now rc_server
journalctl -u rc_server -f        # shows the access code and every STOP reason
```

`pi_bridge.service` must also be running. Find the Pi's address with
`hostname -I`.

### rc_config.json

```json
{
  "http_port": 8080,
  "bridge_port": 8765,
  "access_code": "123456",
  "drive_pose_rear_us": 1047.486,
  "drive_pose_front_us": 2427.374,
  "forward_motor": "rear",
  "max_throttle_pct": 40.0,
  "idle_pct": 10.0,
  "phone_timeout_s": 0.4,
  "gimbal_adjust_max_deg": 30.0,
  "speed_max_mps": 1.0,
  "thrust_curve": "thrust_curve.csv",
  "speed_kff_n": 0.75,
  "speed_kp_n": 6.5,
  "speed_ki_n": 0.75,
  "speed_kd_n": 1.5,
  "brake_kp_n": 7.5,
  "brake_min_n": 1.0,
  "brake_predict_s": 0.4,
  "brake_max_s": 3.0,
  "stop_speed_mps": 0.08
}
```

Keys missing from your file use these defaults, so an older `rc_config.json` keeps working.

- `drive_pose_*_us` are the gimbal poses from `vertigo/drive_poses.json`. If you save new poses in the floor drive panel, copy the numbers here. The phone can also change them (see "Gimbal angles" below).
- `gimbal_adjust_max_deg` is how far the phone may tilt each gimbal away from its saved drive pose.
- `forward_motor` is the prop that pushes the car forward. You can also flip it on the phone (Settings → Swap forward and back).
- `max_throttle_pct` is a hard cap. The phone's "Max throttle" and "Idle" sliders cannot go above it, and both show the thrust it gives. 40 % ≈ 14.5 N per prop.
- `idle_pct` is where the phone's "Idle" slider starts the first time. After that, the phone remembers its own value.
- `thrust_curve` is the bench curve (throttle % → N of one prop) the Pi uses to turn thrust into throttle. See "Thrust curve" below. `max_throttle_pct` must be inside it.
- `speed_*`, `brake_*`, `stop_speed_mps`: speed mode tuning (see below). The gains are in newtons. An older file's `speed_*_pct` / `brake_*_pct` keys are ignored.
- Restart after editing: `sudo systemctl restart rc_server`.

## 3. Driving

1. Connect the phone to the same Wi-Fi as the Pi and open `http://<pi address>:8080`. Enter the access code once; the phone remembers it.
2. Check that the top-right dots for Pi, Bridge and Teensy are all green.
3. **Hold to ARM** for 0.7 s. The gimbals move to the drive poses, the ESCs arm, and then the throttle stays locked at 0 for 3 s. After that, **both props spin up to the Idle throttle** and keep spinning until STOP.
4. Left stick: drag up for forward, down for back. It snaps back to idle when you let go. The throttle is measured from where your finger lands, so touching the stick never jumps it.
5. Right stick: drag left or right. It stays where you leave it. Double-tap it, or press **Straight**, to center it.
6. **STOP** disarms right away. To drive again you need a new ARM.

### Idle: both props always on

While armed, both props spin at the **Idle** throttle. They face opposite ways, so their pushes
roughly cancel. To drive, the stick spins one prop faster than idle while the other stays at idle:

| Stick | Forward prop | Back prop |
| --- | --- | --- |
| Let go | Idle | Idle |
| Full forward | Max throttle | Idle |
| Full back | Idle | Max throttle |

The props never stop and restart while you drive, so the ESCs don't stutter
at low throttle. Notes:

- **Where the car starts rolling.** With one prop alone, the car started rolling at about 9%. With both props at Idle, the pushing prop has to go a few % above Idle before the car rolls (about 13–14% at Idle 10%, going by the ESC bench curve). Stick movement below that does nothing, so expect a small dead zone at the start of the stick.
- Floor friction also soaks up small differences between the two props, so the car should not creep at Idle unless one prop out-pushes the other by more than a single prop pushes at 9%.
- **Max throttle must be above Idle.** The stick moves the pushing prop between them; if Max is at or below Idle, the stick does nothing (the phone warns you).
- If the car creeps with the stick centered, the two props don't push equally at the same throttle. Use Speed mode, or lower Idle.
- Idle 0 gives the old behavior: one prop at a time, both off when you let go.

### Speed mode and Thrust mode

Pick the mode in the middle column while disarmed.

- **Speed:** the throttle stick asks for a speed, up to the "Max speed" slider. The Pi sets how far above idle each prop goes to reach it. **Letting go brakes** until the car has stopped, then both props go back to idle. "Max thrust" still caps how hard either prop can push.
- **Thrust:** the stick sets the thrust directly. Letting go puts both props back at idle and the car coasts.

How speed mode splits the work between the props (driving forward; backward is the mirror image):

| | Rear prop (pushes forward) | Front prop (pushes back) |
| --- | --- | --- |
| Driving | **P**: `kff`×target + `kp`×(target − speed) + I | **D**: `kd`×acceleration while speeding up; also takes over P if the car is too fast |
| Braking | **D**: `kd`×deceleration, so the car doesn't roll back | **P**: `brake_kp`×speed (at least `brake_min`) |

Each term is newtons on top of the idle thrust; the thrust curve turns each
prop's total into its throttle %. Thrust mode works the same way: half stick
is half way from the idle thrust to the Max-throttle thrust.

The D prop only ever pushes against the change (it never pulls). Braking
ends when the speed *predicted* `brake_predict_s` ahead (speed + acceleration
× 0.4 s) reaches `stop_speed_mps`, because the props keep pushing for about
0.5 s after a throttle change.

The speed comes from the Teensy's IMU (there are no wheel encoders). The
Teensy integrates the car's forward acceleration with gravity removed, and
resets the speed to 0 whenever the car is clearly standing still (no turning,
a steady 1 g) with the props either at 0 or **idling**: both props asked for
the same throttle, at most 15 %, unchanged for 1 s. Idling props shake the
IMU, so then the Teensy checks stillness on a copy of the IMU readings with the
vibration filtered out. So after you let go and the car has stopped, the
estimate re-zeroes about 1.3 s later (up to 2 s if it had drifted past
0.3 m/s). In between it is good over a few seconds but slowly drifts, and the
braking is built to cope with that:

- Braking only runs once per release. When the estimate reaches `stop_speed_mps`, or after `brake_max_s` (3 s), both props go back to idle and stay there until you push the stick again. A drifting estimate never makes the car creep.
- If the car pushes one way while the IMU says it is speeding up the other way, the Pi stops and says "speed reads backwards". Flip **Settings → Flip speed sensor direction** and try again.
- If the speed reports stop, speed mode stops the car ("speed estimate lost").

**First test:** while disarmed, roll the car forward by hand and check that
the Speed readout goes positive. If it goes negative, flip the speed sensor
direction. Then try Speed mode on the floor at a low Max speed.

**Tuning** (in `rc_config.json`, then restart rc_server). The defaults come
from the 2026-12-13 drive logs: the car reacts about 0.5 s after a throttle
change, 1 N of net thrust gives about 0.16 m/s², and holding 0.3–0.6 m/s takes
only about 0.5 N. That is why `speed_kff_n` is small; the old feedforward
kept pushing through the delay and overshot by about 100%.

- The car reaches its target speed slowly: raise `speed_kp_n`, or lower `speed_kd_n`.
- It overshoots or surges: raise `speed_kd_n`, or lower `speed_kp_n`.
- It settles a little below or above the target: raise or lower `speed_ki_n`.
- It stops too gently: raise `brake_kp_n`. It rolls backwards after stopping: raise `brake_predict_s` or `speed_kd_n`. It stops short and coasts: lower `brake_predict_s`.

### Thrust curve

`thrust_curve.csv` is the static thrust of one motor at each throttle %,
from the thrust stand. To make it from a new bench ramp (Time, PWM, Current,
Voltage, Thrust kgf columns), on the laptop:

```bash
python pi_bridge/make_thrust_curve.py pi_bridge/thrust_data/<ramp>.csv
```

It removes the load cell's zero offset, takes the settled thrust at each step
of the ramp up (thrust lags the PWM by ~0.3–0.5 s, so the moving samples read
low), and fits a smooth curve through them. Copy the new `thrust_curve.csv`
to the Pi and restart rc_server. The current one is from
`thrust_data/motor_bundle1_raw.csv` (2026-12-13): the motor starts at 7.7 %
(0.9 N); 10 % = 1.7 N, 21 % = 5.9 N, 33 % = 10.6 N, 40 % = 14.5 N.
Keep Idle at 10 % or more: at 8 % the motor is right where it starts spinning.

**Drive logs.** Every drive is recorded on the Pi, from ARM until 2 s after
STOP, at 20 Hz: `/home/pi/pi_bridge/drive_logs/drive_<date>_<time>_<mode>.csv`.
The first line is `# config: {...}` with the gains used; then one row per tick
with the stick (`thr`), target speed (`vdes`), speed estimate (`speed`,
`accel`, and `accel_f` smoothed for the D term), net controller output
(`net_n` = forward prop minus back prop, N above idle, and `i_term`), each
prop's thrust (`rear_n`, `front_n`) and throttle (`rear_cmd`, `front_cmd`),
`braking`, what each ESC was sent and reports, gimbals, IMU, and the STOP
reason. The phone's Robot messages list shows each file name when it is saved.
The Pi keeps the newest 100. Copy them to the laptop with
`scp "pi@<pi>:pi_bridge/drive_logs/*.csv" .`

### Gimbal angles

Settings → Gimbal angles tilts each prop away from its saved drive pose, 1° or
5° per tap, up to `gimbal_adjust_max_deg` (30°) and never past the servo's
500–2500 µs range.

- It works armed or disarmed, and the gimbal moves as soon as you tap. Before
  the first ARM the gimbals hold still; the first tap moves both to the drive
  pose plus your adjustment. The props stay off unless you are armed.
- The degrees match the "Gimbals" readout on the main screen.
- **Save as drive pose** writes the new pulses into `rc_config.json` on the
  Pi, so every ARM after that uses them. **Back to saved pose** undoes the
  adjustments.
- Unsaved adjustments survive the phone reconnecting, but are lost when
  rc_server restarts.

### Automatic stops

The props stop, and you need a new ARM, if any of these happen:

- The phone stops sending for 0.4 s (page closed, app switched, screen locked, or Wi-Fi dropped).
- Teensy telemetry stops for 0.5 s.
- The Teensy disarms itself.
- The gimbals don't reach the drive poses within 4 s.
- The robot link closes.
- Speed mode only: the speed estimate stops, goes out of range, or reads backwards.

The red "Stopped: …" line on the phone says which one it was. The bridge
and the Teensy's 0.5 s watchdog still back all of this up.

### Olin Wi-Fi

If the page doesn't load even though the phone and the Pi are on the same
network, the network is probably blocking devices from talking to each other.
Try a phone hotspot instead: put the Pi on the hotspot and open the page on
that same phone.

## Trying it without the robot

```bash
python pi_bridge/rc_fake_bridge.py     # pretend Teensy on 127.0.0.1:8765
python pi_bridge/rc_server.py          # prints the access code
# open http://127.0.0.1:8080
```

Tests: `python -m pytest vertigo/tests/test_rc_server.py`.
