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
scp -r pi_bridge/rc_server.py pi_bridge/rc_server.service pi_bridge/rc_web pi@<pi>:/home/pi/pi_bridge/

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
  "phone_timeout_s": 0.4,
  "speed_max_mps": 1.0,
  "speed_kff_pct": 15.0,
  "speed_kp_pct": 25.0,
  "speed_ki_pct": 10.0,
  "brake_kp_pct": 40.0,
  "brake_min_pct": 8.0,
  "brake_max_s": 3.0,
  "stop_speed_mps": 0.08
}
```

Keys missing from your file use these defaults, so an older `rc_config.json` keeps working.

- `drive_pose_*_us` are the gimbal poses from `vertigo/drive_poses.json`. If you save new poses in the floor drive panel, copy the numbers here.
- `forward_motor` is the prop that pushes the car forward. You can also flip it on the phone (Settings → Swap forward and back).
- `max_throttle_pct` is a hard cap. The phone's "Max throttle" slider cannot go above it. The bench curve says 60% ≈ 25 N.
- `speed_*`, `brake_*`, `stop_speed_mps`: speed mode tuning (see below).
- Restart after editing: `sudo systemctl restart rc_server`.

## 3. Driving

1. Connect the phone to the same Wi-Fi as the Pi and open `http://<pi address>:8080`. Enter the access code once; the phone remembers it.
2. Check that the top-right dots for Pi, Bridge and Teensy are all green.
3. **Hold to ARM** for 0.7 s. The gimbals move to the drive poses, the ESCs arm, and then the throttle stays locked at 0 for 3 s.
4. Left stick: drag up for forward, down for back. It snaps to 0 when you let go. The throttle is measured from where your finger lands, so touching the stick never jumps it.
5. Right stick: drag left or right. It stays where you leave it. Double-tap it, or press **Straight**, to center it.
6. **STOP** disarms right away. To drive again you need a new ARM.

### Speed mode (default) and Thrust mode

Pick the mode in the middle column while disarmed.

- **Speed:** the throttle stick asks for a speed, up to the "Max speed" slider. The Pi sets the thrust to reach it. **Letting go brakes:** the other prop pushes against the motion until the car has stopped, then both props cut. "Max thrust" still caps how hard either prop can push.
- **Thrust:** the stick sets the thrust directly, as before. Letting go cuts the props and the car coasts.

The speed comes from the Teensy's IMU (there are no wheel encoders). The
Teensy integrates the car's forward acceleration with gravity removed, and
resets the speed to 0 whenever the car is clearly standing still. So the
estimate is good over a few seconds but slowly drifts, and the braking is
built to cope with that:

- Braking only runs once per release. When the estimate reaches `stop_speed_mps`, or after `brake_max_s` (3 s), the props cut and stay off until you push the stick again. A drifting estimate never makes the car creep.
- If the car pushes one way while the IMU says it is speeding up the other way, the Pi stops and says "speed reads backwards". Flip **Settings → Flip speed sensor direction** and try again.
- If the speed reports stop, speed mode stops the car ("speed estimate lost").

**First test:** while disarmed, roll the car forward by hand and check that
the Speed readout goes positive. If it goes negative, flip the speed sensor
direction. Then try Speed mode on the floor at a low Max speed.

**Tuning** (in `rc_config.json`, then restart rc_server):

- The car reaches its target speed slowly: raise `speed_kff_pct` (the thrust that holds a given speed) or `speed_kp_pct`.
- It overshoots or surges: lower `speed_kp_pct` or `speed_ki_pct`.
- It stops too gently: raise `brake_kp_pct` and `brake_min_pct`. It stops short of zero or rolls backwards: lower them.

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
