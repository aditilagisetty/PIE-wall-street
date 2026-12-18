# Wall Street / VertiGo

The existing `test_rig/` firmware and `pi_bridge/` connect the Teensy 4.0,
two direct gimbal servos and the Raspberry Pi. The laptop simulation, servo
playback, live IMU controller and manual thrust check are documented in
[vertigo/README.md](vertigo/README.md).

Quick start from this repository:

```bash
python3 -m venv .venv
.venv/bin/python -m pip install -r requirements-vertigo.txt
.venv/bin/python -m vertigo dashboard
```

The dashboard starts with ESCs disarmed. Powered modes require explicit arming.

To drive the car from a phone (RC-style sticks, front-wheel steering), see
[pi_bridge/RC_CONTROLLER.md](pi_bridge/RC_CONTROLLER.md).
