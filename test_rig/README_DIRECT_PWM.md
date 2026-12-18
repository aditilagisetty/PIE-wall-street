# Two direct gimbal servos

This build of `test_rig.ino` drives the two goBILDA position servos directly:

| Device | Teensy 4.0 pin |
| --- | ---: |
| Rear gimbal servo signal | 1 |
| Front gimbal servo signal | 0 |
| Rear ESC signal | 12 |
| Front ESC signal | 11 |
| Left front steering servo signal | 4 |
| Right front steering servo signal | 5 |
| ICM45686 SDA1 / SCL1 | 17 / 16 |
| Pi UART RX2 / TX2 | 7 / 8 |

The PCA9685 is not used. Supply servo power separately and connect its ground
to Teensy ground. The servo signal is 500–2500 µs for the regular goBILDA
2000 Series 300° position servo. The inner-axis outputs in the upstream sketch
have no physical outputs in this build. The two steering servos (Vigor and
Futaba S3103) take 1000–2000 µs; the firmware computes a separate (reverse Ackermann)
angle for each front wheel. Set `WHEELBASE_MM`, `TRACK_MM`, `STEER_DIR` and
`STEER_US_PER_DEG` in `test_rig.ino` before driving (see `pi_bridge/RC_CONTROLLER.md`).

ESC pins 12 and 11 produce no PWM at startup or while disarmed. The `a` command
starts 50 Hz PWM at the 1000 µs minimum. `x`, a connection timeout, or a lost
command stream stops PWM and returns the pins to inputs. The command range is
1000–2000 µs. Motor RPM, thrust, and current in `rig_control.py` are estimates,
not live measurements.

The `v` command enters servo-only mode for the current boot. It disarms the ESCs,
rejects `a` and rejects nonzero throttle in `s` commands until the Teensy is
rebooted. Servo commands may be up to ±270° relative to their saved software
zeros, but a command is rejected if its resulting pulse would leave the
500–2500 µs range. This permits a 180° move after capturing an up-facing zero
near one end of the servo's physical travel. The `Z` command captures the two
current commanded gimbal poses as EEPROM zeros without a pulse jump; it does
not measure a hand-moved unpowered shaft position.

For control through the Pi Zero's UART bridge over SSH, run `wallstreet`.
It starts a localhost tunnel and connects the dashboard automatically.
For direct laptop USB control, run `wallstreet-usb` instead; it automatically
connects when it sees the Teensy. Use one connection at a time.
The GUI's **Save current servo positions as zero** button stores both servo
offsets in Teensy EEPROM without changing the commanded positions. The
**Save IMU zero here** button samples for one stationary second and saves the
pitch/roll reference. Yaw is gyro-relative and restarts at zero after reboot.
The ICM45686 also sends X/Y/Z acceleration in g at 20 Hz to the dashboard
and CSV recordings. These values include gravity; at rest, their magnitude is
approximately 1 g. The saved IMU orientation zero does not alter raw acceleration.
Pitch uses a full-range quaternion `atan2` calculation and unwraps across
180° so it continues increasing past vertical instead of folding at 90°.
To rebuild or reflash the connected Teensy, run `./flash_teensy.sh build` or
`./flash_teensy.sh upload` from this folder. The build script uses PlatformIO
and the official TDK ICM45686 Arduino library.

On Linux, uploading requires access to the Teensy HalfKay bootloader. The
included `70-wallstreet-teensy.rules` grants that access to the local
`plugdev` group after it is installed into `/etc/udev/rules.d/` and udev rules
are reloaded.
