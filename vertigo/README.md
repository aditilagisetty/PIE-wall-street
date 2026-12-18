# VertiGo local simulation, live control, and servo playback

## Simple IMU wall-tracking dashboard

Run `.venv/bin/python -m vertigo dashboard`. This opens one small panel with
two servo PWM sliders, two persistent **Save zero** buttons, a **Zero IMU**
button, live IMU pitch,
**Flip-up**, **Both toward wall**, **Arm motors**, two manual thrust sliders,
and **STOP**.
Use **Connect**, point each motor physically up with the chassis flat using
its PWM slider, and save each zero. The two pulse widths persist in
`wall_servo_zeros.json` and load automatically next time. PWM is fixed at
50 Hz; the slider value is **pulse width in microseconds**, not frequency.
With the chassis at the position you want to call 0°, click **Zero IMU** while
tracking is stopped and the ESCs are disarmed. The raw pitch offset persists
in `wall_imu_zero.json`; the panel and Pi use `saved offset - raw pitch` in
both tracking modes. With no saved offset, raw pitch is used directly.
Angles from −10° to 0° hold the 0° servo targets, and 90° to 100° hold the
90° targets. Angles below −10° or above 100° stop tracking.
The rear PWM slider is limited to at most 5° clockwise from its saved
up-facing zero; counterclockwise travel remains available within the pulse
range. This limit uses the saved rear pulse-to-angle calibration.
The two thrust sliders command the rear ESC on Teensy pin 12 and front ESC
on pin 11. The rear and front servos use Teensy pins 1 and 0 respectively.

**Flip-up** and **Both toward wall** start the two tracking modes directly,
using the saved zero and pulse mappings on the Pi. The dashboard saves servo
marks and the IMU zero in `~/.config/vertigo/`, so switching repository
branches does not hide the calibration. The Pi uses
each fresh Teensy raw IMU pitch sample and sends servo commands over its local
UART at the existing 20 Hz telemetry rate. The rear follows its wall-thrust
rule in both modes. **Both toward wall** restores the original behavior;
**Flip-up** uses the front transition. Press **STOP** before switching modes.
Every wall-tracking command also requests steering angle 0° so both front
wheel servos return to their saved straight-ahead trims on Teensy pins 4 and 5.
The separate phone RC controller can still command steering when wall tracking
is not active. The steering servos move toward straight at the firmware's
configured speed, so check their alignment before a powered flip-up.
The front servo needs only its saved up-facing and down-facing pulse widths.
Their midpoint is the 90° pose with the chassis flat. **Both
toward wall** applies `90° - chassis_angle` from the up mark throughout,
so chassis pitch plus the front motor's chassis-relative angle stays fixed.
**Flip-up** starts at the down-facing mark at chassis 0°, moves to the
wall-facing target by chassis 30°, then keeps that world-facing angle for
the remainder. The target is continuous at 30°. **P flip-up** uses the same
down-facing start but reaches the wall-facing target at chassis 45°; the
regular **Flip-up** button remains at 30°. Tracking alone
leaves the ESCs disarmed. **Arm motors** explicitly
arms both ESCs with a three-second minimum-pulse hold, after which the two
manual thrust sliders become active. **STOP** disarms both ESCs. Servo
positions and thrust values are commands/bench estimates, not measured
feedback. If the laptop heartbeat or IMU stream stops, the Pi sends STOP;
the Teensy also has a 0.5-second command watchdog. This panel does not run
the mathematical chassis controller.

**Wall backout** is a separate servo-tracking mode. The front gimbal holds its
wall-facing pose + 70° counter-clockwise at every chassis angle, so the prop
keeps one world direction (about straight up) while the chassis comes down. The rear starts at
its saved up mark + 180° (about 1951 µs with the current marks) at chassis 90°
and moves linearly to 2400 µs at chassis 0° (on the ground).
Motors remain disarmed until the operator explicitly clicks **Arm motors**;
after the three-second minimum-pulse hold, the two manual thrust sliders are
available. P flip-up remains disabled in this mode. The arm confirmation
warns when the rear is at its PWM limit. These degree offsets use the
firmware's nominal 0.150° per microsecond; verify physical clearance before
moving the servos.
**Soft fall (reverse flip)** is the flip-up in reverse, started early and with
lower thrust so the robot comes off the wall gently. It runs on the Teensy, on
every IMU sample (400 Hz), after the usual arm confirmation and three-second
hold. The Pi turns the dashboard's start into one `f` line with the gimbal
paths worked out from the saved marks, then only answers each telemetry line
with an `h` heartbeat; without it the Teensy stops after 0.5 s. While it runs the
Teensy also sends `F` lines (angle, switch and cut flags, scheduled thrust,
gimbal targets). The rules must match `softfall_pct` in
`pi_bridge/wall_tracker.py`, which the tests use as the reference, so update the
firmware's `softFallStep` with it. On the wall the front is at
wall-facing + 72° CCW and ramps to 8 N over 3 s, then the rear (wall-facing + 180°, pulling away)
ramps to 6 N over 2 s, holds it 0.5 s, then turns off; 0.8 s into the rear's ramp the front ramps to 20 N over
0.5 s. As soon as the chassis tips below 80° after
the rear starts, the rear is cut for good so it stops pushing the robot outward. Separately, the first IMU sample with the chassis below
80° holds the rear servo where it is (its motor is off) and the front goes to
wall-facing + 85° CCW (about straight up) and follows the angle from there on every IMU sample. The front starts this even earlier
if, once the rear is pulling, the chassis falls faster than 8°/s for 0.02 s. From then on the front skips the gimbal smoothing and the rear
cut skips the throttle smoothing. At or below 10° the Teensy stops both motors and ends the run; STOP/Esc ends it earlier. **Soft fall dry
run (no thrust)** does the same with the ESCs disarmed and all thrusts at 0. Logs
go to `vertigo/logs/softfall_*.csv`.

The two manual thrust sliders use the settled fit in
`pi_bridge/thrust_curve.csv`, built from the new bench CSV (also stored as
`pi_bridge/thrust_data/motor_bundle1_raw.csv`). They show estimated thrust
and the corresponding ESC pulse width. The fit ends at 21.612 N / 1520 µs;
the dashboard does not extrapolate past it. PWM frequency remains 50 Hz;
the adjustable value is pulse width in microseconds. The single-motor fit is
used for both sliders until separate motor measurements are available.

**P flip-up keeps its previous ESC pulse commands.** Its base and extra boxes
are labeled as previous-curve N equivalents; the December 1 curve still
selects the pulse at each angle. The default front command starts at the
previous 17 N setting (about 1467 µs) and the rear stays at the previous
5 N setting (about 1207 µs). The new settled curve estimates about 18.1 N
front and 5.54 N rear at those same pulses. The dashboard displays these
new estimates. The simulation and automatic controller elsewhere retain
their 14.715 N per-motor limit.

The flashed Teensy firmware permits 200°/s commanded gimbal motion with
shorter smoothing. Actual loaded motion may be slower.

The older simulation and playback interface remains available with
`.venv/bin/python -m vertigo full-dashboard`.

## Front-pivot test panel

For the rear-axle inertia experiment, launch the small panel instead of the
full dashboard:

```bash
cd ~/Documents/wall_street_outer_axis_only
.venv/bin/python -m vertigo front-pivot
```

It has front motor-facing angle and front thrust sliders plus live IMU pitch
and pitch-rate readouts. The front angle is chassis-relative and uses the saved
servo mapping; **270° motor-facing gives +90° thrust relative to the chassis**.
Connect while disarmed, position the front servo, then click **Arm front motor**.
The slider stays disabled through a three-second minimum-pulse hold. **Stop**
disarms. Each stop saves raw IMU and command telemetry to
`experiments/front_pivot_*.csv`, numeric estimates to a matching
`*_analysis.csv`, and four plots to `*_plots.png`. The plots show estimated
front thrust and gyro-derived angular acceleration over time, thrust versus
angular acceleration, and modeled rear-pivot net torque versus angular
acceleration. The plotted acceleration uses a 0.3-second local fit to the
gyro rate. Net torque includes front thrust and gravity; it omits pivot
friction. The torque-versus-acceleration slope can suggest an **apparent**
rear-pivot inertia only if the axle is fixed, the robot rotates, and the test
covers multiple thrust levels. Do not treat it as a measured inertia without
checking thrust calibration and pivot friction.

The current Teensy firmware arms both ESC channels together. This panel always
sends the rear channel its 1000 µs minimum, but for a true front-prop-only test
disconnect rear motor power before arming. Neither servo position nor thrust
has physical feedback in this setup.

## Live IMU controller and manual motor check

Launch the laptop application:

```bash
cd ~/Documents/wall_street_outer_axis_only
.venv/bin/python -m vertigo full-dashboard
```

**Live controller:** Select **Live controller**, then **Connect robot**. Set and
verify the IMU reference with the robot at a known physical angle. Enter the
start angle, target angle and settling time, and click **Simulate** to preview
the independent analytical trajectory. Physically support the chassis at the
requested starting angle. Click **Run LIVE controller**. The servos move to a
feasible starting pose while the ESCs are disarmed. The final confirmation
arms the ESCs, holds minimum pulse for three seconds, then starts the laptop
SLSQP loop from fresh IMU samples. The
dashboard defaults to 10 Hz control for the first hardware runs while Teensy
IMU telemetry remains at 20 Hz; choose 5, 10 or 20 Hz before simulating.
The measured angle is plotted against the simulation; live servo and thrust
commands are plotted below it. **Stop** disarms the ESCs. Each control cycle is
saved to `live_control.csv` in the experiment folder.

**Manual thrust:** Stop the controller, select **Manual thrust**, then
**Connect robot**. Set both thrust sliders to zero and click **Start manual
thrust**. After the final confirmation, the rear and front sliders command
independent thrust targets in newtons through the shared ESC bench curve.
**Stop** disarms both ESCs. The displayed thrust is a bench estimate; there is
no thrust sensor. The servo pulse sliders cannot move the gimbals while the
ESCs are armed.

For both powered modes, use a restrained rig, propeller guards, operator
separation and an independent power cutoff. The Teensy disarms after 0.5 s
without commands. The flashed Teensy telemetry sends pitch and a gyro-derived
fused pitch rate. The controller falls back to a filtered difference of
consecutive pitch samples only with older firmware. The predicted wall
and floor reactions are model estimates, not contact measurements. A live
powered controller attempt completed and transmitted nonzero ESC commands,
but the props did not spin; ESC signal acceptance and motor response remain
unverified. The Pi does not currently
have SciPy, so SLSQP runs on the laptop through the existing SSH bridge. A
missed cycle, stale IMU, invalid angle or failed optimizer aborts and disarms;
there is no automatic restart.

This package runs the supplied two-contact analytical model on the laptop. It
precomputes SLSQP controller commands, displays the simulated robot and a
stationary chassis-relative servo reference, and can send stored servo
commands through the existing SSH → Pi UART bridge → Teensy path. The new
powered modes run a live controller or independent manual thrust checks only
after explicit operator authorization.
Motor thrust in the viewer is simulated. Servo-only hardware playback sends
`s rear front 0 0`; it never sends `a` or positive throttle. Keep motor power independently
disconnected for initial servo tests. The existing Teensy also accepts commands
over USB, so do not run the older rig dashboard at the same time.

## Install and launch

From the `wall_street_outer_axis_only` worktree on the laptop:

```bash
cd /home/prem/Documents/wall_street_outer_axis_only
python3 -m venv .venv
.venv/bin/python -m pip install -r requirements-vertigo.txt
.venv/bin/python -m vertigo full-dashboard
```

On Debian/Ubuntu, install `python3-tk` with the system package manager if Tk
is missing. The current laptop already has Tk, NumPy, SciPy, Matplotlib and
pyserial. The GUI starts without a robot connected.

### Simple dashboard: what to click

1. Enter **Start angle**, **Target angle**, and **Settling time**. Click
   **Simulate**. The two pictures play the stored simulation at 1×: the
   moving contact-model robot and a stationary chassis view of the gimbals.
2. For physical servo testing, disconnect brushless motor power, support the
   robot, then click **Connect robot**. Drag each 500–2500 µs slider while
   watching the motor. The sliders show commanded pulses, not measured angles.
3. Point both motor faces upward and click **Save both up-facing zeros**.
   For each servo, move the slider until the face points down and click
   **Mark face down**. The checked up-to-down paths are enough for playback
   commands inside them. **Set low** and **Set high** are optional if you
   want to verify and allow more travel. These marks are saved automatically in
   `vertigo/servo_pulses.json`; the Teensy stores the up-facing zeros in EEPROM.
   An endpoint can be the up-facing zero; you do not need to drive to the
   servo's electrical limit. If the trajectory needs more travel than the
   marked path, the dashboard shows its exact required pulse range before
   letting you approve it.
4. Click **Run servos + simulation**. The servos move to the trajectory's
   first pose, then a single confirmation starts 1× synchronized playback.
   **Stop** halts playback and requests the saved up-facing safe pose.

### Real IMU readout

After **Connect robot**, the simple dashboard shows the Teensy's live ICM45686
pitch, roll and acceleration at the existing approximately 20 Hz telemetry
rate. To display a real chassis angle, physically place the supported chassis
at a known inclination, enter that angle in **Known chassis angle now**, and
click **Set IMU reference**. A horizontal pose can be entered as `0`; a known
40° pose can be entered as `40`. The laptop saves this software reference in
`vertigo/imu_reference.json`; it does not alter the Teensy's IMU EEPROM zero.
Move the chassis nose upward slightly to check that the displayed chassis
angle increases. If it decreases, select `-1` pitch sign and set the reference
again.

When a simulation is loaded, its moving chassis view overlays the IMU angle as
a red dashed line. The overlay uses the same two-contact geometry and is only
an orientation comparison; it cannot measure wheel translation or contact.
The IMU readout does not alter servo playback commands. The dashboard records
every received IMU sample, including raw pitch/roll/yaw, raw acceleration,
software-referenced chassis angle, estimated pitch-difference rate, Teensy
timestamp and laptop monotonic timestamp, to `imu_telemetry.csv` in the
experiment folder when stopped. The displayed rate is an estimate from
successive pitch samples; the current firmware does not transmit raw gyro
rate.

### Thrust playback and live angle comparison

The dashboard now also plots the live IMU chassis angle against the stored
simulation angle on the same monotonic playback clock, displays `real − sim`
angle error, and writes these synchronized values into `imu_telemetry.csv`.

The supplied `vertigo/esc_bench_shared.csv` is the earlier bench table:
`esc` is the ESC pulse width in microseconds, `thr` is thrust in kgf, and `I`
is current in amps. As requested, this table is used for **both** motors.
Each motor's requested thrust is separately interpolated to an ESC pulse;
commands never exceed the simulated 14.715 N per-motor hard limit or the
measured curve. The live thrust number is a **bench estimate from Teensy
throttle telemetry**, not a force sensor measurement. The default 40°→45°
simulation requests about 1318–1330 µs rear and 1341–1395 µs front.

`Hardware mode` starts at **Servo only**. To prepare a powered run, close any
old dashboard, reboot the Teensy to clear its persistent servo-only lock,
then choose **Powered (restrained)** before **Connect robot**. Set the known
angle IMU reference, run a simulation, and inspect its ESC pulse preview and
predicted contact-force minima. **Run servos + simulation** first positions
the gimbals with both ESCs disarmed. After the explicit final confirmation,
the Teensy arms at minimum ESC pulse and the laptop sends the stored servo and
thrust commands at their original 20 Hz timestamps. The real angle and
simulation angle are compared live. **Stop** sends `x` to disarm; the Teensy
also disarms if no command arrives for 0.5 s. The powered runner aborts on a
stale/invalid IMU, a lost ESC arm, a missed command deadline, a chassis angle
outside the modeled contact range, or an angle error over 15°.

The physical run is open-loop playback of the precomputed controller output.
The simulation begins at feasible nonzero thrust, while hardware motors begin
from zero and the firmware ramps them, so the early responses are not expected
to match. The default simulation predicts wall/floor reactions as low as
approximately 4.42/4.44 N, below its requested 5 N margins; the dashboard
shows those values before the final powered confirmation. These forces are
model predictions, not contact measurements. A powered experiment requires
a restrained rig, propeller guards, operator separation and an independent
power cutoff. The live powered attempt described above did not move the robot.

The two calibration positions are needed because the dashboard cannot measure
the servo shaft angle. It calculates physical degrees per pulse from your
up-facing and down-facing visual marks. The older code supported both 300°
and 5-turn servos, so no servo model is assumed here. The ESC command fields
remain zero throughout this workflow. The simulation's chassis motion and
thrust are predictions; the physical chassis stays stationary.

The detailed multi-tab interface remains available with
`.venv/bin/python -m vertigo advanced-dashboard`.

Command-line simulation and replay:

```bash
.venv/bin/python -m vertigo simulate --start 40 --target 45 --settling 1.0 --duration 5
.venv/bin/python -m vertigo replay experiments/experiment_YYYY_MM_DD_HH_MM_SS
.venv/bin/python -m vertigo dry-run experiments/experiment_YYYY_MM_DD_HH_MM_SS --calibration vertigo/calibration.json
.venv/bin/python -m pytest -q vertigo/tests
```

`dry-run` reads a saved trajectory and calibration file, validates servo bounds
and speed, and sends **no hardware commands**. In the advanced dashboard, **Run
simulation** stores the trajectory and plots automatically. Use **Cancel** to
keep a partial trajectory with a clear status. **Load / replay** opens a saved
experiment without rerunning SLSQP. Timeline dragging and the timestamp box
also use stored data only. The `replay` simulation mode applies a saved command
trajectory to the realistic simulated plant without rerunning the optimizer.

## Shared model and interpretation

`Config` is the single source for physical parameters and simulation settings.
The optimizer's state is exactly `[theta, omega]`. Commanded and simulated
actual actuators are separate arrays. Actual thrust uses `theta + physical
servo angle - pi`; the motor facing arrow points in the opposite direction.
Both reaction forces are **model predictions**. Wheel positions are a
contact-assumed reconstruction, not measured physical translation.

The default settling target is now **1.0 s** after comparing 0.5, 1.0, 1.5
and 2.0 s, and remains editable. With the illustrative 0.10 s motor rise/fall
constants, 40°→45° at 1.0 s settles in about 0.965 s. The predicted forces
still drop below the requested 5 N margins (about 4.42 N each). The viewer and
summary report these violations. The motor time constants are assumptions,
and the current model should not be used to justify powered tests.

## Advanced hardware calibration and playback

The Pi SSH alias must be `wall_street_pi5`. Its bridge service must be
running on the Pi. The new dashboard connects to that existing service through
an SSH tunnel; it does not replace the Pi bridge. **Flash the updated
`test_rig.ino` before connecting**: the app requires confirmation of the new
`v` servo-only ESC lock and ±270° relative servo command support. Flashing
reboots the Teensy and its existing firmware immediately commands the saved
servo-zero pose, so support the robot and disconnect brushless motor power
first. With the Teensy USB connected to the laptop, run
`./test_rig/flash_teensy.sh upload` from the repository root.

Both servos require independent physical calibration before playback:

1. With **brushless motor power disconnected**, servo power available, the
   chassis horizontal and the robot supported, choose **Connect Robot** then
   **Enter zeroing mode**. Jog the rear and front servos in small steps until
   both motor-facing directions point upward. Jog steps are firmware command
   degrees, not measured physical degrees. The app checks every requested
   pulse against the Teensy's 500–2500 µs range; use small steps near obstructions.
2. Click **Both motor faces up → Save zero**. This sends the existing Teensy
   `Z` command, which saves each currently commanded pose as its EEPROM zero
   without moving the servos. The app captures the resulting reference pulse
   for each motor in `calibration.json`. There is **no physical position
   feedback**: turning an unpowered servo by hand cannot be captured this way.
3. The clicked zero is **0° relative to motor-facing-up** in the hardware UI.
   In the unchanged reversed-thrust model that pose is physical model angle
   **90°**, and the simulated thrust points down. **Servo 1 is rear**: move
   **−180° clockwise** from zero to face down. **Servo 2 is front**: move
   **+180° counterclockwise** from zero to face down. Both downward-facing
   endpoints are model angle 270° (the rear uses the equivalent negative-angle
   mechanical path). The 90° model reference is fixed by the up-facing pose.
   There is no silent modulo-360 wrapping. Trajectories that
   cross a discontinuity or exceed the 270° mechanical travel are rejected.
4. Use **Test rear −1 cmd CW** and **Test front +1 cmd CCW** to observe the actual
   directions with the brushless motors disconnected. Set each `direction`
   to +1 if increasing PWM pulse width produces positive (CCW) signed travel,
   otherwise −1. Retest after changing it. **Return both to zero** commands
   the captured up-facing poses.
   On the current assembly, both raw `−` jogs were observed clockwise and both
   raw `+` jogs counterclockwise. Because the Teensy mirrors servo 2 internally,
   this gives rear PWM direction `+1` and front PWM direction `−1`.
5. From the saved up-facing zeros, enter zeroing mode again and jog each motor
   until its face physically points straight down. Click **Mark rear face down**
   and **Mark front face down** at the visually confirmed poses. This measures
   each servo's physical degrees per microsecond independently. The previous
   0.150°/µs assumption described the 300° servo option in older code; that
   code also supported a 5-turn 1800° option. It was incorrect to infer from
   the nominal number that your current zero positions cannot reach 180°.
6. Identify safe **signed travel from the clicked zero** for each servo and a
   collision-free abort pose. The rear's nominal travel is −270° to 0°; the
   front's is 0° to +270°. These are only starting fields, not verified safe
   mechanical limits. Check the assembled linkage before approving them.
   Once the physical conversion is measured, the app displays pulse-limited
   physical travel. Set safe limits within the actual linkage clearance.
7. Verify the two Teensy EEPROM zeros displayed after capture. They are saved
   as `firmware_zero_deg`; playback checks them against the Teensy again.
   Check the explicit calibration box and save the complete file.
8. Run **Dry run**. The firmware glides at 120 firmware command degrees per
   second; the physical rate depends on each measured pulse mapping.

The conversion uses the captured reference pulse, model angle at that pose,
direction, and each measured physical °/µs, then converts the result into the existing Teensy gimbal command,
including its EEPROM zero and fixed mirror direction. **There is no second
180° thrust reversal in this hardware mapping.**

With motor power disconnected, use **Connect Robot** and verify that the
Teensy reports disarmed. **Initialize Physical Servos** moves to the simulated
initial actuator pose through the firmware's rate-limited glide. Inspect the
robot and allow it to settle. **Enable Servo-Only Playback**, then confirm the
separate **Start** prompt. The scheduler uses the original controller times
and a monotonic clock; the laptop viewer follows that same playback clock.
Missed commands are logged as missed rather than sent in a burst. **Pause**
holds the last servo command. Moving the slider only moves the simulation;
**Seek hardware to selected time** is separate, waits for the Teensy command
estimate to reach the pose, and requires explicit resume. **Stop** sends `x`
and requests the calibrated safe pose. **Restart physical** reinitializes but
does not automatically enable or start.

Teensy telemetry reports its internal gliding command, **not measured physical
servo feedback**. Physical orientation must be checked visually. On power-up,
the existing firmware attaches servos and writes its saved zero pose before
this application connects; support the robot and keep the travel path clear.
Communication loss prevents any guarantee of moving to the safe pose; the
Teensy ESC watchdog still disarms motors, and motor power must remain physically
disconnected for this workflow.

## Saved results

Each run creates `experiments/experiment_YYYY_MM_DD_HH_MM_SS/` containing
`config.json`, 1000 Hz `simulation.csv`, 20 Hz `control_commands.csv`,
`summary.json`, `warnings.json`, and `plots/performance.png`. If hardware
playback occurs, `hardware_playback.csv` records scheduled and actual monotonic
transmission times, timing error, sent commands and missed deadlines. No
physical thrust, servo angle or contact-force measurements are claimed.

The mathematical model is valid only for the assumed rear-floor/front-wall
contact mode. A negative predicted reaction ends the simulation; lesser
violations of the requested positive margins are retained and reported. No
powered transition or autonomous wall climb is implemented.
