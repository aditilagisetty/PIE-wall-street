/*
 * Test Rig: two props + two directly driven gimbal servos + IMU
 *
 * Controls 2 props, one gimbal servo per prop, and two front steering
 * servos (one per front wheel, reverse Ackermann). Inner-axis commands
 * remain in the serial protocol but have no output in this build.
 * Board: Teensy 4.0. Wiring for this build: README_DIRECT_PWM.md.
 *
 * Two ways in (same commands on both, replies go to both):
 *   - USB: laptop app (rig_control.py) or the Serial Monitor
 *     ("Newline"; the baud setting is ignored over USB).
 *   - Pi:  Raspberry Pi Zero 2 W on Serial2 at 1 Mbaud (Teensy 8 TX2 -> Pi RXD,
 *          Pi TXD -> Teensy 7 RX2). pi_bridge/pi_bridge.py on the Pi
 *          passes rig_control.py's commands over Wi-Fi.
 *   Use one at a time.
 *
 * Motors: T-Motor V3115 900KV. Very strong! Clamp the rig down and start slow.
 *
 * Wiring for this two-servo build:
 *   Rear ESC signal -> Teensy 12   Front ESC signal -> Teensy 11
 *   Rear gimbal servo signal -> Teensy 1; front gimbal servo signal -> Teensy 0.
 *   Left front steering servo -> Teensy 4; right front steering servo -> Teensy 5.
 *   Power the servos from a suitable external 5-7.4 V supply and share GND
 *   with the Teensy. No PCA9685 servo driver is used.
 *   I2C bus 1 (Wire1, SDA1 17 / SCL1 16, 400 kHz): ICM45686 IMU
 *   Pi link: Teensy 8 (TX2) -> Pi pin 10 (RXD), Teensy 7 (RX2) <- Pi pin 8 (TXD)
 *   Connect all the grounds together.
 *   Don't connect the ESC red wires to anything.
 *
 * Commands:
 *   s 10 10 20 20 15 5 5
 *                   gimbal 1, gimbal 2, prop 1 %, prop 2 %, steering,
 *                   gimbal 1 axis 2, gimbal 2 axis 2
 *                   (the last 3 are optional; leave them off and they stay put)
 *                   steering = turn angle of the car's center line, degrees,
 *                   + = turn left. Each front wheel gets its own angle from
 *                   it (outer wheel turns more, see REVERSE_ACKERMANN).
 *   a             arm the props (throttle must be 0)
 *   v               servo-only lock for this boot; disarm and refuse ESC arm
 *   x               STOP
 *   z 1 3.5         make 3.5 deg (from servo middle) gimbal 1's new zero
 *   z 2 -2          make -2 deg gimbal 2's new zero
 *   z 3 1.5         make 1.5 deg the left steering servo's zero (wheel straight)
 *   z 4 -1          make -1 deg the right steering servo's zero
 *   z 5..6          retained for protocol compatibility; no output here
 *   Z               save both current commanded gimbal positions as zero
 *   z               print all zeros
 *   Zeros are saved on the Teensy, so they stay after unplugging.
 *   All other angles are measured from these zeros.
 *   b               I2C check: scan the IMU bus
 *   i               zero the IMU: hold the car still and level for 1 s.
 *                   Pitch, roll and yaw all become 0 here. The pitch/roll zero
 *                   is saved; yaw starts at 0 on every power-up.
 *   u               IMU true zero: forget the "i" zero, so pitch/roll are
 *                   measured from real level (gravity). Right only if the IMU
 *                   board is mounted flat and square. Saved.
 *   e 1 / e 0       speed reports (E lines, below) on / off. Off at power-up.
 *   f <23 numbers>  start soft fall (reverse flip-up), run here on every IMU
 *                   sample. pi_bridge builds this line; see startSoftFall.
 *   h               soft-fall heartbeat (the Pi sends one per telemetry line).
 *                   During soft fall only x, v, h, p and e are accepted.
 *
 * IMU (ICM-45686 on I2C, 0x68 or 0x69, found automatically):
 *   pitch + = nose up, roll + = right side down, yaw + = turned left.
 *   Pitch and roll come from gyro + gravity, so they don't drift.
 *   Yaw is gyro only (no compass): it drifts slowly. Re-zero with "i".
 *   If pitch and roll come out swapped or backwards, fix IMU_AXIS / IMU_SIGN.
 *
 * Gimbal 2 is mounted on the other side of the car, so GIMBAL_DIR reverses
 * its motion. Same angle in = both props tilt the same way.
 *
 * Safety:
 *   - ESC pins 12/11 produce no PWM until an explicit arm command.
 *   - Props stop if no command comes for 0.5 s (app crashed, cable out,
 *     Wi-Fi dropped).
 *   - Throttle and gimbals glide smoothly to new values. STOP is instant.
 *   - STOP sends the 1000 us motor-off pulse at once, then removes the
 *     ESC signal after 1 s.
 *
 * Sends back 20 times a second:
 *   T,time,gimbal1,gimbal2,prop1 %,prop2 %,armed,steering,axis2 g1,axis2 g2,
 *     pitch,roll,yaw,accel_x,accel_y,accel_z
 *     (angles in degrees, acceleration in g; "nan" when unavailable)
 *   After "e 1", also:
 *   E,speed,accel,still,acc_dev,gyro_dev,idle
 *     forward speed in m/s along the car's x axis (IMU only, see updateSpeed),
 *     forward acceleration in m/s^2, still = 1 while the car is standing still,
 *     then the vibration-filtered stillness measures (acc_dev in g, gyro_dev in
 *     deg/s) and idle = 1 while both props sit at the same low throttle
 *   While soft fall runs, also:
 *   F,time since start ms,chassis angle,switched,rear cut,rear %,front %,
 *     rear gimbal target,front gimbal target,dry,front jumped
 *     (% = the schedule's command before throttle smoothing; dry = 1 means
 *     the ESCs get 0 whatever the schedule says)
 *
 * Libraries: ICM45686 by TDK/Invensense (Library Manager).
 */

#include <Servo.h>    // direct PWM for the two gimbal servos
#include <EEPROM.h>
#include <Wire.h>
#include <ICM45686.h>

// Settings

// Zero for each gimbal, in degrees from the servo middle.
// Only used until you set one with the "z" command.
const float DEFAULT_ZERO_DEG[2] = {0.0, 0.0};

// Biggest zero allowed (degrees from the servo middle)
const float ZERO_LIMIT_DEG = 150.0;

// Turn direction: 1 = normal, -1 = mirrored (gimbal 2 is on the other side)
const int GIMBAL_DIR[2] = {1, -1};

// Max tilt from zero
const float GIMBAL_LIMIT_DEG = 270.0;   // relative to saved zero; pulse still limited to 500-2500 us

// Smoothing: how fast the gimbals glide to a new angle.
// SMOOTH_S = how soft the start/stop is (bigger = softer, slower)
// SPEED = top speed (degrees per second)
const float GIMBAL_SMOOTH_S = 0.02;
const float GIMBAL_SPEED_DEG_PER_S = 600.0;

// Same for throttle
const float THROTTLE_SMOOTH_S = 0.2;

// Max throttle %
const float MAX_THROTTLE_PCT = 100.0;

// Top speed for throttle changes (% per second)
const float THROTTLE_RAMP_PCT_PER_S = 100.0;

// Stop props if no command for this long
const unsigned long COMMAND_TIMEOUT_MS = 500;

// 2nd gimbal axis (one more servo per gimbal)
const int AXIS2_DIR[2] = {1, -1};        // gimbal 2 is mirrored, like the main axis
const float AXIS2_LIMIT_DEG = 150.0;

// Steering: two front-wheel servos, index 0 = left wheel (pin 4), 1 = right wheel (pin 5).
// The "s" command's steering number is the turn angle of the car's center line
// (+ = left). Each wheel gets its own angle. Normal Ackermann turns the inner
// wheel more so both roll around the same turn center; REVERSE_ACKERMANN swaps
// the two angles so the outer wheel turns more.
const int STEER_PINS[2] = {4, 5};        // left, right
// 1 = positive servo degrees turn this wheel to the LEFT, -1 = to the right.
// Check with a small left turn and flip the sign of a wheel that goes the wrong way.
const int STEER_DIR[2] = {-1, -1};
// Pulse per degree for each servo (Vigor and Futaba S3103 differ a little).
// Measure: command a 20 deg turn, measure the wheel, then
//   new value = old value * 20 / measured degrees.
// Starting low on purpose: a too-low value turns the wheels LESS than asked.
const float STEER_US_PER_DEG[2] = {8.0, 8.0};
// Pulse that points each wheel straight (left, right). Set from the trims found
// on the car (left -4.5 deg, right -30 deg at 8 us/deg). Fine trim on top of this
// is saved on the Teensy (z 3 / z 4, or the phone's Steering trim).
const int   STEER_CENTER_US[2] = {1464, 1260};
const int   STEER_MIN_US = 800;          // hard pulse limits for both steering servos
const int   STEER_MAX_US = 2200;
const float STEER_ZERO_LIMIT_DEG = 90.0; // biggest steering trim (pulse still held in 800-2200)
// Geometry (millimetres). WHEELBASE = front axle to rear axle.
// TRACK = distance between the two front steering pivots. MEASURE BOTH.
const float WHEELBASE_MM = 481.0;        // 18.937 in, from vertigo/config.py L
const float TRACK_MM = 250.0;            // placeholder, measure on the car
const float WHEEL_LIMIT_DEG = 35.0;      // most either wheel may turn (linkage limit)
// true: the OUTER wheel turns more (reverse Ackermann). false: the inner wheel does.
const bool  REVERSE_ACKERMANN = true;
// With REVERSE_ACKERMANN, the outer wheel's angle is scaled up so it reaches this
// at full stick (the inner wheel is unchanged). Set equal to WHEEL_LIMIT_DEG for no boost.
const float OUTER_WHEEL_MAX_DEG = 42.0;
const float STEER_SMOOTH_S = 0.1;
const float STEER_SPEED_DEG_PER_S = 180.0;

// Pins

const int ESC_PINS[2]    = {12, 11};  // rear, front
const int GIMBAL_PINS[2] = {1, 0};    // rear, front

// IMU (ICM-45686)
const uint16_t IMU_ODR_HZ      = 400;   // samples per second
const uint16_t IMU_ACCEL_FSR_G = 8;
const uint16_t IMU_GYRO_FSR_DPS = 1000;
const float IMU_KP = 0.5;               // how hard gravity pulls pitch/roll back (bigger = faster, noisier)
const float IMU_ACCEL_TRUST_G = 0.15;   // ignore gravity while |accel| is off 1 g by more than this (bumps, speeding up)
const unsigned long IMU_CAL_MS = 1000;  // how long "i" (and power-up) holds still to measure
const float IMU_STILL_DPS = 5.0;        // more gyro wobble than this during "i" = moved, try again
// Mounting: which IMU axis points along the car's forward / left / up, and its sign.
// Default: IMU x = forward, y = left, z = up (chip on top, silkscreen x arrow to the front).
const int IMU_AXIS[3] = {0, 1, 2};
const int IMU_SIGN[3] = {1, 1, 1};

// Pi link (Serial2 = pins 7 RX2 / 8 TX2)
#define PI_SERIAL Serial2
const long BAUD = 1000000;           // Pi UART; must match BAUD in pi_bridge/pi_bridge.py

// Signal ranges

// Servo: 500-2500 us = 300 degrees
const int   SERVO_MIN_US    = 500;
const int   SERVO_MAX_US    = 2500;
const int   SERVO_CENTER_US = 1500;
const float SERVO_US_PER_DEG = (SERVO_MAX_US - SERVO_MIN_US) / 300.0;

// ESC: 1000 us = off, 2000 us = full
const int ESC_MIN_US = 1000;
const int ESC_MAX_US = 2000;

const unsigned long TELEMETRY_MS = 20;

// State

Servo gimbals[2];
Servo steers[2];

float steerLimitDeg = 0;               // biggest center-line angle that keeps both wheels within WHEEL_LIMIT_DEG (set in setup)
float steerZero[2]  = {0, 0};          // each steering servo's zero = wheel straight
float steerTarget   = 0;               // steering angle asked for
float steerNow      = 0;               // steering angle right now (gliding to target)

float axis2Zero[2]   = {0, 0};          // each 2nd-axis servo's zero
float axis2Target[2] = {0, 0};          // 2nd-axis angle asked for (from zero)
float axis2Now[2]    = {0, 0};          // 2nd-axis angle right now (gliding)

float gimbalZero[2]     = {0, 0};      // each gimbal's zero (from servo middle)
float gimbalTarget[2]   = {0, 0};      // gimbal angle asked for (from zero)
float gimbalNow[2]      = {0, 0};      // gimbal angle right now (gliding to target)
float throttleTarget[2] = {0, 0};      // throttle asked for
float throttle[2]       = {0, 0};      // throttle right now (ramping up to target)
bool armed = false;
bool servoOnlyMode = false;              // set by v; reset only on Teensy reboot
unsigned long lastCommandMs = 0;
// On STOP the ESCs first get the 1000 us "motor off" pulse (obeyed at once),
// then the signal is removed after STOP_HOLD_MS. Removing the signal alone
// leaves the motor at its last throttle until the ESC's own failsafe kicks in.
const unsigned long STOP_HOLD_MS = 1000;
bool stopHolding = false;
unsigned long stopHoldStartMs = 0;
unsigned long lastLoopMs = 0;
unsigned long lastTelemetryMs = 0;

// Soft fall (reverse flip-up), started by "f". The Pi works out the gimbal
// lines from its saved servo marks and sends the thresholds, so the numbers
// live in pi_bridge/wall_tracker.py. The timing and angle rules below must
// match WallTracker.softfall_pct and command_for_pitch there.
// Gimbal lines are in firmware degrees (the "s" command's units):
//   target = a + b * angle, with angle held inside [lo, 90].
//   lo is the trigger angle for the rear before the switch, 0 for the others.
struct SoftFall {
  bool active = false;
  bool dry = false;            // compute everything, but the ESCs get 0
  bool switched = false;       // latched the first time angle < triggerDeg
  bool rearCut = false;        // latched once tipping below rearCutDeg after the rear starts
  bool frontJumped = false;    // latched by the tipping speed or the trigger angle, whichever is first
  bool tipping = false;        // pitch rate above tipDps right now
  unsigned long tipSinceUs = 0;
  float tipDps = 0, tipHoldS = 0;   // 0 = tipping-speed trigger off
  bool newSample = false;      // set by updateImu, used by softFallStep
  unsigned long startUs = 0;
  float imuZero = 0;           // angle = imuZero - pitch
  float triggerDeg = 85, rearCutDeg = 88, offDeg = 10;
  float rearUp[2], rearDown[2], frontUp[2], frontDown[2];  // {a, b}: before / after the switch
  float frontPct = 0, rearPct = 0, frontRampS = 1, rearRampS = 1;
  float finalPct = 0, finalRampS = 1, finalDelayS = 0, rearHoldS = 0;
  float angle = NAN, rearCmd = 0, frontCmd = 0;            // last step, for the F line
};
SoftFall sf;

// Flip-up gimbal tracking ("k"): the Teensy aims both gimbals from the IMU on
// every sample. "s" lines still set the throttles; their gimbal numbers are
// ignored meanwhile. Any stop, soft fall, or 0.5 s without "s" ends it.
struct GimbalTrack {
  bool active = false;
  float imuZero = 0;           // angle = imuZero - pitch, held inside 0-90
  float breakDeg = 0;          // the front changes from lo to hi line here
  float rear[2], frontLo[2], frontHi[2];   // {a, b}: target = a + b * angle
};
GimbalTrack track;

// Everything we print goes to both USB and the Pi
class BothPorts : public Print {
public:
  size_t write(uint8_t b) override {
    Serial.write(b);
    PI_SERIAL.write(b);
    return 1;
  }
  size_t write(const uint8_t *buf, size_t n) override {
    Serial.write(buf, n);
    PI_SERIAL.write(buf, n);
    return n;
  }
};
BothPorts out;

// One line buffer per input port
struct LineReader {
  char buf[320];   // longest is "f" (23 numbers, ~260 chars)
  int len = 0;
};
LineReader usbIn, piIn;
uint8_t piTxBuf[256];   // extra room so telemetry to the Pi never waits

// zero offsets (saved in EEPROM)

const int EEPROM_ADDR = 0;
const long EEPROM_MAGIC = 0x5A45524FL;  // marks that zeros were saved

struct SavedZeros {
  long magic;
  float zero[2];
};

// Steering zeros are saved right after the gimbal zeros
const int  STEER_EEPROM_ADDR = EEPROM_ADDR + sizeof(SavedZeros);
// Changed when STEER_CENTER_US moved, so the old trims reset to 0 instead of counting twice.
const long STEER_EEPROM_MAGIC = 0x53545232L;  // "STR2"
// 2nd-axis zeros right after the steering zeros
const int  AXIS2_EEPROM_ADDR = STEER_EEPROM_ADDR + sizeof(SavedZeros);
const long AXIS2_EEPROM_MAGIC = 0x41583220L;  // "AX2 "

// Read one saved set of zeros. Returns false if nothing valid was saved.
bool readZeros(int addr, long magic, float out[2]) {
  SavedZeros z;
  EEPROM.get(addr, z);
  bool ok = z.magic == magic;
  for (int i = 0; i < 2; i++) ok = ok && !isnan(z.zero[i]) && fabs(z.zero[i]) <= ZERO_LIMIT_DEG;
  if (ok) for (int i = 0; i < 2; i++) out[i] = z.zero[i];
  return ok;
}

void writeZeros(int addr, long magic, const float in[2]) {
  SavedZeros z;
  z.magic = magic;
  for (int i = 0; i < 2; i++) z.zero[i] = in[i];
  EEPROM.put(addr, z);
}

void loadZeros() {
  if (!readZeros(EEPROM_ADDR, EEPROM_MAGIC, gimbalZero)) {
    for (int i = 0; i < 2; i++) gimbalZero[i] = DEFAULT_ZERO_DEG[i];
  }
  if (!readZeros(STEER_EEPROM_ADDR, STEER_EEPROM_MAGIC, steerZero)) {
    steerZero[0] = steerZero[1] = 0;
  }
  if (!readZeros(AXIS2_EEPROM_ADDR, AXIS2_EEPROM_MAGIC, axis2Zero)) {
    axis2Zero[0] = axis2Zero[1] = 0;
  }
}

void saveZeros() {
  writeZeros(EEPROM_ADDR, EEPROM_MAGIC, gimbalZero);
  writeZeros(STEER_EEPROM_ADDR, STEER_EEPROM_MAGIC, steerZero);
  writeZeros(AXIS2_EEPROM_ADDR, AXIS2_EEPROM_MAGIC, axis2Zero);
}

// The app reads this line: gimbal 1, gimbal 2, steer 1, steer 2, axis2 1, axis2 2
void printZeros() {
  out.print(F("# zero: "));
  out.print(gimbalZero[0], 1); out.print(' ');
  out.print(gimbalZero[1], 1); out.print(' ');
  out.print(steerZero[0], 1);  out.print(' ');
  out.print(steerZero[1], 1);  out.print(' ');
  out.print(axis2Zero[0], 1);  out.print(' ');
  out.println(axis2Zero[1], 1);
  // Read by the phone controller to scale its steering stick.
  out.print(F("# steering limit: "));
  out.println(steerLimitDeg, 1);
}

// outputs

// Degrees from the servo middle -> pulse
void writeServo(Servo &servo, float deg) {
  int us = (int)(SERVO_CENTER_US + deg * SERVO_US_PER_DEG + 0.5);
  servo.writeMicroseconds(constrain(us, SERVO_MIN_US, SERVO_MAX_US));
}

void writeGimbals() {
  for (int i = 0; i < 2; i++) writeServo(gimbals[i], gimbalZero[i] + GIMBAL_DIR[i] * gimbalNow[i]);
}

void writeAxis2() {
  // No inner-axis servos are connected in this two-servo build.
}

// Ackermann: the car turns around a point on the rear axle line. For a
// center-line angle `center` (+ = left), that point is R = WHEELBASE / tan(center)
// from the car's middle. Each front wheel points at it, so the inner wheel
// (closer to the point) turns more. With REVERSE_ACKERMANN the two angles are
// swapped, so the outer wheel gets the bigger one.
// out[0] = left wheel, out[1] = right wheel, both in degrees, + = toward the left.
void ackermannAngles(float centerDeg, float out[2]) {
  if (fabsf(centerDeg) < 0.05f) { out[0] = out[1] = centerDeg; return; }
  float sign = centerDeg > 0 ? 1.0f : -1.0f;
  float r = WHEELBASE_MM / tanf(radians(fabsf(centerDeg)));
  float inner = degrees(atanf(WHEELBASE_MM / (r - TRACK_MM / 2)));
  float outer = degrees(atanf(WHEELBASE_MM / (r + TRACK_MM / 2)));
  if (REVERSE_ACKERMANN) {
    float t = inner; inner = outer; outer = t;
    outer = min(outer * OUTER_WHEEL_MAX_DEG / WHEEL_LIMIT_DEG, OUTER_WHEEL_MAX_DEG);
  }
  // Turning left: left wheel is the inner one. Turning right: right wheel is.
  out[0] = sign * (sign > 0 ? inner : outer);
  out[1] = sign * (sign > 0 ? outer : inner);
}

// The center-line angle at which the wheel that turns more reaches WHEEL_LIMIT_DEG
// (same number for normal and reverse Ackermann).
float steeringLimitDeg() {
  float rMin = WHEELBASE_MM / tanf(radians(WHEEL_LIMIT_DEG)) + TRACK_MM / 2;
  return degrees(atanf(WHEELBASE_MM / rMin));
}

void writeSteering() {
  float wheel[2];
  ackermannAngles(steerNow, wheel);
  for (int i = 0; i < 2; i++) {
    float lim = REVERSE_ACKERMANN ? max(WHEEL_LIMIT_DEG, OUTER_WHEEL_MAX_DEG) : WHEEL_LIMIT_DEG;
    float w = constrain(wheel[i], -lim, lim);
    float deg = steerZero[i] + STEER_DIR[i] * w;
    int us = (int)(STEER_CENTER_US[i] + deg * STEER_US_PER_DEG[i] + 0.5f);
    steers[i].writeMicroseconds(constrain(us, STEER_MIN_US, STEER_MAX_US));
  }
}

// ---------- IMU: pitch / roll / yaw ----------
// Car frame: x forward, y left, z up. Orientation = quaternion q (car -> world),
// gyro integration corrected toward gravity (Mahony filter).

ICM456xx imuAt68(Wire1, 0), imuAt69(Wire1, 1); // on I2C bus 1; SA0 low / high
ICM456xx *imu = nullptr;
enum ImuMode { IMU_OFF, IMU_CAL_BOOT, IMU_CAL_ZERO, IMU_RUN };
ImuMode imuMode = IMU_OFF;
float imuQ[4]    = {1, 0, 0, 0};        // filter state (w, x, y, z)
float imuMount[4] = {1, 0, 0, 0};       // saved pitch/roll zero (applied on the car side)
float imuYaw0 = 0;                      // yaw zero (not saved)
bool imuZeroLoaded = false;
float gyroBias[3] = {0, 0, 0};          // rad/s
float calAcc[3], calGyro[3], calGyroMin[3], calGyroMax[3];
int calN = 0;
unsigned long calStartMs = 0, imuLastUs = 0, imuRetryMs = 0;
float imuPitch = NAN, imuRoll = NAN, imuYaw = NAN;   // degrees, for telemetry
float imuPitchRateDps = NAN;                        // fused pitch derivative, deg/s
float imuPreviousPitch = NAN;
float imuAccelG[3] = {NAN, NAN, NAN};                // latest raw acceleration, car frame, in g
unsigned long imuAccelMs = 0;
// Speed estimate state (see updateSpeed)
float spdQ[4] = {1, 0, 0, 0};                // sensor -> world, like imuQ
bool  spdInit = false;
float spdV = 0;                              // m/s along the car's x axis
float spdA = 0;                              // m/s^2, filtered, for telemetry
float spdBias = 0;                           // m/s^2
float spdAccDev = 0;                         // filtered | |a| - 1 g |
float spdGyroBias[3] = {0, 0, 0};            // rad/s, on top of gyroBias
float spdGyroAvg[3] = {0, 0, 0};             // slow average of the gyro, rad/s
float spdGyroDev = 1;                        // filtered change from that average, rad/s
float spdAccLp[3] = {0, 0, 1};               // vibration-filtered accel, g (for "still" while idling)
float spdGyroLp[3] = {0, 0, 0};              // vibration-filtered gyro, rad/s
float spdAccDevLp = 0;                       // like spdAccDev, from spdAccLp
float spdGyroDevLp = 1;                      // like spdGyroDev, from spdGyroLp, rad/s
float spdThrPrev[2] = {0, 0};                // throttle when it last moved
unsigned long spdThrMovedMs = 0;
bool  spdIdle = false;                       // both props held at the same low throttle
bool  spdStill = false;
unsigned long spdQuietSinceMs = 0;
bool  speedReport = false;                   // "e 1": send E lines

const int  IMU_EEPROM_ADDR  = AXIS2_EEPROM_ADDR + sizeof(SavedZeros);
const long IMU_EEPROM_MAGIC = 0x494D5530L;   // "IMU0"
struct SavedImu { long magic; float q[4]; };

void quatMul(const float a[4], const float b[4], float r[4]) {
  float w = a[0]*b[0] - a[1]*b[1] - a[2]*b[2] - a[3]*b[3];
  float x = a[0]*b[1] + a[1]*b[0] + a[2]*b[3] - a[3]*b[2];
  float y = a[0]*b[2] - a[1]*b[3] + a[2]*b[0] + a[3]*b[1];
  float z = a[0]*b[3] + a[1]*b[2] - a[2]*b[1] + a[3]*b[0];
  r[0] = w; r[1] = x; r[2] = y; r[3] = z;
}

void quatNormalize(float q[4]) {
  float n = sqrtf(q[0]*q[0] + q[1]*q[1] + q[2]*q[2] + q[3]*q[3]);
  if (n > 0) for (int i = 0; i < 4; i++) q[i] /= n;
}

float quatYaw(const float q[4]) {
  return atan2f(2 * (q[0]*q[3] + q[1]*q[2]), 1 - 2 * (q[2]*q[2] + q[3]*q[3]));
}

// Level-only orientation (yaw 0) that matches a gravity reading
void quatFromGravity(const float a[3], float q[4]) {
  float roll  = atan2f(a[1], a[2]);
  float pitch = atan2f(-a[0], sqrtf(a[1]*a[1] + a[2]*a[2]));
  float cr = cosf(roll / 2), sr = sinf(roll / 2), cp = cosf(pitch / 2), sp = sinf(pitch / 2);
  q[0] = cr * cp; q[1] = sr * cp; q[2] = cr * sp; q[3] = -sr * sp;
}

void loadImuZero() {
  SavedImu s;
  EEPROM.get(IMU_EEPROM_ADDR, s);
  bool ok = s.magic == IMU_EEPROM_MAGIC;
  float norm2 = 0;
  for (int i = 0; i < 4; i++) {
    ok = ok && isfinite(s.q[i]);
    norm2 += s.q[i] * s.q[i];
  }
  ok = ok && norm2 > 0.25f && norm2 < 4.0f;
  if (ok) for (int i = 0; i < 4; i++) imuMount[i] = s.q[i];
  quatNormalize(imuMount);
  imuZeroLoaded = ok;
}

void saveImuZero() {
  SavedImu s;
  s.magic = IMU_EEPROM_MAGIC;
  for (int i = 0; i < 4; i++) s.q[i] = imuMount[i];
  EEPROM.put(IMU_EEPROM_ADDR, s);
}

void startImuCal(int mode) {   // int, not ImuMode: Arduino puts prototypes above the enum
  for (int i = 0; i < 3; i++) { calAcc[i] = calGyro[i] = 0; calGyroMin[i] = 1e9; calGyroMax[i] = -1e9; }
  calN = 0;
  calStartMs = millis();
  imuMode = (ImuMode)mode;
}

// Find the IMU (0x68 or 0x69) and start it. Then measure gyro bias for 1 s.
bool imuStart() {
  imu = nullptr;
  for (uint8_t addr = 0x68; addr <= 0x69; addr++) {
    Wire1.beginTransmission(addr);
    if (Wire1.endTransmission() != 0) continue;
    ICM456xx *dev = (addr == 0x68) ? &imuAt68 : &imuAt69;
    if (dev->begin() != 0) continue;
    dev->startAccel(IMU_ODR_HZ, IMU_ACCEL_FSR_G);
    dev->startGyro(IMU_ODR_HZ, IMU_GYRO_FSR_DPS);
    imu = dev;
    out.print(F("# IMU found at 0x")); out.println(addr, HEX);
    break;
  }
  if (!imu) {
    imuMode = IMU_OFF;
    for (int i = 0; i < 3; i++) imuAccelG[i] = NAN;
    return false;
  }
  Wire1.setClock(400000);              // begin() may have changed it
  imuLastUs = micros();
  startImuCal(IMU_CAL_BOOT);
  return true;
}

// Read one sample in the car frame: accel in g, gyro in rad/s
bool imuRead(float a[3], float w[3]) {
  inv_imu_sensor_data_t d;
  if (imu->getDataFromRegisters(d) != 0) return false;
  if (d.accel_data[0] == -32768 || d.gyro_data[0] == -32768) return false;   // no data yet
  for (int i = 0; i < 3; i++) {
    int k = IMU_AXIS[i];
    a[i] = IMU_SIGN[i] * d.accel_data[k] * (float)IMU_ACCEL_FSR_G / 32768.0f;
    w[i] = IMU_SIGN[i] * d.gyro_data[k] * (float)IMU_GYRO_FSR_DPS / 32768.0f * DEG_TO_RAD;
  }
  return true;
}

void finishImuCal() {
  bool zeroing = imuMode == IMU_CAL_ZERO;
  float a[3], wobble = 0;
  for (int i = 0; i < 3; i++) {
    a[i] = calAcc[i] / calN;
    wobble = max(wobble, (calGyroMax[i] - calGyroMin[i]) * RAD_TO_DEG);
  }
  if (zeroing && wobble > IMU_STILL_DPS) {
    out.print(F("# IMU zero failed: car moved (")); out.print(wobble, 1);
    out.println(F(" deg/s wobble). Hold it still and send i again."));
    imuMode = IMU_RUN;
    return;
  }
  for (int i = 0; i < 3; i++) gyroBias[i] = calGyro[i] / calN;
  quatFromGravity(a, imuQ);              // start level-only, yaw 0
  spdInit = false;                       // speed estimate restarts from here
  for (int i = 0; i < 3; i++) spdGyroBias[i] = 0;
  if (zeroing) {
    for (int i = 0; i < 4; i++) imuMount[i] = (i == 0) ? imuQ[0] : -imuQ[i];   // undo today's tilt
    saveImuZero();
    imuYaw0 = 0;
    out.println(F("# IMU zero saved: pitch/roll persist; yaw zeroed for this session"));
  } else {
    float c[4];
    quatMul(imuQ, imuMount, c);
    imuYaw0 = quatYaw(c);
    out.println(F("# IMU ready"));
  }
  imuMode = IMU_RUN;
}

// Declared here because tiltStep is defined below (the PlatformIO build has no auto-prototypes).
void tiltStep(float q[4], const float aIn[3], float w[3], float dt, float kp);

void mahony(const float aIn[3], float w[3], float dt) {
  float an = sqrtf(aIn[0]*aIn[0] + aIn[1]*aIn[1] + aIn[2]*aIn[2]);
  tiltStep(imuQ, aIn, w, dt, fabsf(an - 1.0f) < IMU_ACCEL_TRUST_G ? IMU_KP : 0.0f);
}

// One orientation step: gyro, plus a pull toward gravity with gain kp (0 = gyro only)
void tiltStep(float q[4], const float aIn[3], float w[3], float dt, float kp) {
  float an = sqrtf(aIn[0]*aIn[0] + aIn[1]*aIn[1] + aIn[2]*aIn[2]);
  if (kp > 0 && an > 0.1f) {
    float ax = aIn[0] / an, ay = aIn[1] / an, az = aIn[2] / an;
    // where the filter thinks "up" is, in the car frame
    float vx = 2 * (q[1]*q[3] - q[0]*q[2]);
    float vy = 2 * (q[0]*q[1] + q[2]*q[3]);
    float vz = q[0]*q[0] - q[1]*q[1] - q[2]*q[2] + q[3]*q[3];
    w[0] += kp * (ay * vz - az * vy);
    w[1] += kp * (az * vx - ax * vz);
    w[2] += kp * (ax * vy - ay * vx);
  }
  float qd[4] = {
    0.5f * (-q[1]*w[0] - q[2]*w[1] - q[3]*w[2]),
    0.5f * ( q[0]*w[0] + q[2]*w[2] - q[3]*w[1]),
    0.5f * ( q[0]*w[1] - q[1]*w[2] + q[3]*w[0]),
    0.5f * ( q[0]*w[2] + q[1]*w[1] - q[2]*w[0])};
  for (int i = 0; i < 4; i++) q[i] += qd[i] * dt;
  quatNormalize(q);
}

// ---------- Speed estimate (for the phone's speed control) ----------
// The car has no wheel encoders, so forward speed comes from the IMU alone:
// integrate the car's forward acceleration with gravity removed. That drifts,
// so the speed is reset to 0 whenever the car is clearly standing still (no
// rotation, a steady 1 g) with the props either off or idling: both held at the
// same low throttle (the phone's Idle) for a while, so they push against each
// other and nothing is trying to move the car. Idling props shake the IMU, so
// that test uses copies of the accel and gyro with the vibration filtered out.
// Gravity is removed with a separate tilt estimate that trusts gravity only
// while the car is still, so speeding up is not mistaken for tilting. The
// pitch/roll telemetry above is not affected.
const float GRAVITY_MPS2 = 9.80665;
// Still: the gyro barely changes (so a gyro offset from a bumped power-up
// calibration doesn't block it) and reads below a loose limit,
const float SPEED_STILL_GYRO_DEV_DPS = 1.5;
const float SPEED_STILL_GYRO_DPS = 10.0;
const float SPEED_STILL_ACCEL_G = 0.03;      // and |accel| this close to 1 g (filtered)
const unsigned long SPEED_STILL_MS = 300;    // for this long
const float SPEED_ZUPT_MAX_MPS = 0.3;        // a faster estimate needs longer stillness ...
const unsigned long SPEED_STILL_FORCE_MS = 1000; // ... this long, then it is reset whatever it says
const float SPEED_TILT_KP = 1.0;             // gravity pull while still
const float SPEED_BIAS_TAU_S = 0.5;          // forward-accel offset learned while still
const float SPEED_GYRO_BIAS_TAU_S = 2.0;     // gyro offset learned while still
const float SPEED_IDLE_MAX_PCT = 15.0;       // idling = both props at the same throttle, at most this ...
const unsigned long SPEED_IDLE_SETTLE_MS = 600; // ... unchanged for this long (props take ~0.5 s to settle)
const float SPEED_VIB_LP_S = 0.1;            // filter for the idling test (prop vibration is ~100 Hz)

// r = q v q* (rotate v by q)
void quatRotate(const float q[4], const float v[3], float r[3]) {
  float tx = 2 * (q[2]*v[2] - q[3]*v[1]);
  float ty = 2 * (q[3]*v[0] - q[1]*v[2]);
  float tz = 2 * (q[1]*v[1] - q[2]*v[0]);
  r[0] = v[0] + q[0]*tx + (q[2]*tz - q[3]*ty);
  r[1] = v[1] + q[0]*ty + (q[3]*tx - q[1]*tz);
  r[2] = v[2] + q[0]*tz + (q[1]*ty - q[2]*tx);
}

// a: accel in g, wIn: gyro in rad/s (gyroBias already removed), car frame
void updateSpeed(const float a[3], const float wIn[3], float dt, unsigned long nowMs) {
  if (!spdInit) {
    for (int i = 0; i < 4; i++) spdQ[i] = imuQ[i];
    spdV = spdA = spdBias = 0;
    spdQuietSinceMs = nowMs;
    spdInit = true;
  }
  float w[3], wn2 = 0;
  for (int i = 0; i < 3; i++) { w[i] = wIn[i] - spdGyroBias[i]; wn2 += w[i] * w[i]; }
  float an = sqrtf(a[0]*a[0] + a[1]*a[1] + a[2]*a[2]);
  spdAccDev += (fabsf(an - 1.0f) - spdAccDev) * min(1.0f, dt / 0.1f);
  float d2 = 0;
  for (int i = 0; i < 3; i++) {
    spdGyroAvg[i] += (w[i] - spdGyroAvg[i]) * min(1.0f, dt / 1.0f);
    d2 += (w[i] - spdGyroAvg[i]) * (w[i] - spdGyroAvg[i]);
  }
  spdGyroDev += (sqrtf(d2) - spdGyroDev) * min(1.0f, dt / 0.1f);

  // The same measures with the prop vibration filtered out, for idling
  float kv = min(1.0f, dt / SPEED_VIB_LP_S), wl2 = 0, dl2 = 0;
  for (int i = 0; i < 3; i++) {
    spdAccLp[i] += (a[i] - spdAccLp[i]) * kv;
    spdGyroLp[i] += (w[i] - spdGyroLp[i]) * kv;
    wl2 += spdGyroLp[i] * spdGyroLp[i];
    dl2 += (spdGyroLp[i] - spdGyroAvg[i]) * (spdGyroLp[i] - spdGyroAvg[i]);
  }
  float anl = sqrtf(spdAccLp[0]*spdAccLp[0] + spdAccLp[1]*spdAccLp[1] + spdAccLp[2]*spdAccLp[2]);
  spdAccDevLp += (fabsf(anl - 1.0f) - spdAccDevLp) * min(1.0f, dt / 0.1f);
  spdGyroDevLp += (sqrtf(dl2) - spdGyroDevLp) * min(1.0f, dt / 0.1f);

  // Idling: both props asked for the same low throttle, unchanged long enough
  // for the glide and the props' own spin-up/down to finish
  bool propsOff = !armed || (throttle[0] == 0 && throttle[1] == 0);
  if (throttleTarget[0] != spdThrPrev[0] || throttleTarget[1] != spdThrPrev[1]) {
    spdThrPrev[0] = throttleTarget[0];
    spdThrPrev[1] = throttleTarget[1];
    spdThrMovedMs = nowMs;
  }
  spdIdle = armed && !propsOff && throttleTarget[0] == throttleTarget[1]
            && throttleTarget[0] <= SPEED_IDLE_MAX_PCT
            && nowMs - spdThrMovedMs >= SPEED_IDLE_SETTLE_MS;

  bool quiet = (propsOff && spdGyroDev * RAD_TO_DEG < SPEED_STILL_GYRO_DEV_DPS
                && sqrtf(wn2) * RAD_TO_DEG < SPEED_STILL_GYRO_DPS
                && spdAccDev < SPEED_STILL_ACCEL_G)
            || (spdIdle && spdGyroDevLp * RAD_TO_DEG < SPEED_STILL_GYRO_DEV_DPS
                && sqrtf(wl2) * RAD_TO_DEG < SPEED_STILL_GYRO_DPS
                && spdAccDevLp < SPEED_STILL_ACCEL_G);
  if (!quiet) spdQuietSinceMs = nowMs;
  unsigned long quietMs = nowMs - spdQuietSinceMs;
  spdStill = quiet && ((quietMs >= SPEED_STILL_MS && fabsf(spdV) < SPEED_ZUPT_MAX_MPS)
                       || quietMs >= SPEED_STILL_FORCE_MS);

  if (spdStill) {
    float k = min(1.0f, dt / SPEED_GYRO_BIAS_TAU_S);
    for (int i = 0; i < 3; i++) spdGyroBias[i] += w[i] * k;
  }
  tiltStep(spdQ, a, w, dt, spdStill ? SPEED_TILT_KP : 0.0f);

  // Car forward axis, then its level (horizontal) direction in the world
  const float fCar[3] = {1, 0, 0};
  float fS[3], fW[3], aW[3];
  quatRotate(imuMount, fCar, fS);   // car x axis in sensor axes
  quatRotate(spdQ, fS, fW);
  quatRotate(spdQ, a, aW);
  float h = sqrtf(fW[0]*fW[0] + fW[1]*fW[1]);
  if (h < 0.3f) { spdV = 0; spdA = 0; return; }   // nose up a wall: not floor driving
  // Horizontal part only, so gravity drops out
  float aFwd = (aW[0]*fW[0] + aW[1]*fW[1]) / h * GRAVITY_MPS2;

  if (spdStill) {
    spdV = 0;
    spdBias += (aFwd - spdBias) * min(1.0f, dt / SPEED_BIAS_TAU_S);
  } else {
    spdV = constrain(spdV + (aFwd - spdBias) * dt, -20.0f, 20.0f);
  }
  spdA += ((aFwd - spdBias) - spdA) * min(1.0f, dt / 0.05f);
}

void sendSpeed() {
  out.print(F("E,"));
  if (imuMode == IMU_RUN && spdInit && millis() - imuAccelMs < 250) {
    out.print(spdV, 3);  out.print(',');
    out.print(spdA, 2);  out.print(',');
    out.print(spdStill ? 1 : 0); out.print(',');
    bool lp = spdIdle;                     // report what the stillness test is using
    out.print(lp ? spdAccDevLp : spdAccDev, 4); out.print(',');
    out.print((lp ? spdGyroDevLp : spdGyroDev) * RAD_TO_DEG, 2); out.print(',');
    out.println(spdIdle ? 1 : 0);
  } else {
    out.println(F("nan,nan,0,nan,nan,0"));
  }
}

void computeAngles() {
  float c[4], o[4];
  quatMul(imuQ, imuMount, c);                                   // pitch/roll zero
  float y0[4] = {cosf(-imuYaw0 / 2), 0, 0, sinf(-imuYaw0 / 2)};  // yaw zero
  quatMul(y0, c, o);
  float sp = constrain(2 * (o[0]*o[2] - o[3]*o[1]), -1.0f, 1.0f);
  float cp = 1 - 2 * (o[1]*o[1] + o[2]*o[2]);
  imuRoll  = atan2f(2 * (o[0]*o[1] + o[2]*o[3]), 1 - 2 * (o[1]*o[1] + o[2]*o[2])) * RAD_TO_DEG;
  // asin folds back after 90 degrees. atan2 keeps pitch increasing through
  // vertical; its cosine term is the body-up/world-up component, independent
  // of yaw. The tested contact range stays well inside the +/-180 branch cut.
  float pitch = atan2f(-sp, cp) * RAD_TO_DEG;                  // + = nose up
  if (isfinite(imuPitch)) {
    while (pitch - imuPitch > 180.0f) pitch -= 360.0f;
    while (pitch - imuPitch < -180.0f) pitch += 360.0f;
  }
  imuPitch = pitch;
  imuYaw   = atan2f(2 * (o[0]*o[3] + o[1]*o[2]), 1 - 2 * (o[2]*o[2] + o[3]*o[3])) * RAD_TO_DEG;
}

void updateImu() {
  unsigned long nowMs = millis();
  if (imuMode == IMU_OFF) {
    // Not found: look again every 2 s, only while the props are off (it pauses ~10 ms)
    if (!armed && nowMs - imuRetryMs >= 2000) {
      imuRetryMs = nowMs;
      imuStart();
    }
    return;
  }
  unsigned long us = micros();
  if (us - imuLastUs < 1000000UL / IMU_ODR_HZ) return;
  float dt = (us - imuLastUs) * 1e-6f;
  imuLastUs = us;
  if (dt > 0.05f) dt = 0.05f;

  float a[3], w[3];
  if (!imuRead(a, w)) return;
  for (int i = 0; i < 3; i++) imuAccelG[i] = a[i];
  imuAccelMs = nowMs;
  if (imuMode == IMU_CAL_BOOT || imuMode == IMU_CAL_ZERO) {
    for (int i = 0; i < 3; i++) {
      calAcc[i] += a[i];
      calGyro[i] += w[i];
      calGyroMin[i] = min(calGyroMin[i], w[i]);
      calGyroMax[i] = max(calGyroMax[i], w[i]);
    }
    calN++;
    if (nowMs - calStartMs >= IMU_CAL_MS && calN > 10) { finishImuCal(); return; }
    if (imuMode == IMU_CAL_BOOT) return;   // no bias yet: angles start after this
  }
  for (int i = 0; i < 3; i++) w[i] -= gyroBias[i];
  float wSpeed[3] = {w[0], w[1], w[2]};   // mahony() changes w
  mahony(a, w, dt);
  computeAngles();
  sf.newSample = true;
  updateSpeed(a, wSpeed, dt, nowMs);
  // Differentiate the full-precision fused pitch at the 400 Hz IMU rate.
  // This uses the same mounting/zero convention as the transmitted pitch.
  // A short low-pass filter removes correction jitter without adding a
  // separate dynamic state to the chassis controller.
  if (isfinite(imuPreviousPitch) && isfinite(imuPitch) && dt > 0 && dt < 0.02f) {
    float instantDps = (imuPitch - imuPreviousPitch) / dt;
    imuPitchRateDps = isfinite(imuPitchRateDps)
        ? 0.15f * instantDps + 0.85f * imuPitchRateDps : instantDps;
  } else {
    imuPitchRateDps = NAN;
  }
  imuPreviousPitch = imuPitch;
}

void writeEscs() {
  if (!armed) return;
  for (int i = 0; i < 2; i++) {
    int us = (int)(ESC_MIN_US + throttle[i] * (ESC_MAX_US - ESC_MIN_US) / 100.0 + 0.5);
    uint32_t duty = ((uint32_t)constrain(us, ESC_MIN_US, ESC_MAX_US) * 65535 + 10000) / 20000;
    analogWrite(ESC_PINS[i], duty);
  }
}

// turn the props off
void disarm(const __FlashStringHelper *why) {
  bool wasArmed = armed;
  armed = false;
  track.active = false;
  for (int i = 0; i < 2; i++) { throttle[i] = 0; throttleTarget[i] = 0; }
  if (sf.active) {                       // any stop also ends soft fall
    sf.active = false;
    out.print(F("# softfall aborted: ")); out.println(why);
  }
  if (wasArmed) {
    uint32_t offDuty = ((uint32_t)ESC_MIN_US * 65535 + 10000) / 20000;
    for (int i = 0; i < 2; i++) analogWrite(ESC_PINS[i], offDuty);  // motor off now
    stopHolding = true;
    stopHoldStartMs = millis();
  }
  if (wasArmed) { out.print(F("# DISARMED: ")); out.println(why); }
}

// Move value a little closer to target: soft start/stop, capped speed
float glide(float now, float target, float dtS, float smoothS, float maxSpeed) {
  float step = (target - now) * min(1.0, dtS / smoothS);
  float maxStep = maxSpeed * dtS;
  return now + constrain(step, -maxStep, maxStep);
}

void rampThrottle(float dtS) {
  for (int i = 0; i < 2; i++) {
    if (!armed) { throttle[i] = 0; continue; }
    throttle[i] = glide(throttle[i], throttleTarget[i], dtS, THROTTLE_SMOOTH_S, THROTTLE_RAMP_PCT_PER_S);
    if (throttle[i] < 0.05 && throttleTarget[i] == 0) throttle[i] = 0;
  }
}

void moveGimbals(float dtS) {
  for (int i = 0; i < 2; i++) {
    gimbalNow[i] = glide(gimbalNow[i], gimbalTarget[i], dtS, GIMBAL_SMOOTH_S, GIMBAL_SPEED_DEG_PER_S);
  }
  writeGimbals();
}

void moveAxis2(float dtS) {
  for (int i = 0; i < 2; i++) {
    axis2Now[i] = glide(axis2Now[i], axis2Target[i], dtS, GIMBAL_SMOOTH_S, GIMBAL_SPEED_DEG_PER_S);
  }
  writeAxis2();
}

void moveSteering(float dtS) {
  steerNow = glide(steerNow, steerTarget, dtS, STEER_SMOOTH_S, STEER_SPEED_DEG_PER_S);
  writeSteering();
}

// ---------- Soft fall ----------

// Same limits the "s" command checks: within GIMBAL_LIMIT_DEG of the zero
// and inside the 500-2500 us pulse range.
bool gimbalOk(int i, float deg) {
  return isfinite(deg) && fabsf(deg) <= GIMBAL_LIMIT_DEG &&
         fabsf(gimbalZero[i] + GIMBAL_DIR[i] * deg) <= ZERO_LIMIT_DEG;
}

float lineAt(const float ab[2], float angle) { return ab[0] + ab[1] * angle; }

// "k imu_zero break  rear_a rear_b  front_lo_a front_lo_b  front_hi_a front_hi_b"
// starts gimbal tracking; "k" alone hands the gimbals back to "s".
void startTrack(char *p) {
  float v[8];
  for (int k = 0; k < 8; k++) {
    char *end;
    v[k] = strtod(p, &end);
    if (end == p) {
      if (k == 0) { track.active = false; out.println(F("# gimbal track off")); }
      else out.println(F("# gimbal track refused: expected 8 numbers"));
      return;
    }
    if (!isfinite(v[k])) { out.println(F("# gimbal track refused: non-finite number")); return; }
    p = end;
  }
  // Lines are straight, so checking both ends checks every angle in between.
  if (!(v[1] > 0 && v[1] < 90) || !gimbalOk(0, v[2]) || !gimbalOk(0, v[2] + 90 * v[3]) ||
      !gimbalOk(1, v[4]) || !gimbalOk(1, v[4] + v[1] * v[5]) ||
      !gimbalOk(1, v[6] + v[1] * v[7]) || !gimbalOk(1, v[6] + 90 * v[7])) {
    out.println(F("# gimbal track refused: outside the servo range"));
    return;
  }
  track.imuZero = v[0]; track.breakDeg = v[1];
  for (int i = 0; i < 2; i++) {
    track.rear[i] = v[2 + i]; track.frontLo[i] = v[4 + i]; track.frontHi[i] = v[6 + i];
  }
  track.active = true;
  lastCommandMs = millis();
  out.println(F("# gimbal track on"));
}

// One step per fresh IMU sample (400 Hz). No smoothing: the servo's own speed is the limit.
void trackStep() {
  float angle = track.imuZero - imuPitch;
  if (!isfinite(angle)) return;
  float c = constrain(angle, 0.0f, 90.0f);
  gimbalNow[0] = gimbalTarget[0] = lineAt(track.rear, c);
  gimbalNow[1] = gimbalTarget[1] = lineAt(c <= track.breakDeg ? track.frontLo : track.frontHi, c);
}

// "f dry imu_zero trigger rear_cut off  rear_a rear_b rear_down_a rear_down_b
//    front_a front_b front_down_a front_down_b  front% rear% front_ramp rear_ramp
//    final_front% final_ramp final_delay rear_hold [tip_dps tip_hold]"
// tip_dps / tip_hold (optional, 0 or left out = off): once the rear is pulling,
// falling faster than tip_dps for tip_hold seconds makes the front jump to its
// "down" line early. The trigger angle still does it otherwise. The jump skips
// gimbal smoothing, and the rear cut skips throttle smoothing.
// Thrust is on a clock from this command: the front eases 0 -> front% over
// front_ramp, then the rear 0 -> rear% over rear_ramp, holds rear_hold, then
// turns off. final_delay after the rear starts, the front ramps to final_front%
// over final_ramp. The rear turns off for good once the angle drops below
// rear_cut after it has started. The first sample below trigger switches both
// gimbals to their "down" lines for good. At or below off, both motors stop.
void startSoftFall(char *p) {
  float v[21];
  for (int k = 0; k < 21; k++) {
    char *end;
    v[k] = strtod(p, &end);
    if (end == p) { out.println(F("# softfall refused: expected 21 numbers")); return; }
    if (!isfinite(v[k])) { out.println(F("# softfall refused: non-finite number")); return; }
    p = end;
  }
  float tip[2] = {0, 0};
  for (int k = 0; k < 2; k++) {
    char *end;
    tip[k] = strtod(p, &end);
    if (end == p) { tip[0] = tip[1] = 0; break; }
    p = end;
  }
  const __FlashStringHelper *bad = nullptr;
  bool dry = v[0] != 0;
  float trigger = v[2], cut = v[3], off = v[4];
  float *thr = v + 13;   // front%, rear%, front_ramp, rear_ramp, final%, final_ramp, final_delay, rear_hold
  if (sf.active) bad = F("already running");
  else if (!(0 <= off && off < trigger && trigger <= 90 && off < cut && cut <= 90))
    bad = F("angles must satisfy 0 <= off < trigger <= 90 and off < rear cut <= 90");
  else if (!(thr[0] >= 0 && thr[0] <= 100 && thr[1] >= 0 && thr[1] <= 100 && thr[4] >= 0 && thr[4] <= 100))
    bad = F("ESC percentages must be 0-100");
  else if (!(thr[2] > 0 && thr[2] <= 10 && thr[3] > 0 && thr[3] <= 10 && thr[5] > 0 && thr[5] <= 10))
    bad = F("ramps must be 0-10 s");
  else if (!(thr[6] >= 0 && thr[6] <= 10 && thr[7] >= 0 && thr[7] <= 10))
    bad = F("delay and rear hold must be 0-10 s");
  else if (!(tip[0] == 0 || (tip[0] >= 5 && tip[0] <= 200 && tip[1] >= 0.005f && tip[1] <= 0.5f)))
    bad = F("tipping trigger must be 5-200 deg/s for 0.005-0.5 s");
  else if (!dry && (thr[0] > 0 || thr[1] > 0 || thr[4] > 0) && (!armed || servoOnlyMode))
    bad = F("ESCs are not armed");
  else if (imuMode != IMU_RUN || !isfinite(imuPitch) || millis() - imuAccelMs > 250)
    bad = F("IMU not running");
  else {
    // Lines are straight, so checking both ends checks every angle in between.
    const float lo[4] = {trigger, 0, 0, 0};
    const int servo[4] = {0, 0, 1, 1};
    for (int k = 0; k < 4 && !bad; k++) {
      const float *ab = v + 5 + 2 * k;
      if (!gimbalOk(servo[k], lineAt(ab, lo[k])) || !gimbalOk(servo[k], lineAt(ab, 90)))
        bad = F("gimbal line leaves the servo range; check the saved marks");
    }
  }
  if (bad) { out.print(F("# softfall refused: ")); out.println(bad); return; }

  sf.dry = dry;
  sf.imuZero = v[1];
  sf.triggerDeg = trigger; sf.rearCutDeg = cut; sf.offDeg = off;
  for (int i = 0; i < 2; i++) {
    sf.rearUp[i] = v[5 + i];  sf.rearDown[i] = v[7 + i];
    sf.frontUp[i] = v[9 + i]; sf.frontDown[i] = v[11 + i];
  }
  sf.frontPct = thr[0]; sf.rearPct = thr[1]; sf.frontRampS = thr[2]; sf.rearRampS = thr[3];
  sf.finalPct = thr[4]; sf.finalRampS = thr[5]; sf.finalDelayS = thr[6]; sf.rearHoldS = thr[7];
  sf.switched = sf.rearCut = sf.frontJumped = sf.tipping = false;
  sf.tipDps = tip[0]; sf.tipHoldS = tip[1];
  sf.angle = NAN; sf.rearCmd = sf.frontCmd = 0;
  track.active = false;
  sf.startUs = micros();
  sf.newSample = true;           // first step on the current sample
  sf.active = true;
  lastCommandMs = millis();
  out.println(dry ? F("# softfall active (dry: ESCs held at 0)") : F("# softfall active"));
}

// One step per fresh IMU sample (400 Hz).
void softFallStep() {
  float angle = sf.imuZero - imuPitch;
  if (!isfinite(angle) || angle < -10 || angle > 100) {
    disarm(F("IMU angle outside -10 to 100 deg"));
    return;
  }
  if (angle <= sf.offDeg) {
    out.print(F("# softfall done: ")); out.print(angle, 1);
    out.print(F(" deg is at or below ")); out.print(sf.offDeg, 1);
    out.println(F(" deg, both motors off"));
    sf.active = false;
    disarm(F("soft fall finished"));
    return;
  }
  float t = (micros() - sf.startUs) * 1e-6f;
  float front = sf.frontPct * min(1.0f, t / sf.frontRampS);
  float rear = sf.rearPct * constrain((t - sf.frontRampS) / sf.rearRampS, 0.0f, 1.0f);
  if (t >= sf.frontRampS + sf.rearRampS + sf.rearHoldS) rear = 0;   // held long enough
  if (t > sf.frontRampS && angle < sf.rearCutDeg && !sf.rearCut) {
    sf.rearCut = true;                                              // tipping: stop pushing out
    out.println(F("# softfall rear cut"));
  }
  if (sf.rearCut) rear = 0;
  float k = constrain((t - sf.frontRampS - sf.finalDelayS) / sf.finalRampS, 0.0f, 1.0f);
  front += (sf.finalPct - sf.frontPct) * k;
  if (!sf.switched && angle < sf.triggerDeg) {
    sf.switched = true;
    out.println(F("# softfall switched"));
  }
  // Falling makes the pitch rise (angle = imuZero - pitch), so the pitch rate is the fall rate.
  bool fast = sf.tipDps > 0 && t > sf.frontRampS && isfinite(imuPitchRateDps) && imuPitchRateDps > sf.tipDps;
  if (fast && !sf.tipping) sf.tipSinceUs = micros();
  sf.tipping = fast;
  bool tipped = fast && (micros() - sf.tipSinceUs) * 1e-6f >= sf.tipHoldS;
  if (!sf.frontJumped && (sf.switched || tipped)) {
    sf.frontJumped = true;
    out.print(F("# softfall front jump: ")); out.print(angle, 1);
    out.println(sf.switched ? F(" deg, by angle") : F(" deg, by tipping speed"));
  }
  float c = constrain(angle, 0.0f, 90.0f);
  float rearDeg = sf.switched ? lineAt(sf.rearDown, c)
                              : lineAt(sf.rearUp, constrain(angle, sf.triggerDeg, 90.0f));
  float frontDeg = lineAt(sf.frontJumped ? sf.frontDown : sf.frontUp, c);
  if (!gimbalOk(0, rearDeg) || !gimbalOk(1, frontDeg)) {     // checked at start; belt and braces
    disarm(F("gimbal target outside the servo range"));
    return;
  }
  gimbalTarget[0] = rearDeg;
  gimbalTarget[1] = frontDeg;
  if (sf.frontJumped) gimbalNow[1] = frontDeg;               // no smoothing: the servo's own speed is the limit
  throttleTarget[0] = sf.dry ? 0 : constrain(rear, 0.0f, MAX_THROTTLE_PCT);
  throttleTarget[1] = sf.dry ? 0 : constrain(front, 0.0f, MAX_THROTTLE_PCT);
  if (sf.rearCut) throttle[0] = 0;                           // cut now, no 0.2 s fade
  steerTarget = 0;                                           // wheels straight, like the Pi did
  sf.angle = angle; sf.rearCmd = rear; sf.frontCmd = front;
}

void sendSoftFall() {
  out.print(F("F,"));
  out.print((micros() - sf.startUs) / 1000UL); out.print(',');
  out.print(sf.angle, 2);              out.print(',');
  out.print(sf.switched ? 1 : 0);      out.print(',');
  out.print(sf.rearCut ? 1 : 0);       out.print(',');
  out.print(sf.rearCmd, 2);            out.print(',');
  out.print(sf.frontCmd, 2);           out.print(',');
  out.print(gimbalTarget[0], 2);       out.print(',');
  out.print(gimbalTarget[1], 2);       out.print(',');
  out.print(sf.dry ? 1 : 0);           out.print(',');
  out.println(sf.frontJumped ? 1 : 0);
}

// I2C bus check ("b"): list devices on the IMU bus
int readReg(TwoWire &bus, uint8_t addr, uint8_t reg) {
  bus.beginTransmission(addr);
  bus.write(reg);
  if (bus.endTransmission(false) != 0) return -1;
  if (bus.requestFrom(addr, (uint8_t)1) != 1) return -1;
  return bus.read();
}

void scanBus(TwoWire &bus, const __FlashStringHelper *name) {
  out.println(name);
  int found = 0;
  for (uint8_t a = 1; a < 127; a++) {
    bus.beginTransmission(a);
    if (bus.endTransmission() != 0) continue;
    found++;
    out.print(F("#   0x")); out.print(a, HEX);
    if (a == 0x68 || a == 0x69) {
      int id = readReg(bus, a, 0x72);
      out.print(id == 0xE9 ? F("  ICM-45686 IMU") : F("  IMU? not an ICM-45686, WHO_AM_I(0x72)=0x"));
      if (id != 0xE9) out.print(id, HEX);
    }
    out.println();
  }
  if (!found) out.println(F("#   nothing found: check SDA/SCL (swapped?), 3.3V, GND"));
}

void scanI2C() {
  scanBus(Wire1, F("# I2C bus 1 (SDA1 17, SCL1 16): IMU, expect 0x68 or 0x69"));
}

// commands

void handleLine(char *line) {
  while (*line == ' ') line++;
  char c = line[0];

  if (sf.active && c != '\0' && !strchr("xvhpe", c)) {
    out.println(F("# softfall running: only x, v, h, p and e accepted"));
    return;
  }
  if (c == 'f') {
    startSoftFall(line + 1);
    return;
  }
  if (c == 'k') {
    startTrack(line + 1);
    return;
  }
  if (c == 'h') {
    if (sf.active) lastCommandMs = millis();   // keeps soft fall (and the armed ESCs) alive
    else out.println(F("# h: no soft fall running"));
    return;
  }

  if (c == 's') {
    char *p = line + 1;
    float v[4];
    for (int k = 0; k < 4; k++) {
      char *end;
      v[k] = strtod(p, &end);
      if (end == p) { out.println(F("# usage: s <gimbal1> <gimbal2> <throttle1> <throttle2>")); return; }
      if (!isfinite(v[k])) { out.println(F("# rejected non-finite servo/throttle command")); return; }
      p = end;
    }
    if (servoOnlyMode && (v[2] != 0 || v[3] != 0)) {
      out.println(F("# servo-only mode: throttle must remain zero"));
      return;
    }
    for (int i = 0; i < 2; i++) {
      if (fabsf(v[i]) > GIMBAL_LIMIT_DEG ||
          fabsf(gimbalZero[i] + GIMBAL_DIR[i] * v[i]) > ZERO_LIMIT_DEG) {
        out.println(F("# rejected servo command: beyond calibrated zero or 500-2500 us pulse range"));
        return;
      }
    }
    for (int i = 0; i < 2; i++) {
      if (!track.active) gimbalTarget[i] = v[i];
      throttleTarget[i] = constrain(v[i + 2], 0, MAX_THROTTLE_PCT);
    }
    char *end;
    float steer = strtod(p, &end);                  // optional 5th number
    if (end != p) {
      steerTarget = constrain(steer, -steerLimitDeg, steerLimitDeg);
      p = end;
      for (int i = 0; i < 2; i++) {               // optional 6th and 7th numbers
        float a = strtod(p, &end);
        if (end == p) break;
        axis2Target[i] = constrain(a, -AXIS2_LIMIT_DEG, AXIS2_LIMIT_DEG);
        p = end;
      }
    }
    lastCommandMs = millis();
  } else if (c == 'p') {
    // Timing probe. The bridge forwards lines in order, so this reply proves
    // that the preceding actuator command was parsed. It is not a heartbeat.
    char *end;
    unsigned long sequence = strtoul(line + 1, &end, 10);
    if (end == line + 1 || (*end != '\0' && *end != ' ')) {
      out.println(F("# timing probe expects a sequence number"));
    } else {
      out.print(F("# timing ack "));
      out.print(sequence);
      out.print(' ');
      out.println(micros());
    }
  } else if (c == 'a') {
    if (servoOnlyMode) {
      out.println(F("# servo-only mode: ESC arm refused until reboot"));
    } else if (throttleTarget[0] > 0 || throttleTarget[1] > 0) {
      out.println(F("# not armed: set throttle to 0 first"));
    } else {
      analogWriteResolution(16);
      for (int i = 0; i < 2; i++) analogWriteFrequency(ESC_PINS[i], 50);
      stopHolding = false;
      armed = true;
      writeEscs();  // 1000 us only after explicit arm
      lastCommandMs = millis();
      out.println(F("# ARMED"));
    }
  } else if (c == 'x') {
    disarm(F("stop command"));
    out.println(F("# stopped"));
  } else if (c == 'v') {
    disarm(F("servo-only mode"));
    servoOnlyMode = true;
    out.println(F("# servo-only mode active: ESC arm refused until reboot"));
  } else if (c == 'Z') {
    if (armed) {
      out.println(F("# disarm before saving servo zeros"));
      return;
    }
    track.active = false;
    for (int i = 0; i < 2; i++) {
      // Capture the pulse position currently commanded, including the mirror
      // direction and any existing zero, without making the servo jump.
      gimbalZero[i] = constrain(gimbalZero[i] + GIMBAL_DIR[i] * gimbalNow[i],
                                -ZERO_LIMIT_DEG, ZERO_LIMIT_DEG);
      gimbalNow[i] = 0;
      gimbalTarget[i] = 0;
    }
    saveZeros();
    writeGimbals();
    out.println(F("# servo zeros saved at current commanded positions"));
    printZeros();
  } else if (c == 'z') {
    if (armed) {
      out.println(F("# disarm before changing servo zeros"));
      return;
    }
    char *p = line + 1;
    char *end;
    long which = strtol(p, &end, 10);
    if (end == p) { printZeros(); return; }       // just "z"
    p = end;
    float deg = strtod(p, &end);
    if (end == p || which < 1 || which > 6) {
      out.println(F("# usage: z <1-2 gimbal, 3-4 steer, 5-6 axis 2> <degrees>"));
      return;
    }
    deg = constrain(deg, -ZERO_LIMIT_DEG, ZERO_LIMIT_DEG);
    if (which <= 2) gimbalZero[which - 1] = deg;
    else if (which <= 4) steerZero[which - 3] = constrain(deg, -STEER_ZERO_LIMIT_DEG, STEER_ZERO_LIMIT_DEG);
    else                 axis2Zero[which - 5] = deg;
    saveZeros();
    writeGimbals();
    writeAxis2();
    writeSteering();
    printZeros();
  } else if (c == 'i') {
    if (armed) {
      out.println(F("# disarm before zeroing the IMU"));
    } else if (imuMode == IMU_OFF) {
      out.println(F("# no IMU found (check SDA1 17, SCL1 16, 3.3V, GND)"));
    } else if (imuMode != IMU_RUN) {
      out.println(F("# IMU busy, try again in a second"));
    } else {
      startImuCal(IMU_CAL_ZERO);
      out.println(F("# zeroing IMU: hold the car still for 1 s..."));
    }
  } else if (c == 'u') {
    if (armed) {
      out.println(F("# disarm before changing the IMU reference"));
      return;
    }
    // True zero: forget the saved zero, so pitch/roll are measured from real level (gravity).
    // Only right if the IMU board is mounted flat and square on the car.
    imuMount[0] = 1; imuMount[1] = imuMount[2] = imuMount[3] = 0;
    saveImuZero();
    imuYaw0 = quatYaw(imuQ);               // yaw starts at 0 from here
    out.println(F("# IMU true zero: pitch/roll now from real level (gravity), saved"));
  } else if (c == 'b') {
    scanI2C();
  } else if (c == 'e') {
    speedReport = atoi(line + 1) != 0;
    out.println(speedReport ? F("# speed reports on") : F("# speed reports off"));
  } else if (c != '\0') {
    out.println(F("# unknown command (s a x v z Z i u b e f h k)"));
  }
}

// Read typed commands without pausing the program
void readPort(Stream &port, LineReader &r) {
  while (port.available()) {
    char ch = port.read();
    if (ch == '\r') continue;
    if (ch == '\n') {
      r.buf[r.len] = '\0';
      handleLine(r.buf);
      r.len = 0;
    } else if (r.len < (int)sizeof(r.buf) - 1) {
      r.buf[r.len++] = ch;
    }
  }
}

// USB and the Pi, same commands
void readSerial() {
  readPort(Serial, usbIn);
  readPort(PI_SERIAL, piIn);
}

// ---------- Send data back ----------

void sendTelemetry() {
  out.print(F("T,"));
  out.print(millis());              out.print(',');
  out.print(gimbalNow[0], 1);       out.print(',');
  out.print(gimbalNow[1], 1);       out.print(',');
  out.print(armed ? throttle[0] : 0, 1); out.print(',');
  out.print(armed ? throttle[1] : 0, 1); out.print(',');
  out.print(armed ? 1 : 0);         out.print(',');
  out.print(steerNow, 1);              out.print(',');
  out.print(axis2Now[0], 1);           out.print(',');
  out.print(axis2Now[1], 1);           out.print(',');
  bool ok = imuMode == IMU_RUN || imuMode == IMU_CAL_ZERO;
  if (ok) {
    out.print(imuPitch, 1); out.print(',');
    out.print(imuRoll, 1);  out.print(',');
    out.print(imuYaw, 1);
  } else {
    out.print(F("nan,nan,nan"));
  }
  out.print(',');
  if (imu && millis() - imuAccelMs < 250) {
    out.print(imuAccelG[0], 3); out.print(',');
    out.print(imuAccelG[1], 3); out.print(',');
    out.print(imuAccelG[2], 3);
  } else {
    out.print(F("nan,nan,nan"));
  }
  out.print(',');
  out.println(ok ? imuPitchRateDps : NAN, 3);
}

// ---------- Main ----------

void setup() {
  Serial.begin(BAUD);                  // USB (the baud number doesn't matter on Teensy)
  PI_SERIAL.begin(BAUD);
  PI_SERIAL.addMemoryForWrite(piTxBuf, sizeof(piTxBuf));

  // ESC signals stay off until an explicit arm command.
  for (int i = 0; i < 2; i++) pinMode(ESC_PINS[i], INPUT);

  loadZeros();
  for (int i = 0; i < 2; i++) gimbals[i].attach(GIMBAL_PINS[i], SERVO_MIN_US, SERVO_MAX_US);
  writeGimbals();
  steerLimitDeg = steeringLimitDeg();
  for (int i = 0; i < 2; i++) {
    steerZero[i] = constrain(steerZero[i], -STEER_ZERO_LIMIT_DEG, STEER_ZERO_LIMIT_DEG);
    steers[i].attach(STEER_PINS[i], STEER_MIN_US, STEER_MAX_US);
  }
  writeSteering();                     // wheels straight (steerNow = 0)
  Wire1.begin();                       // bus 1: IMU
  Wire1.setClock(400000);

  loadImuZero();
  out.println(imuZeroLoaded ? F("# saved IMU pitch/roll reference loaded")
                            : F("# IMU using real-level pitch/roll reference"));
  if (!imuStart()) out.println(F("# no IMU found (check SDA1 17, SCL1 16, 3.3V, GND); still looking"));
  imuRetryMs = millis();

  lastLoopMs = millis();
  out.println(F("# test rig ready (disarmed)"));
  printZeros();
}

void loop() {
  readSerial();

  unsigned long now = millis();
  float dtS = (now - lastLoopMs) / 1000.0;
  lastLoopMs = now;

  // Safety: stop if the laptop goes quiet
  if (armed && now - lastCommandMs > COMMAND_TIMEOUT_MS) {
    disarm(F("no command for 0.5 s"));
  }

  // After the STOP hold, remove the ESC signal entirely (no PWM when disarmed)
  if (stopHolding && !armed && now - stopHoldStartMs >= STOP_HOLD_MS) {
    for (int i = 0; i < 2; i++) {
      analogWrite(ESC_PINS[i], 0);
      pinMode(ESC_PINS[i], INPUT);
    }
    stopHolding = false;
  }

  rampThrottle(dtS);
  writeEscs();
  moveGimbals(dtS);
  moveAxis2(dtS);
  moveSteering(dtS);
  updateImu();

  // Soft fall: one step per fresh IMU sample. It needs the heartbeat even
  // when the ESCs are disarmed (dry run), and a live IMU.
  if (sf.active) {
    if (millis() - lastCommandMs > COMMAND_TIMEOUT_MS) disarm(F("no command for 0.5 s"));
    else if (imuMode != IMU_RUN || millis() - imuAccelMs > 250) disarm(F("IMU stopped"));
    else if (sf.newSample) softFallStep();
  }
  if (track.active) {
    if (millis() - lastCommandMs > COMMAND_TIMEOUT_MS) { track.active = false; out.println(F("# gimbal track off")); }
    else if (imuMode == IMU_RUN && sf.newSample) trackStep();
  }
  sf.newSample = false;

  if (now - lastTelemetryMs >= TELEMETRY_MS) {
    lastTelemetryMs = now;
    sendTelemetry();
    if (speedReport) sendSpeed();
    if (sf.active) sendSoftFall();
  }
}
