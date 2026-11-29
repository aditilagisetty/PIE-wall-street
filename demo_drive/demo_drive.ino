/*
 * Demo Drive: drives the car forward, then backward, with no laptop.
 *
 * Power on the car and it runs the demo once by itself:
 *   1. 10 s countdown (LED blinks slow, then fast). Step away from the props!
 *   2. Tilt gimbals forward, spin props up, drive forward.
 *   3. Props down, tilt gimbals backward, spin props up, drive backward.
 *   4. Props off, gimbals level. Done (stays off until you power cycle).
 *
 * Change the numbers in "Demo settings" to tune it.
 *
 * Board: Teensy 4.0. Uses the same wiring and zeros as test_rig. Set the
 * zeros with test_rig + rig_control first; this sketch reads them from the
 * Teensy. Steering is held straight and the 2nd gimbal axis is held at
 * its zero the whole time.
 *
 * Wiring (Teensy pins, same as test_rig and wiring/wallstreet_wiring.kicad_sch):
 *   ESC 1 signal -> 2    ESC 2 signal -> 3
 *   Gimbal 1 -> 4        Gimbal 2 -> 5
 *   Gimbal 1 axis 2 -> 6 Gimbal 2 axis 2 -> 7
 *   Steer 1 -> 8         Steer 2 -> 9
 *   Teensy power: 5 V buck (U3) -> Teensy VIN (no USB needed)
 *
 * SAFETY:
 *   - There's no laptop STOP and no stop button. The kill switch is your only
 *     stop. Keep a hand on it the whole time.
 *   - Test it first with the props OFF the motors.
 *   - Don't plug the battery in while uploading: the countdown starts as soon
 *     as the Teensy turns on.
 */

#include <Servo.h>
#include <EEPROM.h>

// Demo settings

// What the "power" numbers below mean:
//   ESC_US  = ESC pulse width in us, like RCBenchmark (1000 = off, 2000 = full)
//   PERCENT = throttle % (1000 us = 0 %, 2000 us = 100 %)
//   AMPS    = amps per motor (estimated from the motor table below)
enum Units { ESC_US, PERCENT, AMPS };
const Units DRIVE_UNITS = ESC_US;

const float DRIVE_POWER = 1250;          // power while driving, in DRIVE_UNITS (1250 us = 25 %)
const float MAX_THROTTLE_PCT = 40.0;     // hard cap: 1400 us, ~7.9 A per motor

// Motor table: T-Motor V3115 900KV, 10.5" prop, 6S. Amps per motor at each throttle %.
// Swap in your RCBenchmark numbers to match your motors.
const int   CURVE_N = 11;
const float CURVE_THR[CURVE_N]  = {0, 10,   20,   30,   40,   50,    60,    70,    80,    90,    100};
const float CURVE_AMPS[CURVE_N] = {0, 0.24, 1.27, 3.69, 7.91, 13.69, 21.28, 30.46, 41.19, 52.47, 64.37};

const float FORWARD_TILT_DEG  = 45.0;    // gimbal angle to drive forward
const float BACKWARD_TILT_DEG = -45.0;   // gimbal angle to drive backward
                                         // (swap the signs if the car goes the wrong way)

const unsigned long COUNTDOWN_MS = 10000; // wait before anything moves

// Each step: gimbal angle, power (in DRIVE_UNITS), how long (ms). Power 0 = off.
// The rig glides smoothly to each step's values.
struct Step { float tilt; float power; unsigned long ms; };

const Step STEPS[] = {
  // tilt                power         ms
  { 0,                   0,                   1000 },   // settle
  { FORWARD_TILT_DEG,    0,                   1500 },   // aim forward
  { FORWARD_TILT_DEG,    DRIVE_POWER,  3000 },   // drive forward
  { FORWARD_TILT_DEG,    0,                   2000 },   // props down, coast
  { BACKWARD_TILT_DEG,   0,                   1500 },   // aim backward
  { BACKWARD_TILT_DEG,   DRIVE_POWER,  3000 },   // drive backward
  { BACKWARD_TILT_DEG,   0,                   2000 },   // props down, coast
  { 0,                   0,                   1000 },   // level, done
};
const int NUM_STEPS = sizeof(STEPS) / sizeof(STEPS[0]);

// Smoothing (same idea as test_rig)
const float GIMBAL_SMOOTH_S = 0.15;
const float GIMBAL_SPEED_DEG_PER_S = 120.0;
// Prop ramp: how long it takes to go from off to DRIVE_POWER (and back down).
// The props never jump. The ramp time is part of each drive step's time.
const float RAMP_UP_S   = 1.5;
const float RAMP_DOWN_S = 1.0;

// Hardware

const int ESC_PINS[2]    = {2, 3};
const int GIMBAL_PINS[2] = {4, 5};
const int AXIS2_PINS[2]  = {6, 7};
const int STEER_PINS[2]  = {8, 9};
const int LED_PIN        = 13;     // the Teensy's built-in LED

const int GIMBAL_DIR[2] = {1, -1}; // gimbal 2 is on the other side of the car
const float GIMBAL_LIMIT_DEG = 150.0;

const int   SERVO_MIN_US = 500, SERVO_MAX_US = 2500, SERVO_CENTER_US = 1500;
const float SERVO_US_PER_DEG = (SERVO_MAX_US - SERVO_MIN_US) / 300.0;
const int   ESC_MIN_US = 1000, ESC_MAX_US = 2000;

// Saved zeros from test_rig (same spot in memory)
const int  EEPROM_ADDR = 0;
const long EEPROM_MAGIC = 0x5A45524FL;
struct SavedZeros { long magic; float zero[2]; };
// Steering zeros: right after the gimbal zeros (same as test_rig)
const int  STEER_EEPROM_ADDR = EEPROM_ADDR + sizeof(SavedZeros);
const long STEER_EEPROM_MAGIC = 0x53544552L;
const int  AXIS2_EEPROM_ADDR = STEER_EEPROM_ADDR + sizeof(SavedZeros);
const long AXIS2_EEPROM_MAGIC = 0x41583220L;

// ===== State =====

Servo gimbals[2];
Servo escs[2];
Servo steers[2];
Servo axis2s[2];
float gimbalZero[2] = {0, 0};
float steerZero[2]  = {0, 0};
float axis2Zero[2]  = {0, 0};
float tiltNow = 0, throttleNow = 0;
bool stopped = false;

void readZeros(int addr, long magic, float out[2]) {
  SavedZeros z;
  EEPROM.get(addr, z);
  bool ok = z.magic == magic;
  for (int i = 0; i < 2; i++) ok = ok && !isnan(z.zero[i]) && fabs(z.zero[i]) <= 150.0;
  for (int i = 0; i < 2; i++) out[i] = ok ? z.zero[i] : 0;
}

void loadZeros() {
  readZeros(EEPROM_ADDR, EEPROM_MAGIC, gimbalZero);
  readZeros(STEER_EEPROM_ADDR, STEER_EEPROM_MAGIC, steerZero);
  readZeros(AXIS2_EEPROM_ADDR, AXIS2_EEPROM_MAGIC, axis2Zero);
}

void writeServo(Servo &s, float deg) {
  int us = (int)(SERVO_CENTER_US + deg * SERVO_US_PER_DEG + 0.5);
  s.writeMicroseconds(constrain(us, SERVO_MIN_US, SERVO_MAX_US));
}

void writeGimbals() {
  for (int i = 0; i < 2; i++) writeServo(gimbals[i], gimbalZero[i] + GIMBAL_DIR[i] * tiltNow);
}

void writeEscs() {
  float pct = stopped ? 0 : constrain(throttleNow, 0, MAX_THROTTLE_PCT);
  int us = (int)(ESC_MIN_US + pct * (ESC_MAX_US - ESC_MIN_US) / 100.0 + 0.5);
  for (int i = 0; i < 2; i++) escs[i].writeMicroseconds(us);
}

float glide(float now, float target, float dtS, float smoothS, float maxSpeed) {
  float step = (target - now) * min(1.0, dtS / smoothS);
  float maxStep = maxSpeed * dtS;
  return now + constrain(step, -maxStep, maxStep);
}

// Throttle % that should draw this many amps per motor (from the table)
float throttleForAmps(float amps) {
  if (amps <= CURVE_AMPS[0]) return CURVE_THR[0];
  for (int i = 1; i < CURVE_N; i++) {
    if (amps <= CURVE_AMPS[i]) {
      float f = (amps - CURVE_AMPS[i - 1]) / (CURVE_AMPS[i] - CURVE_AMPS[i - 1]);
      return CURVE_THR[i - 1] + f * (CURVE_THR[i] - CURVE_THR[i - 1]);
    }
  }
  return CURVE_THR[CURVE_N - 1];
}

// Turn a step's power (in DRIVE_UNITS) into throttle %
float stepThrottle(float power) {
  float t;
  if (DRIVE_UNITS == AMPS)        t = throttleForAmps(power);
  else if (DRIVE_UNITS == ESC_US) t = power <= 0 ? 0 : (power - ESC_MIN_US) * 100.0 / (ESC_MAX_US - ESC_MIN_US);
  else                            t = power;
  return constrain(t, 0, MAX_THROTTLE_PCT);
}

// Steady ramp: off -> DRIVE_POWER takes RAMP_UP_S, DRIVE_POWER -> off takes RAMP_DOWN_S
float rampThrottle(float now, float target, float dtS) {
  float drivePct = max(stepThrottle(DRIVE_POWER), 1.0);
  float maxStep = (target > now ? drivePct / RAMP_UP_S : drivePct / RAMP_DOWN_S) * dtS;
  return now + constrain(target - now, -maxStep, maxStep);
}

// Props off for good (until power cycle)
void stopForever() {
  stopped = true;
  throttleNow = 0;
  writeEscs();
}

// Keep outputs updated for this long
void runFor(unsigned long ms, float tiltTarget, float throttleTarget) {
  unsigned long start = millis(), last = start;
  while (millis() - start < ms) {
    unsigned long now = millis();
    float dtS = (now - last) / 1000.0;
    last = now;
    tiltNow = glide(tiltNow, constrain(tiltTarget, -GIMBAL_LIMIT_DEG, GIMBAL_LIMIT_DEG),
                    dtS, GIMBAL_SMOOTH_S, GIMBAL_SPEED_DEG_PER_S);
    throttleNow = rampThrottle(throttleNow, constrain(throttleTarget, 0, MAX_THROTTLE_PCT), dtS);
    writeGimbals();
    writeEscs();
    digitalWrite(LED_PIN, throttleNow > 0 ? HIGH : LOW);   // LED on = props spinning
    delay(5);
  }
}

void setup() {
  Serial.begin(115200);          // optional: messages if USB is plugged in
  pinMode(LED_PIN, OUTPUT);

  // Props off first. ESCs also need to see "off" for a few seconds to arm.
  for (int i = 0; i < 2; i++) escs[i].attach(ESC_PINS[i], ESC_MIN_US, ESC_MAX_US);
  writeEscs();

  loadZeros();
  for (int i = 0; i < 2; i++) gimbals[i].attach(GIMBAL_PINS[i], SERVO_MIN_US, SERVO_MAX_US);
  writeGimbals();
  for (int i = 0; i < 2; i++) {                  // 2nd axis at its zero
    axis2s[i].attach(AXIS2_PINS[i], SERVO_MIN_US, SERVO_MAX_US);
    writeServo(axis2s[i], axis2Zero[i]);
  }
  for (int i = 0; i < 2; i++) {                  // wheels straight
    steers[i].attach(STEER_PINS[i], SERVO_MIN_US, SERVO_MAX_US);
    writeServo(steers[i], steerZero[i]);
  }

  Serial.println(F("# demo: countdown"));

  // Countdown: slow blink, then fast blink for the last 3 s
  unsigned long start = millis();
  while (millis() - start < COUNTDOWN_MS) {
    unsigned long left = COUNTDOWN_MS - (millis() - start);
    int period = left < 3000 ? 150 : 500;
    digitalWrite(LED_PIN, (millis() / period) % 2);
    delay(5);
  }

  for (int i = 0; i < NUM_STEPS; i++) {
    Serial.print(F("# demo: step ")); Serial.println(i + 1);
    Serial.print(F("#   throttle % = ")); Serial.println(stepThrottle(STEPS[i].power));
    runFor(STEPS[i].ms, STEPS[i].tilt, stepThrottle(STEPS[i].power));
  }

  stopForever();
  Serial.println(F("# demo: done"));
}

void loop() {
  // Demo is over: keep props off and gimbals where they are.
  writeEscs();
  digitalWrite(LED_PIN, LOW);
}
