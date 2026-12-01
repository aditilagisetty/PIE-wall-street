/*
 * Test Rig: props + gimbals (2 axes each) + steering
 *
 * Controls 2 props, 2 gimbals with 2 axes each, and 2 steering servos
 * (front wheels).
 * Board: Teensy 4.0. Wiring: wiring/wallstreet_wiring.kicad_sch
 *
 * Two ways in (same commands on both, replies go to both):
 *   - USB: laptop app (rig_control.py) or the Serial Monitor
 *     (115200 baud, "Newline").
 *   - Pi:  Raspberry Pi Zero 2 W on Serial2 (Teensy 8 TX2 -> Pi RXD,
 *          Pi TXD -> Teensy 7 RX2). pi_bridge/pi_bridge.py on the Pi
 *          passes rig_control.py's commands over Wi-Fi.
 *   Use one at a time.
 *
 * Motors: T-Motor V3115 900KV. Very strong! Clamp the rig down and start slow.
 *
 * Wiring (same as the schematic):
 *   ESC 1 signal -> Teensy 2    ESC 2 signal -> Teensy 3   (props plug into the ESCs)
 *   All 6 servos plug into the PCA9685 servo driver (U4), which the Teensy
 *   talks to over I2C (Teensy 18 SDA, 19 SCL, 3.3V -> VCC, GND; address 0x40):
 *     ch 0 gimbal 1          ch 1 gimbal 2           (main tilt axis)
 *     ch 2 gimbal 1 axis 2   ch 3 gimbal 2 axis 2    (2nd axis)
 *     ch 4 steer 1           ch 5 steer 2            (front wheels)
 *   Servo power: buck +5V into the PCA9685's green V+ screw terminal.
 *   Pi link: Teensy 8 (TX2) -> Pi pin 10 (RXD), Teensy 7 (RX2) <- Pi pin 8 (TXD)
 *   Connect all the grounds together.
 *   Don't connect the ESC red wires to anything.
 *
 * Commands:
 *   s 10 10 20 20 15 5 5
 *                   gimbal 1, gimbal 2, prop 1 %, prop 2 %, steering,
 *                   gimbal 1 axis 2, gimbal 2 axis 2
 *                   (the last 3 are optional; leave them off and they stay put)
 *   a               arm the props (throttle must be 0)
 *   x               STOP
 *   z 1 3.5         make 3.5 deg (from servo middle) gimbal 1's new zero
 *   z 2 -2          make -2 deg gimbal 2's new zero
 *   z 3 4           make 4 deg steer 1's new zero (wheel straight)
 *   z 4 -1          make -1 deg steer 2's new zero
 *   z 5 2           make 2 deg gimbal 1 axis 2's new zero
 *   z 6 -3          make -3 deg gimbal 2 axis 2's new zero
 *   z               print all zeros
 *   Zeros are saved on the Teensy, so they stay after unplugging.
 *   All other angles are measured from these zeros.
 *
 * Gimbal 2 is mounted on the other side of the car, so it turns the opposite
 * way (GIMBAL_DIR, AXIS2_DIR). Same angle in = both props tilt the same way.
 * If a 2nd axis moves the wrong way, flip its sign in AXIS2_DIR.
 *
 * Steering: 0 = straight, + = turn one way, - = turn the other.
 * The two steering servos are mirror images, so steer 2 is flipped
 * (STEER_DIR). Same angle in = both wheels point the same way.
 * If the car turns the wrong way, swap the signs in STEER_DIR.
 *
 * Safety:
 *   - Props start off.
 *   - Props stop if no command comes for 0.5 s (app crashed, cable out,
 *     Wi-Fi dropped).
 *   - Throttle and gimbals glide smoothly to new values. STOP is instant.
 *
 * Sends back 20 times a second:
 *   T,time,gimbal1,gimbal2,prop1 %,prop2 %,armed,steering,axis2 g1,axis2 g2
 */

#include <Servo.h>    // ESCs only (the servos go through the PCA9685)
#include <EEPROM.h>
#include <Wire.h>

// Settings

// Zero for each gimbal, in degrees from the servo middle.
// Only used until you set one with the "z" command.
const float DEFAULT_ZERO_DEG[2] = {0.0, 0.0};

// Biggest zero allowed (degrees from the servo middle)
const float ZERO_LIMIT_DEG = 150.0;

// Turn direction: 1 = normal, -1 = mirrored (gimbal 2 is on the other side)
const int GIMBAL_DIR[2] = {1, -1};

// Max tilt from zero
const float GIMBAL_LIMIT_DEG = 150.0;   // servo can only do 300 deg total (+-150)

// Smoothing: how fast the gimbals glide to a new angle.
// SMOOTH_S = how soft the start/stop is (bigger = softer, slower)
// SPEED = top speed (degrees per second)
const float GIMBAL_SMOOTH_S = 0.15;
const float GIMBAL_SPEED_DEG_PER_S = 120.0;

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

// Steering
const int STEER_DIR[2] = {1, -1};        // steer 2 is a mirror image of steer 1
const float STEER_LIMIT_DEG = 45.0;      // max turn each way (raise if your linkage allows)
const float STEER_SMOOTH_S = 0.1;
const float STEER_SPEED_DEG_PER_S = 180.0;

// Pins

const int ESC_PINS[2]    = {2, 3};

// PCA9685 servo driver channels (the numbers printed next to the servo headers)
const int GIMBAL_CH[2] = {0, 1};
const int AXIS2_CH[2]  = {2, 3};
const int STEER_CH[2]  = {4, 5};

// PCA9685 servo driver
const uint8_t PCA_ADDR = 0x40;          // A0-A5 pads open
// The chip's internal clock is nominally 25 MHz but varies by board (about 23-27 MHz).
// If a servo's travel looks a few % short/long, adjust this. Center offsets are fixed
// with the "z" zeros anyway.
const float PCA_OSC_HZ = 25000000.0;
const float SERVO_HZ = 50.0;

// Pi link (Serial2 = pins 7 RX2 / 8 TX2)
#define PI_SERIAL Serial2
const long BAUD = 115200;

// Signal ranges

// Servo: 500-2500 us = 300 degrees
const int   SERVO_MIN_US    = 500;
const int   SERVO_MAX_US    = 2500;
const int   SERVO_CENTER_US = 1500;
const float SERVO_US_PER_DEG = (SERVO_MAX_US - SERVO_MIN_US) / 300.0;

// ESC: 1000 us = off, 2000 us = full
const int ESC_MIN_US = 1000;
const int ESC_MAX_US = 2000;

const unsigned long TELEMETRY_MS = 50;

// State

Servo escs[2];

bool pcaOk = false;                    // servo driver found on I2C
int pcaLastTicks[16];                  // last value sent per channel (only send changes)
float pcaUsPerTick = 0;
unsigned long pcaRetryMs = 0;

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
unsigned long lastCommandMs = 0;
unsigned long lastLoopMs = 0;
unsigned long lastTelemetryMs = 0;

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
  char buf[96];    // longest "s" command is ~50 chars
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
const long STEER_EEPROM_MAGIC = 0x53544552L;  // "STER"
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
}

// PCA9685 servo driver (I2C)

const uint8_t PCA_MODE1    = 0x00;
const uint8_t PCA_LED0     = 0x06;      // channel n starts at 0x06 + 4n
const uint8_t PCA_PRESCALE = 0xFE;
const uint8_t MODE1_AI     = 0x20;      // auto-increment registers
const uint8_t MODE1_SLEEP  = 0x10;
const uint8_t MODE1_RESTART = 0x80;

bool pcaWrite8(uint8_t reg, uint8_t val) {
  Wire.beginTransmission(PCA_ADDR);
  Wire.write(reg);
  Wire.write(val);
  return Wire.endTransmission() == 0;
}

// Find the chip, put it to sleep and set 50 Hz. Outputs stay off until pcaWake().
bool pcaStart() {
  Wire.beginTransmission(PCA_ADDR);
  if (Wire.endTransmission() != 0) return false;
  int prescale = (int)(PCA_OSC_HZ / (4096.0 * SERVO_HZ) + 0.5) - 1;   // 121 at 25 MHz
  pcaUsPerTick = 1e6 * (prescale + 1) / PCA_OSC_HZ;                  // ~4.9 us
  for (int i = 0; i < 16; i++) pcaLastTicks[i] = -1;
  return pcaWrite8(PCA_MODE1, MODE1_SLEEP | MODE1_AI)    // prescale can only change while asleep
      && pcaWrite8(PCA_PRESCALE, prescale);
}

void pcaWake() {
  pcaWrite8(PCA_MODE1, MODE1_AI);
  delayMicroseconds(600);                                // oscillator start-up
  pcaWrite8(PCA_MODE1, MODE1_AI | MODE1_RESTART);
}

// Pulse width on one channel (on at tick 0, off after "us")
void pcaPulseUs(int ch, int us) {
  if (!pcaOk) return;
  int ticks = constrain((int)(us / pcaUsPerTick + 0.5), 0, 4095);
  if (ticks == pcaLastTicks[ch]) return;
  Wire.beginTransmission(PCA_ADDR);
  Wire.write(PCA_LED0 + 4 * ch);
  Wire.write(0); Wire.write(0);                          // ON  = 0
  Wire.write(ticks & 0xFF); Wire.write(ticks >> 8);      // OFF = ticks
  if (Wire.endTransmission() == 0) pcaLastTicks[ch] = ticks;
  else pcaOk = false;                                    // lost it: setupServos() retries
}

// outputs

// Degrees from the servo middle -> pulse
void writeServo(int ch, float deg) {
  int us = (int)(SERVO_CENTER_US + deg * SERVO_US_PER_DEG + 0.5);
  pcaPulseUs(ch, constrain(us, SERVO_MIN_US, SERVO_MAX_US));
}

void writeGimbals() {
  for (int i = 0; i < 2; i++) writeServo(GIMBAL_CH[i], gimbalZero[i] + GIMBAL_DIR[i] * gimbalNow[i]);
}

void writeAxis2() {
  for (int i = 0; i < 2; i++) writeServo(AXIS2_CH[i], axis2Zero[i] + AXIS2_DIR[i] * axis2Now[i]);
}

void writeSteering() {
  for (int i = 0; i < 2; i++) writeServo(STEER_CH[i], steerZero[i] + STEER_DIR[i] * steerNow);
}

// Start the servo driver: load every servo's position while asleep, then turn the
// outputs on so they go straight to where they should be. Called again (once a
// second) if the driver is missing or drops off the bus.
void setupServos() {
  bool wasOk = pcaOk;
  pcaOk = pcaStart();
  if (!pcaOk) {
    if (wasOk || pcaRetryMs == 0) out.println(F("# ERROR: servo driver (PCA9685) not found at I2C 0x40. Check SDA 18, SCL 19, VCC 3.3V, GND."));
    return;
  }
  writeGimbals();
  writeAxis2();
  writeSteering();
  pcaWake();
  out.println(F("# servo driver OK"));
}

void writeEscs() {
  for (int i = 0; i < 2; i++) {
    float pct = armed ? throttle[i] : 0;
    int us = (int)(ESC_MIN_US + pct * (ESC_MAX_US - ESC_MIN_US) / 100.0 + 0.5);
    escs[i].writeMicroseconds(constrain(us, ESC_MIN_US, ESC_MAX_US));
  }
}

// turn the props off
void disarm(const __FlashStringHelper *why) {
  bool wasArmed = armed;
  armed = false;
  for (int i = 0; i < 2; i++) { throttle[i] = 0; throttleTarget[i] = 0; }
  writeEscs();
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

// commands

void handleLine(char *line) {
  while (*line == ' ') line++;
  char c = line[0];

  if (c == 's') {
    char *p = line + 1;
    float v[4];
    for (int k = 0; k < 4; k++) {
      char *end;
      v[k] = strtod(p, &end);
      if (end == p) { out.println(F("# usage: s <gimbal1> <gimbal2> <throttle1> <throttle2>")); return; }
      p = end;
    }
    for (int i = 0; i < 2; i++) {
      gimbalTarget[i]   = constrain(v[i],     -GIMBAL_LIMIT_DEG, GIMBAL_LIMIT_DEG);
      throttleTarget[i] = constrain(v[i + 2], 0, MAX_THROTTLE_PCT);
    }
    char *end;
    float steer = strtod(p, &end);                  // optional 5th number
    if (end != p) {
      steerTarget = constrain(steer, -STEER_LIMIT_DEG, STEER_LIMIT_DEG);
      p = end;
      for (int i = 0; i < 2; i++) {               // optional 6th and 7th numbers
        float a = strtod(p, &end);
        if (end == p) break;
        axis2Target[i] = constrain(a, -AXIS2_LIMIT_DEG, AXIS2_LIMIT_DEG);
        p = end;
      }
    }
    lastCommandMs = millis();
  } else if (c == 'a') {
    if (throttleTarget[0] > 0 || throttleTarget[1] > 0) {
      out.println(F("# not armed: set throttle to 0 first"));
    } else {
      armed = true;
      lastCommandMs = millis();
      out.println(F("# ARMED"));
    }
  } else if (c == 'x') {
    disarm(F("stop command"));
    out.println(F("# stopped"));
  } else if (c == 'z') {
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
    else if (which <= 4) steerZero[which - 3] = deg;
    else                 axis2Zero[which - 5] = deg;
    saveZeros();
    writeGimbals();
    writeAxis2();
    writeSteering();
    printZeros();
  } else if (c != '\0') {
    out.println(F("# unknown command (s a x z)"));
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
  out.println(axis2Now[1], 1);
}

// ---------- Main ----------

void setup() {
  Serial.begin(BAUD);                  // USB (the baud number doesn't matter on Teensy)
  PI_SERIAL.begin(BAUD);
  PI_SERIAL.addMemoryForWrite(piTxBuf, sizeof(piTxBuf));

  // Props off first
  for (int i = 0; i < 2; i++) escs[i].attach(ESC_PINS[i], ESC_MIN_US, ESC_MAX_US);
  writeEscs();

  loadZeros();
  Wire.begin();
  Wire.setClock(400000);
  setupServos();
  pcaRetryMs = millis();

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

  // Servo driver missing or dropped off the bus: try again once a second
  if (!pcaOk && now - pcaRetryMs >= 1000) {
    pcaRetryMs = now;
    setupServos();
  }

  rampThrottle(dtS);
  writeEscs();
  moveGimbals(dtS);
  moveAxis2(dtS);
  moveSteering(dtS);

  if (now - lastTelemetryMs >= TELEMETRY_MS) {
    lastTelemetryMs = now;
    sendTelemetry();
  }
}
