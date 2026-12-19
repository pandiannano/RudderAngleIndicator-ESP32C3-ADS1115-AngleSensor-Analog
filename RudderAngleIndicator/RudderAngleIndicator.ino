/*
  ============================================================================
   Rudder Angle Indicator + Hydraulic Oil Level Indicator
   ESP32-C3  +  ADS1115 (16-bit I2C ADC)  +  MR1108 stepper (gauge motor)
  ============================================================================

  HARDWARE
  --------
  ADS1115 (I2C address 0x48, ADDR pin to GND)
    AIN0 : Rudder angle sensor   (0..360 deg  ->  0..3.3 V)
    AIN1 : Hydraulic oil float sensor (0..190 ohm) in a divider:
             VDD --[510R]--+-- AIN1
                           |
                     [float 0..190R]
                           |
                          GND
    AIN2 : GND  (reference: offset check)
    AIN3 : VDD  (reference: 3.3 V supply check / ratiometric correction)

  MR1108 gauge stepper (3-wire drive, 315 deg travel, 3 steps per degree)
    Pin 1          -> GPIO0
    Pin 2 + Pin 3  -> GPIO1  (shorted together)
    Pin 4          -> GPIO2

  I2C (change below if your board uses other pins)
    SDA -> GPIO8,  SCL -> GPIO9

  METER MAPPING
  -------------
    Sensor 135 deg  ->  meter -45  ->  stepper at 135 deg
    Sensor 180 deg  ->  meter   0  ->  stepper at 180 deg (reference zero)
    Sensor 225 deg  ->  meter +45  ->  stepper at 225 deg

  SERIAL (115200 baud, line ending: Newline or Both NL & CR)
  ------
  Type HELP for the full command list. Short version:
    CENTRE / MAX / MIN          calibrate the rudder sensor at its current position
    SET 0 / SET +45 / SET -45   same as CENTRE / MAX / MIN
    LEVEL n                     record current float reading as level n (1..13)
    LEVEL n <volts>             type in the voltage for level n
    STATUS, LEVELS, MON ON/OFF, SAVE, LOAD, DEFAULTS ...

  All calibration values are stored in flash (NVS) and survive power cycles.
  Built-in defaults are used until the first calibration.

  No extra libraries are needed (ADS1115 is driven directly via Wire).
  Compiles with the Espressif "esp32" Arduino core 2.0.x and 3.x
  (Board: "ESP32C3 Dev Module"; enable "USB CDC On Boot" for USB serial).
  ============================================================================
*/

#include <Arduino.h>
#include <Wire.h>
#include <Preferences.h>
#include "esp_timer.h"
#include "driver/gpio.h"

// ============================================================================
//  USER CONFIGURATION (compile-time)
// ============================================================================

// ---- Pins -------------------------------------------------------------------
static const uint8_t PIN_MOTOR_1  = 0;   // MR1108 pin 1
static const uint8_t PIN_MOTOR_23 = 1;   // MR1108 pins 2 + 3
static const uint8_t PIN_MOTOR_4  = 2;   // MR1108 pin 4
static const uint8_t PIN_I2C_SDA  = 8;
static const uint8_t PIN_I2C_SCL  = 9;

// ---- ADS1115 ----------------------------------------------------------------
static const uint8_t ADS_ADDR     = 0x48;
static const uint8_t CH_ANGLE     = 0;   // AIN0
static const uint8_t CH_FLOAT     = 1;   // AIN1
static const uint8_t CH_GND       = 2;   // AIN2
static const uint8_t CH_VDD       = 3;   // AIN3

// ---- Supply -----------------------------------------------------------------
static const float VDD_NOMINAL    = 3.300f;  // all calibration voltages refer to this
static const float VDD_WARN_LOW   = 3.135f;  // -5 %
static const float VDD_WARN_HIGH  = 3.465f;  // +5 %
static const float VDD_REF_MIN    = 2.500f;  // below this AIN3 reading is not trusted
static const float GND_REF_MAX    = 0.050f;  // AIN2 above this -> GND reference fault

// ---- MR1108 stepper ---------------------------------------------------------
static const float   MOTOR_RANGE_DEG     = 315.0f;
static const int     MOTOR_STEPS_PER_DEG = 3;                       // 1/3 deg per step
static const int32_t MOTOR_MAX_STEP      = 945;                     // 315 * 3
static const int32_t MOTOR_HOME_STEPS    = MOTOR_MAX_STEP + 60;     // overdrive into stop
// Homing runs at a constant rate with no ramp, so it must stay below the
// datasheet start-stop frequency (200 Hz full step = 600 half-steps/s = 1667 us).
static const uint32_t MOTOR_HOME_US      = 2000;                    // homing step period
static const uint32_t MOTOR_IDLE_US      = 2000;                    // poll period when idle

// Acceleration profile: { velocity (steps), step period (us) }
// Below the first velocity the first period is used.
// MR1108 datasheet (rated at 5 V): start-stop 200 Hz full step (1667 us per
// half step), max 600 Hz full step (556 us per half step). The coils run at
// 3.3 V here (less torque), so the top speed is kept at 800 us (~417 deg/s).
static const uint16_t ACCEL_TABLE[][2] = {
  {  20, 3000 },
  {  50, 1500 },
  { 100, 1000 },
  { 150,  900 },
  { 300,  800 },
};
static const int ACCEL_ROWS = sizeof(ACCEL_TABLE) / sizeof(ACCEL_TABLE[0]);
static const int MOTOR_MAX_VEL = 300;

// ---- Rudder -----------------------------------------------------------------
static const float CAL_SPAN_DEG       = 45.0f;   // MAX = +45, MIN = -45
static const float ANGLE_FILTER_ALPHA = 0.25f;   // EMA, 0..1 (higher = faster)
static const int   NEEDLE_DEADBAND    = 1;       // steps; ignore jitter of +-1 step
static const float MIN_CAL_SPAN_V     = 0.050f;  // MAX/MIN must be >= 50 mV from centre

// ---- Float sensor -----------------------------------------------------------
static const int   NUM_LEVELS         = 13;
static const float OIL_FILTER_ALPHA   = 0.05f;   // slow EMA against oil sloshing
static const float OIL_HYST_FRAC      = 0.15f;   // hysteresis between levels (fraction of gap)
static const int   FAULT_DEBOUNCE     = 5;       // consecutive samples to change state
static const float OIL_RANGE_MARGIN_MIN = 0.030f;// min window outside first/last level

// ---- Misc -------------------------------------------------------------------
static const int CAL_SAMPLES = 32;               // averaged samples when calibrating

// ============================================================================
//  DEFAULT CALIBRATION (used until the system is calibrated over serial)
// ============================================================================
//
// Rudder sensor: 0..360 deg -> 0..3.3 V  =>  9.1667 mV / deg
//   180 deg ( 0  ) = 1.6500 V
//   225 deg (+45 ) = 2.0625 V
//   135 deg (-45 ) = 1.2375 V
static const float DEF_ANG_V_CENTRE = 1.6500f;
static const float DEF_ANG_V_MAX    = 2.0625f;
static const float DEF_ANG_V_MIN    = 1.2375f;

// Float sensor: V = 3.3 * R / (R + 510)
// Default assumes 13 equal resistance steps up to 190 ohm (R = 190 * n / 13).
// Level 1 = lowest resistance. Replace these with real values via LEVEL n.
//   Level :   R(ohm)  ->  V
static const float DEF_LEVEL_V[NUM_LEVELS] = {
  0.0919f,  //  1 :  14.6
  0.1789f,  //  2 :  29.2
  0.2612f,  //  3 :  43.8
  0.3394f,  //  4 :  58.5
  0.4136f,  //  5 :  73.1
  0.4842f,  //  6 :  87.7
  0.5514f,  //  7 : 102.3
  0.6155f,  //  8 : 116.9
  0.6766f,  //  9 : 131.5
  0.7351f,  // 10 : 146.2
  0.7909f,  // 11 : 160.8
  0.8444f,  // 12 : 175.4
  0.8957f,  // 13 : 190.0
};

// Wire fault thresholds (normalised volts)
//   Short : float wire shorted to GND  -> ~0 V
//   Open  : float wire disconnected    -> ~3.3 V (pulled up by 510R)
static const float DEF_SHORT_V = 0.030f;   // below this = SHORT CIRCUIT  (~4.7 ohm)
static const float DEF_OPEN_V  = 2.800f;   // above this = OPEN CIRCUIT

// ============================================================================
//  PERSISTENT CONFIGURATION
// ============================================================================
static const uint32_t CFG_MAGIC   = 0x52414931;  // "RAI1"
static const uint16_t CFG_VERSION = 1;

struct Config {
  uint32_t magic;
  uint16_t version;
  uint16_t size;
  // Rudder calibration (normalised volts)
  float angVCentre;
  float angVMax;     // voltage at +45
  float angVMin;     // voltage at -45
  // Float calibration (normalised volts)
  float levelV[NUM_LEVELS];
  float shortV;
  float openV;
  // Meter
  float meterCentreDeg;  // stepper angle that represents rudder 0  (default 180)
  float meterScale;      // needle degrees per rudder degree         (default 1.0)
  float rudderLimitDeg;  // display clamp                            (default 45)
  int8_t meterDir;       // +1 / -1 : flips needle direction
  uint8_t motorReverse;  // 1 = reverse coil sequence (if homing runs the wrong way)
  uint8_t ratiometric;   // 1 = correct readings with measured VDD
  uint8_t reserved;
};

static Config cfg;
static Preferences prefs;

static void setDefaultAngle() {
  cfg.angVCentre = DEF_ANG_V_CENTRE;
  cfg.angVMax    = DEF_ANG_V_MAX;
  cfg.angVMin    = DEF_ANG_V_MIN;
}

static void setDefaultLevels() {
  for (int i = 0; i < NUM_LEVELS; i++) cfg.levelV[i] = DEF_LEVEL_V[i];
  cfg.shortV = DEF_SHORT_V;
  cfg.openV  = DEF_OPEN_V;
}

static void setDefaultMeter() {
  cfg.meterCentreDeg = 180.0f;
  cfg.meterScale     = 1.0f;
  cfg.rudderLimitDeg = 45.0f;
  cfg.meterDir       = 1;
  cfg.motorReverse   = 0;
  cfg.ratiometric    = 1;
}

static void setDefaults() {
  memset(&cfg, 0, sizeof(cfg));
  cfg.magic   = CFG_MAGIC;
  cfg.version = CFG_VERSION;
  cfg.size    = sizeof(Config);
  setDefaultAngle();
  setDefaultLevels();
  setDefaultMeter();
}

static bool loadConfig() {
  Config tmp;
  prefs.begin("rai", true);
  size_t len = prefs.getBytesLength("cfg");
  bool ok = false;
  if (len == sizeof(Config)) {
    prefs.getBytes("cfg", &tmp, sizeof(Config));
    ok = (tmp.magic == CFG_MAGIC && tmp.version == CFG_VERSION && tmp.size == sizeof(Config));
  }
  prefs.end();
  if (ok) cfg = tmp;
  return ok;
}

static bool saveConfig() {
  prefs.begin("rai", false);
  size_t n = prefs.putBytes("cfg", &cfg, sizeof(Config));
  prefs.end();
  return n == sizeof(Config);
}

// ============================================================================
//  ADS1115 (minimal driver, single-shot mode)
// ============================================================================
static const uint8_t ADS_REG_CONV = 0x00;
static const uint8_t ADS_REG_CFG  = 0x01;
static const float   ADS_LSB_V    = 4.096f / 32768.0f;   // PGA +-4.096 V -> 125 uV

static bool adsWrite16(uint8_t reg, uint16_t val) {
  Wire.beginTransmission(ADS_ADDR);
  Wire.write(reg);
  Wire.write((uint8_t)(val >> 8));
  Wire.write((uint8_t)(val & 0xFF));
  return Wire.endTransmission() == 0;
}

static bool adsRead16(uint8_t reg, uint16_t &val) {
  Wire.beginTransmission(ADS_ADDR);
  Wire.write(reg);
  if (Wire.endTransmission() != 0) return false;
  if (Wire.requestFrom((uint8_t)ADS_ADDR, (uint8_t)2) != 2) return false;
  val = ((uint16_t)Wire.read() << 8) | Wire.read();
  return true;
}

static bool adsPresent() {
  Wire.beginTransmission(ADS_ADDR);
  return Wire.endTransmission() == 0;
}

// Single-ended read of channel 0..3. Returns volts at the ADC pin.
static bool adsReadVolts(uint8_t ch, float &volts) {
  uint16_t c = 0x8000                       // OS: start conversion
             | ((uint16_t)(4 + ch) << 12)   // MUX: AINx vs GND
             | (1u << 9)                    // PGA: +-4.096 V
             | (1u << 8)                    // MODE: single-shot
             | (5u << 5)                    // DR: 250 SPS
             | 0x0003;                      // comparator disabled
  if (!adsWrite16(ADS_REG_CFG, c)) return false;
  delayMicroseconds(3500);
  uint32_t t0 = millis();
  uint16_t s = 0;
  do {
    if (!adsRead16(ADS_REG_CFG, s)) return false;
    if (s & 0x8000) break;                  // conversion finished
    delayMicroseconds(200);
  } while (millis() - t0 < 25);
  if (!(s & 0x8000)) return false;
  uint16_t raw;
  if (!adsRead16(ADS_REG_CONV, raw)) return false;
  volts = (int16_t)raw * ADS_LSB_V;
  return true;
}

// ============================================================================
//  MR1108 STEPPER DRIVER  (runs from an esp_timer, independent of loop())
// ============================================================================
//
// 3-wire, 6-state half-step sequence (pin1, pin2+3, pin4), as in the MR11xx
// datasheet "Half-stepping Mode of Operation" bit map (one state = 60 deg on
// the rotor = 1/3 deg on the pointer). Same as Switec X25/X27 partial steps.
static const uint8_t MOTOR_SEQ[6][3] = {
  {1, 0, 0},
  {1, 0, 1},
  {0, 0, 1},
  {0, 1, 1},
  {0, 1, 0},
  {1, 1, 0},
};

static esp_timer_handle_t motorTimer = nullptr;
static volatile int32_t motorPos     = 0;   // current step (0 = end stop)
static volatile int32_t motorTarget  = 0;   // requested step
static volatile int32_t motorHomeCnt = 0;   // >0 while homing
static volatile bool    motorHomed   = false;
static int  motorPhase = 0;
static int  motorVel   = 0;
static int  motorDir   = 0;

static void motorWritePhase() {
  digitalWrite(PIN_MOTOR_1,  MOTOR_SEQ[motorPhase][0]);
  digitalWrite(PIN_MOTOR_23, MOTOR_SEQ[motorPhase][1]);
  digitalWrite(PIN_MOTOR_4,  MOTOR_SEQ[motorPhase][2]);
}

// dir = +1 (towards 315 deg) or -1 (towards end stop)
static void motorStepPhase(int dir) {
  if (cfg.motorReverse) dir = -dir;
  motorPhase = (motorPhase + (dir > 0 ? 1 : 5)) % 6;
  motorWritePhase();
}

static uint32_t motorPeriodForVel(int v) {
  for (int i = 0; i < ACCEL_ROWS; i++) {
    if (v <= ACCEL_TABLE[i][0]) return ACCEL_TABLE[i][1];
  }
  return ACCEL_TABLE[ACCEL_ROWS - 1][1];
}

// One motor service tick. Returns microseconds until the next tick.
static uint32_t motorService() {
  // ---- homing: drive into the end stop ----
  if (motorHomeCnt > 0) {
    motorStepPhase(-1);
    int32_t left = motorHomeCnt - 1;
    motorHomeCnt = left;
    if (left == 0) {
      motorPos = 0;
      motorVel = 0;
      motorDir = 0;
      motorHomed = true;
    }
    return MOTOR_HOME_US;
  }
  if (!motorHomed) return MOTOR_IDLE_US;

  int32_t tgt = motorTarget;
  if (tgt < 0) tgt = 0;
  if (tgt > MOTOR_MAX_STEP) tgt = MOTOR_MAX_STEP;

  if (motorPos == tgt && motorVel == 0) {
    motorDir = 0;
    return MOTOR_IDLE_US;
  }

  if (motorVel == 0) {
    motorDir = (tgt > motorPos) ? 1 : -1;
    motorVel = 1;
  }

  // never drive past the mechanical range
  if ((motorDir > 0 && motorPos >= MOTOR_MAX_STEP) || (motorDir < 0 && motorPos <= 0)) {
    motorVel = 0;
    return MOTOR_IDLE_US;
  }

  motorStepPhase(motorDir);
  motorPos = motorPos + motorDir;

  int32_t delta = (motorDir > 0) ? (tgt - motorPos) : (motorPos - tgt);
  if (delta > 0) {
    if (delta < motorVel)            motorVel--;   // decelerate into target
    else if (motorVel < MOTOR_MAX_VEL) motorVel++; // accelerate
  } else if (delta == 0) {
    motorVel = 0;                                  // arrived
  } else {
    motorVel = (motorVel > 1) ? motorVel - 2 : 0;  // target moved behind: brake
  }
  return motorPeriodForVel(motorVel);
}

static void motorTimerCb(void *) {
  uint32_t next = motorService();
  esp_timer_start_once(motorTimer, next);
}

static void motorBegin() {
  pinMode(PIN_MOTOR_1,  OUTPUT);
  pinMode(PIN_MOTOR_23, OUTPUT);
  pinMode(PIN_MOTOR_4,  OUTPUT);
  // Gauge coils draw ~20 mA: use maximum GPIO drive strength.
  gpio_set_drive_capability((gpio_num_t)PIN_MOTOR_1,  GPIO_DRIVE_CAP_3);
  gpio_set_drive_capability((gpio_num_t)PIN_MOTOR_23, GPIO_DRIVE_CAP_3);
  gpio_set_drive_capability((gpio_num_t)PIN_MOTOR_4,  GPIO_DRIVE_CAP_3);
  motorPhase = 0;
  motorWritePhase();

  esp_timer_create_args_t args = {};
  args.callback = &motorTimerCb;
  args.name = "mr1108";
  esp_timer_create(&args, &motorTimer);
  esp_timer_start_once(motorTimer, MOTOR_IDLE_US);
}

static void motorHome() {
  motorHomed = false;
  motorHomeCnt = MOTOR_HOME_STEPS;
}

static int32_t degToStep(float deg) {
  int32_t s = (int32_t)lroundf(deg * MOTOR_STEPS_PER_DEG);
  if (s < 0) s = 0;
  if (s > MOTOR_MAX_STEP) s = MOTOR_MAX_STEP;
  return s;
}

static float stepToDeg(int32_t s) { return (float)s / MOTOR_STEPS_PER_DEG; }

// ============================================================================
//  MEASUREMENT STATE
// ============================================================================
enum OilState : uint8_t { OIL_NORMAL, OIL_SHORT, OIL_OPEN, OIL_RANGE_LOW, OIL_RANGE_HIGH, OIL_UNKNOWN };

static const char *oilStateText(OilState s) {
  switch (s) {
    case OIL_NORMAL:     return "NORMAL";
    case OIL_SHORT:      return "SHORT CIRCUIT (wire shorted to GND)";
    case OIL_OPEN:       return "OPEN CIRCUIT (wire disconnected)";
    case OIL_RANGE_LOW:  return "OUT OF RANGE LOW (resistance too low)";
    case OIL_RANGE_HIGH: return "OUT OF RANGE HIGH (resistance too high)";
    default:             return "UNKNOWN";
  }
}

// raw ADC pin voltages
static float vAngleRaw = 0, vFloatRaw = 0, vGndRaw = 0, vVddRaw = VDD_NOMINAL;
// normalised & filtered
static float vVddF = VDD_NOMINAL;
static float vAngleN = 0, vAngleF = DEF_ANG_V_CENTRE;
static float vFloatN = 0, vFloatF = 0;
static bool  firstSample = true;

static float rudderDeg = 0;     // displayed rudder angle (after clamp)
static float rudderRaw = 0;     // unclamped
static float needleDeg = 180;

static OilState oilState = OIL_UNKNOWN, oilCandidate = OIL_UNKNOWN;
static int oilCandidateCnt = 0;
static int oilLevel = -1;       // 0..12, -1 = unknown

static bool adsFault = false;
static int  adsErrCnt = 0;
static bool vddRefFault = false, gndRefFault = false;
static bool vddWarn = false;

// Operating modes
enum Mode : uint8_t { MODE_AUTO, MODE_TEST, MODE_SWEEP };
static Mode mode = MODE_AUTO;
static int sweepStage = 0;

static bool monitorOn = true;
static uint32_t monitorMs = 1000;

// ============================================================================
//  CONVERSIONS
// ============================================================================
static float normalise(float vPin) {
  float v = vPin - vGndRaw;
  if (cfg.ratiometric && !vddRefFault) {
    float span = vVddF - vGndRaw;
    if (span > 0.1f) v = v * (VDD_NOMINAL / span);
  }
  return v;
}

// Piecewise-linear rudder angle from calibrated centre/max/min.
// Works whether voltage rises or falls with angle.
static float voltsToRudder(float v) {
  float dMax = cfg.angVMax - cfg.angVCentre;
  float dMin = cfg.angVMin - cfg.angVCentre;
  float d    = v - cfg.angVCentre;
  if (d * dMax >= 0.0f) {
    if (fabsf(dMax) < 1e-6f) return 0;
    return  CAL_SPAN_DEG * d / dMax;
  } else {
    if (fabsf(dMin) < 1e-6f) return 0;
    return -CAL_SPAN_DEG * d / dMin;
  }
}

static float rudderToNeedle(float r) {
  float n = cfg.meterCentreDeg + cfg.meterDir * cfg.meterScale * r;
  if (n < 0) n = 0;
  if (n > MOTOR_RANGE_DEG) n = MOTOR_RANGE_DEG;
  return n;
}

static void levelLimits(float &lo, float &hi, float &margin) {
  lo = cfg.levelV[0]; hi = cfg.levelV[0];
  for (int i = 1; i < NUM_LEVELS; i++) {
    lo = min(lo, cfg.levelV[i]);
    hi = max(hi, cfg.levelV[i]);
  }
  margin = 0.5f * (hi - lo) / (NUM_LEVELS - 1);   // half an average level gap
  if (margin < OIL_RANGE_MARGIN_MIN) margin = OIL_RANGE_MARGIN_MIN;
}

static OilState classifyFloat(float v) {
  if (v <= cfg.shortV) return OIL_SHORT;
  if (v >= cfg.openV)  return OIL_OPEN;
  float lo, hi, m;
  levelLimits(lo, hi, m);
  if (v < lo - m) return OIL_RANGE_LOW;
  if (v > hi + m) return OIL_RANGE_HIGH;
  return OIL_NORMAL;
}

static int nearestLevel(float v) {
  int best = 0;
  float bd = fabsf(v - cfg.levelV[0]);
  for (int i = 1; i < NUM_LEVELS; i++) {
    float d = fabsf(v - cfg.levelV[i]);
    if (d < bd) { bd = d; best = i; }
  }
  return best;
}

static void updateOilLevel(float v) {
  int n = nearestLevel(v);
  if (oilLevel < 0 || abs(n - oilLevel) > 1) { oilLevel = n; return; }
  if (n == oilLevel) return;
  // adjacent level: only switch once past the midpoint + hysteresis
  float vc = cfg.levelV[oilLevel], vn = cfg.levelV[n];
  float mid = 0.5f * (vc + vn), gap = fabsf(vn - vc);
  float past = (vn > vc) ? (v - mid) : (mid - v);
  if (past > OIL_HYST_FRAC * gap) oilLevel = n;
}

static bool levelsMonotonic() {
  bool inc = true, dec = true;
  for (int i = 1; i < NUM_LEVELS; i++) {
    if (cfg.levelV[i] <= cfg.levelV[i - 1]) inc = false;
    if (cfg.levelV[i] >= cfg.levelV[i - 1]) dec = false;
  }
  return inc || dec;
}

static float floatResistance(float vN) {
  // R = 510 * V / (Vdd - V)   (normalised to VDD_NOMINAL)
  if (vN >= VDD_NOMINAL - 0.001f) return INFINITY;
  if (vN <= 0) return 0;
  return 510.0f * vN / (VDD_NOMINAL - vN);
}

// ============================================================================
//  SAMPLING
// ============================================================================
static bool readAllChannels() {
  float a, f, g, d;
  if (!adsReadVolts(CH_GND, g))   return false;
  if (!adsReadVolts(CH_VDD, d))   return false;
  if (!adsReadVolts(CH_ANGLE, a)) return false;
  if (!adsReadVolts(CH_FLOAT, f)) return false;
  vGndRaw = g; vVddRaw = d; vAngleRaw = a; vFloatRaw = f;
  return true;
}

// Average N fresh normalised readings of one channel (used for calibration).
static bool sampleAveraged(uint8_t ch, float &out) {
  double sum = 0;
  int ok = 0;
  for (int i = 0; i < CAL_SAMPLES; i++) {
    float g, d, v;
    if (!adsReadVolts(CH_GND, g) || !adsReadVolts(CH_VDD, d) || !adsReadVolts(ch, v)) continue;
    vGndRaw = g; vVddRaw = d;
    vVddF = d;
    vddRefFault = (d - g) < VDD_REF_MIN;
    sum += normalise(v);
    ok++;
  }
  if (ok < CAL_SAMPLES / 2) return false;
  out = (float)(sum / ok);
  return true;
}

static void processSample() {
  // ---- reference checks ----
  bool newGndFault = vGndRaw > GND_REF_MAX;
  bool newVddFault = (vVddRaw - vGndRaw) < VDD_REF_MIN;
  if (firstSample) vVddF = vVddRaw;
  else             vVddF += 0.1f * (vVddRaw - vVddF);
  bool newVddWarn  = !newVddFault && (vVddF < VDD_WARN_LOW || vVddF > VDD_WARN_HIGH);

  if (newGndFault != gndRefFault) {
    gndRefFault = newGndFault;
    Serial.printf(gndRefFault ? "!! GND REFERENCE (AIN2) FAULT: %.4f V\n"
                              : "-- GND reference (AIN2) OK: %.4f V\n", vGndRaw);
  }
  if (newVddFault != vddRefFault) {
    vddRefFault = newVddFault;
    Serial.printf(vddRefFault ? "!! VDD REFERENCE (AIN3) FAULT: %.3f V - ratiometric correction disabled\n"
                              : "-- VDD reference (AIN3) OK: %.3f V\n", vVddRaw);
  }
  if (newVddWarn != vddWarn) {
    vddWarn = newVddWarn;
    Serial.printf(vddWarn ? "!! SUPPLY OUT OF TOLERANCE: VDD = %.3f V (expected %.3f V +-5%%)\n"
                          : "-- Supply back in tolerance: VDD = %.3f V\n", vVddF, VDD_NOMINAL);
  }

  // ---- rudder ----
  vAngleN = normalise(vAngleRaw);
  if (firstSample) vAngleF = vAngleN;
  else             vAngleF += ANGLE_FILTER_ALPHA * (vAngleN - vAngleF);
  rudderRaw = voltsToRudder(vAngleF);
  rudderDeg = constrain(rudderRaw, -cfg.rudderLimitDeg, cfg.rudderLimitDeg);

  if (mode == MODE_AUTO) {
    needleDeg = rudderToNeedle(rudderDeg);
    int32_t t = degToStep(needleDeg);
    if (abs(t - motorTarget) > NEEDLE_DEADBAND) motorTarget = t;
  }

  // ---- float sensor ----
  vFloatN = normalise(vFloatRaw);
  OilState inst = classifyFloat(vFloatN);
  if (inst == oilCandidate) {
    if (oilCandidateCnt < FAULT_DEBOUNCE) oilCandidateCnt++;
  } else {
    oilCandidate = inst;
    oilCandidateCnt = 1;
  }
  if (oilCandidateCnt >= FAULT_DEBOUNCE && oilState != oilCandidate) {
    OilState prev = oilState;
    oilState = oilCandidate;
    if (oilState == OIL_NORMAL) {
      vFloatF = vFloatN;            // restart filter after a fault
      oilLevel = -1;
      Serial.printf("-- OIL SENSOR: %s (%.3f V)\n", oilStateText(oilState), vFloatN);
    } else {
      Serial.printf("!! OIL SENSOR FAULT: %s (%.3f V)\n", oilStateText(oilState), vFloatN);
    }
    (void)prev;
  }
  if (oilState == OIL_NORMAL) {
    vFloatF += OIL_FILTER_ALPHA * (vFloatN - vFloatF);
    int before = oilLevel;
    updateOilLevel(vFloatF);
    if (before >= 0 && before != oilLevel) {
      Serial.printf("-- OIL LEVEL changed: %d -> %d of %d\n", before + 1, oilLevel + 1, NUM_LEVELS);
    }
  }

  firstSample = false;
}

// ============================================================================
//  STATUS OUTPUT
// ============================================================================
static void printStatusLine() {
  if (adsFault) {
    Serial.println("!! ADS1115 NOT RESPONDING - check I2C wiring (SDA/SCL/VDD/GND)");
    return;
  }
  Serial.printf("RUDDER %+6.1f deg (%.4f V) | NEEDLE %5.1f deg%s | OIL ",
                rudderDeg, vAngleF, stepToDeg(motorPos),
                mode == MODE_TEST ? " [TEST]" : (mode == MODE_SWEEP ? " [SWEEP]" : ""));
  if (oilState == OIL_NORMAL && oilLevel >= 0) {
    Serial.printf("LEVEL %2d/%d (%3d%%) %.4f V", oilLevel + 1, NUM_LEVELS,
                  (int)lroundf(100.0f * oilLevel / (NUM_LEVELS - 1)), vFloatF);
  } else {
    Serial.printf("%s %.4f V", oilStateText(oilState), vFloatN);
  }
  Serial.printf(" | VDD %.3f V%s\n", vVddF,
                vddRefFault ? " REF-FAULT" : (vddWarn ? " WARN" : " OK"));
}

static void printStatus() {
  Serial.println();
  Serial.println("================ STATUS ================");
  if (adsFault) Serial.println("ADS1115           : NOT RESPONDING");
  Serial.printf("Raw pins          : AIN0 %.4f  AIN1 %.4f  AIN2 %.4f  AIN3 %.4f V\n",
                vAngleRaw, vFloatRaw, vGndRaw, vVddRaw);
  Serial.printf("Supply            : VDD %.4f V (%s), GND %.4f V (%s), ratiometric %s\n",
                vVddF, vddRefFault ? "REF FAULT" : (vddWarn ? "OUT OF TOLERANCE" : "OK"),
                vGndRaw, gndRefFault ? "FAULT" : "OK", cfg.ratiometric ? "ON" : "OFF");
  Serial.println("--- Rudder ---");
  Serial.printf("Sensor voltage    : %.4f V (normalised, filtered)\n", vAngleF);
  Serial.printf("Rudder angle      : %+.2f deg (unclamped %+.2f, limit +-%.1f)\n",
                rudderDeg, rudderRaw, cfg.rudderLimitDeg);
  Serial.printf("Sensor angle      : %.1f deg (approx, 0..360)\n", vAngleF / VDD_NOMINAL * 360.0f);
  Serial.printf("Cal CENTRE (0)    : %.4f V\n", cfg.angVCentre);
  Serial.printf("Cal MAX  (+45)    : %.4f V\n", cfg.angVMax);
  Serial.printf("Cal MIN  (-45)    : %.4f V\n", cfg.angVMin);
  Serial.println("--- Meter ---");
  Serial.printf("Needle            : %.1f deg (target %.1f), homed %s, mode %s\n",
                stepToDeg(motorPos), stepToDeg(motorTarget), motorHomed ? "yes" : "NO",
                mode == MODE_AUTO ? "AUTO" : (mode == MODE_TEST ? "TEST" : "SWEEP"));
  Serial.printf("Centre/Scale/Dir  : %.1f deg / %.3f / %+d, motor reverse %d\n",
                cfg.meterCentreDeg, cfg.meterScale, cfg.meterDir, cfg.motorReverse);
  Serial.println("--- Oil level ---");
  Serial.printf("Float voltage     : %.4f V (instant), %.4f V (filtered)\n", vFloatN, vFloatF);
  float r = floatResistance(vFloatN);
  if (isinf(r)) Serial.println("Float resistance  : open");
  else          Serial.printf("Float resistance  : %.1f ohm (estimated)\n", r);
  Serial.printf("Wire state        : %s\n", oilStateText(oilState));
  if (oilState == OIL_NORMAL && oilLevel >= 0)
    Serial.printf("Level             : %d of %d (%d%%)\n", oilLevel + 1, NUM_LEVELS,
                  (int)lroundf(100.0f * oilLevel / (NUM_LEVELS - 1)));
  else
    Serial.println("Level             : --- (invalid)");
  Serial.printf("Thresholds        : SHORT < %.3f V, OPEN > %.3f V\n", cfg.shortV, cfg.openV);
  Serial.println("========================================");
}

static void printLevels() {
  Serial.println();
  Serial.println("Float sensor calibration (normalised to 3.300 V):");
  Serial.println("  Level   Volts     ~Ohm   Default");
  for (int i = 0; i < NUM_LEVELS; i++) {
    Serial.printf("  %2d    %.4f  %7.1f   %.4f%s\n", i + 1, cfg.levelV[i],
                  floatResistance(cfg.levelV[i]), DEF_LEVEL_V[i],
                  (oilState == OIL_NORMAL && i == oilLevel) ? "   <-- current" : "");
  }
  Serial.printf("  SHORT below %.3f V, OPEN above %.3f V\n", cfg.shortV, cfg.openV);
  if (!levelsMonotonic())
    Serial.println("  WARNING: levels are not in increasing or decreasing order - check calibration!");
}

static void printHelp() {
  Serial.println();
  Serial.println("========================= COMMANDS =========================");
  Serial.println(" RUDDER CALIBRATION (put the sensor in position first)");
  Serial.println("  CENTRE | CENTER | SET 0   record current position as 0   -> needle 180");
  Serial.println("  MAX    | SET +45          record current position as +45 -> needle 225");
  Serial.println("  MIN    | SET -45          record current position as -45 -> needle 135");
  Serial.println("  ANGLE CENTRE|MAX|MIN <V>  type in a calibration voltage");
  Serial.println("  DEFAULTS ANGLE            restore default rudder calibration");
  Serial.println(" FLOAT SENSOR CALIBRATION (13 levels)");
  Serial.println("  LEVEL <n>                 record current float voltage as level n (1..13)");
  Serial.println("  LEVEL <n> <V>             type in the voltage for level n");
  Serial.println("  LEVELS                    list all level voltages");
  Serial.println("  SHORTV <V> / OPENV <V>    wire fault thresholds");
  Serial.println("  DEFAULTS LEVEL            restore default level table");
  Serial.println(" METER / MOTOR");
  Serial.println("  METER CENTRE <deg>        needle angle for rudder 0 (default 180)");
  Serial.println("  METER SCALE <x>           needle deg per rudder deg (default 1.0)");
  Serial.println("  METER DIR <1|-1>          reverse needle direction");
  Serial.println("  METER LIMIT <deg>         clamp displayed rudder angle (default 45)");
  Serial.println("  MOTOR REV <0|1>           reverse coil sequence (if homing runs wrong way)");
  Serial.println("  HOME                      re-home the needle against its stop");
  Serial.println("  TEST <deg>                move needle to 0..315 deg (manual test)");
  Serial.println("  SWEEP                     full-scale sweep test");
  Serial.println("  AUTO                      back to normal rudder tracking");
  Serial.println(" GENERAL");
  Serial.println("  STATUS | S                detailed status");
  Serial.println("  RAW                       raw ADC pin voltages");
  Serial.println("  MON ON|OFF|<ms>           periodic status line");
  Serial.println("  RATIO ON|OFF              VDD (AIN3) ratiometric correction");
  Serial.println("  SAVE | LOAD               store / reload settings (calibration auto-saves)");
  Serial.println("  DEFAULTS ALL              factory defaults for everything");
  Serial.println("============================================================");
}

// ============================================================================
//  CALIBRATION ACTIONS
// ============================================================================
static void autoSave() {
  Serial.println(saveConfig() ? "   Saved to flash." : "   ERROR: could not save to flash!");
}

static void enterAuto() {
  mode = MODE_AUTO;
  sweepStage = 0;
}

static void calCentre() {
  float v;
  if (!sampleAveraged(CH_ANGLE, v)) { Serial.println("ERROR: ADC read failed"); return; }
  float delta = v - cfg.angVCentre;
  cfg.angVCentre = v;
  // keep the previous spans so the meter stays usable until MAX/MIN are redone
  cfg.angVMax = constrain(cfg.angVMax + delta, 0.0f, VDD_NOMINAL);
  cfg.angVMin = constrain(cfg.angVMin + delta, 0.0f, VDD_NOMINAL);
  vAngleF = v;
  enterAuto();
  Serial.printf("OK CENTRE = %.4f V  -> rudder 0, needle %.0f deg\n", v, cfg.meterCentreDeg);
  Serial.printf("   (MAX/MIN shifted to %.4f / %.4f V - run MAX and MIN to refine)\n",
                cfg.angVMax, cfg.angVMin);
  autoSave();
}

static bool setAngleCal(int which, float v) {   // which: +1 MAX, -1 MIN, 0 CENTRE
  if (v < 0 || v > VDD_NOMINAL + 0.2f) { Serial.println("ERROR: voltage out of range"); return false; }
  if (which == 0) {
    cfg.angVCentre = v;
  } else {
    float d = v - cfg.angVCentre;
    if (fabsf(d) < MIN_CAL_SPAN_V) {
      Serial.printf("ERROR: %.4f V is too close to CENTRE (%.4f V). Move the sensor further.\n",
                    v, cfg.angVCentre);
      return false;
    }
    float other = (which > 0) ? (cfg.angVMin - cfg.angVCentre) : (cfg.angVMax - cfg.angVCentre);
    if (d * other > 0) {
      Serial.printf("WARNING: %s is on the same side of CENTRE as %s. Re-check %s.\n",
                    which > 0 ? "MAX" : "MIN", which > 0 ? "MIN" : "MAX", which > 0 ? "MIN" : "MAX");
    }
    if (which > 0) cfg.angVMax = v; else cfg.angVMin = v;
  }
  return true;
}

static void calMaxMin(int which) {
  float v;
  if (!sampleAveraged(CH_ANGLE, v)) { Serial.println("ERROR: ADC read failed"); return; }
  if (!setAngleCal(which, v)) return;
  vAngleF = v;
  enterAuto();
  Serial.printf("OK %s = %.4f V  -> rudder %+.0f, needle %.0f deg\n",
                which > 0 ? "MAX" : "MIN", v, which * CAL_SPAN_DEG,
                rudderToNeedle(which * CAL_SPAN_DEG));
  autoSave();
}

static void calLevel(int n, bool manual, float vManual) {
  if (n < 1 || n > NUM_LEVELS) { Serial.printf("ERROR: level must be 1..%d\n", NUM_LEVELS); return; }
  float v = vManual;
  if (!manual) {
    if (!sampleAveraged(CH_FLOAT, v)) { Serial.println("ERROR: ADC read failed"); return; }
  }
  if (v <= cfg.shortV) {
    Serial.printf("ERROR: %.4f V is at/below the SHORT threshold (%.3f V) - wire shorted?\n", v, cfg.shortV);
    return;
  }
  if (v >= cfg.openV) {
    Serial.printf("ERROR: %.4f V is at/above the OPEN threshold (%.3f V) - wire disconnected?\n", v, cfg.openV);
    return;
  }
  cfg.levelV[n - 1] = v;
  vFloatF = v;
  oilLevel = -1;
  Serial.printf("OK LEVEL %d = %.4f V (~%.1f ohm)\n", n, v, floatResistance(v));
  if (!levelsMonotonic())
    Serial.println("   NOTE: levels not yet in order - continue calibrating the other levels.");
  autoSave();
}

// ============================================================================
//  COMMAND PARSER
// ============================================================================
static bool parseFloat(const String &s, float &out) {
  if (s.length() == 0) return false;
  char *end;
  out = strtof(s.c_str(), &end);
  return end != s.c_str() && *end == '\0';
}

static int splitTokens(const String &line, String tok[], int maxTok) {
  int n = 0, i = 0, L = line.length();
  while (i < L && n < maxTok) {
    while (i < L && (line[i] == ' ' || line[i] == '\t' || line[i] == '=' || line[i] == ',')) i++;
    if (i >= L) break;
    int st = i;
    while (i < L && !(line[i] == ' ' || line[i] == '\t' || line[i] == '=' || line[i] == ',')) i++;
    tok[n++] = line.substring(st, i);
  }
  return n;
}

static void handleCommand(String line) {
  line.trim();
  if (line.length() == 0) return;
  line.toUpperCase();
  String t[4];
  int n = splitTokens(line, t, 4);
  const String &c = t[0];
  float f;

  if (c == "HELP" || c == "?") { printHelp(); return; }
  if (c == "STATUS" || c == "S") { printStatus(); return; }
  if (c == "LEVELS") { printLevels(); return; }

  if (c == "CENTRE" || c == "CENTER" || c == "ZERO") { calCentre(); return; }
  if (c == "MAX") { calMaxMin(+1); return; }
  if (c == "MIN") { calMaxMin(-1); return; }

  if (c == "SET" && n >= 2 && parseFloat(t[1], f)) {
    if (fabsf(f) < 0.5f)                    { calCentre(); return; }
    if (fabsf(f - CAL_SPAN_DEG) < 0.5f)     { calMaxMin(+1); return; }
    if (fabsf(f + CAL_SPAN_DEG) < 0.5f)     { calMaxMin(-1); return; }
    Serial.println("ERROR: use SET 0, SET +45 or SET -45");
    return;
  }

  if (c == "ANGLE" && n >= 3 && parseFloat(t[2], f)) {
    int which = (t[1] == "CENTRE" || t[1] == "CENTER" || t[1] == "ZERO") ? 0 :
                (t[1] == "MAX") ? 1 : (t[1] == "MIN") ? -1 : 99;
    if (which == 99) { Serial.println("ERROR: ANGLE CENTRE|MAX|MIN <volts>"); return; }
    if (setAngleCal(which, f)) {
      Serial.printf("OK ANGLE %s = %.4f V\n", t[1].c_str(), f);
      enterAuto();
      autoSave();
    }
    return;
  }

  if (c == "LEVEL" && n >= 2) {
    int lv = t[1].toInt();
    if (n >= 3) {
      if (!parseFloat(t[2], f)) { Serial.println("ERROR: LEVEL <n> <volts>"); return; }
      calLevel(lv, true, f);
    } else {
      calLevel(lv, false, 0);
    }
    return;
  }

  if (c == "SHORTV" && n >= 2 && parseFloat(t[1], f)) {
    float lo, hi, m; levelLimits(lo, hi, m);
    if (f < 0 || f >= lo) { Serial.printf("ERROR: must be 0 .. below level minimum (%.3f V)\n", lo); return; }
    cfg.shortV = f; Serial.printf("OK SHORT threshold = %.3f V\n", f); autoSave(); return;
  }
  if (c == "OPENV" && n >= 2 && parseFloat(t[1], f)) {
    float lo, hi, m; levelLimits(lo, hi, m);
    if (f <= hi || f > VDD_NOMINAL) { Serial.printf("ERROR: must be above level maximum (%.3f V) and <= 3.3 V\n", hi); return; }
    cfg.openV = f; Serial.printf("OK OPEN threshold = %.3f V\n", f); autoSave(); return;
  }

  if (c == "METER" && n >= 3 && parseFloat(t[2], f)) {
    if (t[1] == "CENTRE" || t[1] == "CENTER") {
      if (f < 0 || f > MOTOR_RANGE_DEG) { Serial.println("ERROR: 0..315"); return; }
      cfg.meterCentreDeg = f;
    } else if (t[1] == "SCALE") {
      if (f <= 0 || f > 5) { Serial.println("ERROR: 0..5"); return; }
      cfg.meterScale = f;
    } else if (t[1] == "DIR") {
      cfg.meterDir = (f < 0) ? -1 : 1;
    } else if (t[1] == "LIMIT") {
      if (f <= 0 || f > 180) { Serial.println("ERROR: 0..180"); return; }
      cfg.rudderLimitDeg = f;
    } else { Serial.println("ERROR: METER CENTRE|SCALE|DIR|LIMIT <value>"); return; }
    Serial.printf("OK METER %s = %g\n", t[1].c_str(), f);
    autoSave();
    return;
  }

  if (c == "MOTOR" && n >= 3 && t[1] == "REV") {
    cfg.motorReverse = (t[2].toInt() != 0) ? 1 : 0;
    Serial.printf("OK MOTOR REV = %d - re-homing\n", cfg.motorReverse);
    autoSave();
    motorHome();
    return;
  }

  if (c == "HOME") { Serial.println("Homing needle..."); motorHome(); return; }

  if (c == "TEST" && n >= 2 && parseFloat(t[1], f)) {
    if (f < 0 || f > MOTOR_RANGE_DEG) { Serial.println("ERROR: 0..315"); return; }
    mode = MODE_TEST;
    motorTarget = degToStep(f);
    Serial.printf("TEST: needle -> %.1f deg (send AUTO to resume tracking)\n", f);
    return;
  }
  if (c == "SWEEP") { mode = MODE_SWEEP; sweepStage = 0; Serial.println("SWEEP test started"); return; }
  if (c == "AUTO")  { enterAuto(); Serial.println("AUTO: tracking rudder sensor"); return; }

  if (c == "RAW") {
    Serial.printf("AIN0 %.5f V | AIN1 %.5f V | AIN2 %.5f V | AIN3 %.5f V\n",
                  vAngleRaw, vFloatRaw, vGndRaw, vVddRaw);
    return;
  }

  if (c == "MON" && n >= 2) {
    if (t[1] == "ON") monitorOn = true;
    else if (t[1] == "OFF") monitorOn = false;
    else { int ms = t[1].toInt(); if (ms >= 100) { monitorMs = ms; monitorOn = true; } }
    Serial.printf("Monitor %s, every %lu ms\n", monitorOn ? "ON" : "OFF", (unsigned long)monitorMs);
    return;
  }

  if (c == "RATIO" && n >= 2) {
    cfg.ratiometric = (t[1] == "ON" || t[1] == "1") ? 1 : 0;
    Serial.printf("OK ratiometric correction %s\n", cfg.ratiometric ? "ON" : "OFF");
    autoSave();
    return;
  }

  if (c == "SAVE") { autoSave(); return; }
  if (c == "LOAD") {
    Serial.println(loadConfig() ? "OK loaded from flash" : "No valid settings in flash - unchanged");
    return;
  }
  if (c == "DEFAULTS") {
    String what = (n >= 2) ? t[1] : String("");
    if (what == "ANGLE")      { setDefaultAngle();  Serial.println("OK default rudder calibration"); }
    else if (what == "LEVEL" || what == "LEVELS") { setDefaultLevels(); oilLevel = -1; Serial.println("OK default level table"); }
    else if (what == "ALL")   { setDefaults(); oilLevel = -1; Serial.println("OK all settings = factory defaults"); }
    else { Serial.println("Use: DEFAULTS ANGLE | DEFAULTS LEVEL | DEFAULTS ALL"); return; }
    enterAuto();
    autoSave();
    return;
  }

  Serial.printf("Unknown command '%s' - type HELP\n", line.c_str());
}

static void pollSerial() {
  static String buf;
  while (Serial.available()) {
    char ch = (char)Serial.read();
    if (ch == '\n' || ch == '\r') {
      if (buf.length()) { Serial.printf("> %s\n", buf.c_str()); handleCommand(buf); }
      buf = "";
    } else if (buf.length() < 96) {
      buf += ch;
    }
  }
}

// ============================================================================
//  SWEEP TEST
// ============================================================================
static void runSweep() {
  if (mode != MODE_SWEEP || !motorHomed) return;
  bool arrived = (motorPos == motorTarget);
  switch (sweepStage) {
    case 0: motorTarget = 0;              sweepStage = 1; break;
    case 1: if (arrived) { motorTarget = MOTOR_MAX_STEP; sweepStage = 2; } break;
    case 2: if (arrived) { motorTarget = degToStep(cfg.meterCentreDeg); sweepStage = 3; } break;
    case 3: if (arrived) { Serial.println("SWEEP done - AUTO"); enterAuto(); } break;
  }
}

// ============================================================================
//  SETUP / LOOP
// ============================================================================
void setup() {
  Serial.begin(115200);
  delay(300);

  Serial.println();
  Serial.println("Rudder Angle + Hydraulic Oil Level Indicator  (ESP32-C3 / ADS1115 / MR1108)");

  if (loadConfig()) {
    Serial.println("Calibration loaded from flash.");
  } else {
    setDefaults();
    Serial.println("No calibration in flash - using built-in defaults.");
  }

  motorBegin();
  motorTarget = degToStep(cfg.meterCentreDeg);
  motorHome();                          // runs in the background (~1.5 s)
  Serial.println("Homing needle...");

  Wire.begin(PIN_I2C_SDA, PIN_I2C_SCL);
  Wire.setClock(400000);
  if (!adsPresent()) {
    adsFault = true;
    Serial.println("!! ADS1115 not found at 0x48 - check wiring");
  } else {
    Serial.println("ADS1115 found.");
  }
  Serial.println("Type HELP for commands.");
}

void loop() {
  static uint32_t lastMon = 0, lastRetry = 0;

  pollSerial();

  if (!adsFault) {
    if (readAllChannels()) {
      adsErrCnt = 0;
      processSample();
    } else if (++adsErrCnt >= 5) {
      adsFault = true;
      Serial.println("!! ADS1115 communication lost - needle held at last position");
    }
  } else if (millis() - lastRetry > 1000) {
    lastRetry = millis();
    if (adsPresent()) {
      adsFault = false;
      adsErrCnt = 0;
      firstSample = true;
      Serial.println("-- ADS1115 communication restored");
    }
    delay(10);
  } else {
    delay(10);
  }

  runSweep();

  if (monitorOn && millis() - lastMon >= monitorMs) {
    lastMon = millis();
    printStatusLine();
  }
}
