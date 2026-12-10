// Cockpit Hub - final firmware 1.1 (1.0 plus INA219 current gain correction)
// Marine Cockpit Control and Monitoring Panel: ESP32 Bench Prototype
//
// What it does:
//   - reads 4 switches (SW1 Nav, SW2 Anchor, SW3 Motor rocker switches, SW4 Horn push button)
//   - drives 4 relays (Nav light, Anchor light, bilge pump motor, horn)
//   - turns the anchor light on by itself when the light sensor says night (mode AUTO)
//   - measures, for every load that switches on: latency from the switch edge to the current rise,
//     start-up peak, steady current, bus-voltage sag, and whether the current really rose (OK or NORISE)
//   - reads temperature (DS18B20), light (LDR module), fuel knob, bus voltage and total current (INA219)
//   - prints one JSON line per message at 115200 baud (format: data_dictionary.md)
//
// Libraries (Tools > Manage Libraries): Adafruit INA219 (with Adafruit BusIO), OneWire, DallasTemperature.

#include <Wire.h>
#include <Adafruit_INA219.h>
#include <OneWire.h>
#include <DallasTemperature.h>

// ============================================================================
// CALIBRATION CONSTANTS (printed by calibration.ino on 8 Dec 2026)
// ============================================================================
const int   FUEL_EMPTY_RAW  = 0;
const int   FUEL_FULL_RAW   = 4095;
const int   LDR_DARK_RAW    = 3202;      // this sensor reads HIGHER in the dark
const int   LDR_BRIGHT_RAW  = 0;
const int   LDR_NIGHT_BELOW = 1921;      // when this is larger than LDR_DAY_ABOVE the sensor is inverted:
const int   LDR_DAY_ABOVE   = 1281;      //   night = raw above 1921, day = raw below 1281
const float CUR_OFFSET_MA   = -0.08;
const float CUR_GAIN        = 0.8900;    // INA219 read about 12 % high against a multimeter-derived reference
                                         //   (3 points, 16 to 31 mA, 9 Dec 2026): see ina219_calibration_record.md
const float BUS_V_OFFSET    = -0.016;

// Per-load numbers, in the order Nav, Anchor, Motor, Horn.
// MOTOR (3rd value): the small 3 V motor with a tiny tape flag on the shaft, measured with motor_test.ino
//   on 8 Dec 2026: about 195 mA steady, start-up peak about 0.8 A. A bigger flag or propeller draws much more.
//   If the motor or its load changes, rerun motor_test.ino and set LOAD_STEADY_MA[2] to its steady current
//   and LOAD_RISE_MA[2] to about half of that.
//   Values below are in corrected mA (the earlier raw values multiplied by CUR_GAIN), so the physical thresholds are unchanged.
const float LOAD_STEADY_MA[4] = {18.6, 7.2, 180.0, 23.0};
const float LOAD_RISE_MA[4]   = {9.3, 3.6, 90.0, 11.5};

// ============================================================================
// PINS AND TIMING
// ============================================================================
const int SW_PIN[4]   = {13, 14, 27, 26};        // closed to GND = ON (INPUT_PULLUP)
const int RLY_PIN[4]  = {19, 18, 17, 16};        // relay inputs IN1..IN4 (module is active-LOW)
const int LDR_PIN     = 34;
const int FUEL_PIN    = 35;
const int ONEWIRE_PIN = 32;

const char*    FW_VERSION       = "1.1";
const uint32_t DEBOUNCE_US      = 5000;          // a switch must be stable this long
const uint32_t PEAK_WINDOW_US   = 150000;        // start-up peak and voltage sag measured in this window
const uint32_t STEADY_START_MS[4] = {600, 600, 1200, 600};   // when to start averaging the steady current
const uint32_t STEADY_LEN_MS    = 200;
const uint32_t TEL_PERIOD_MS    = 500;

// ============================================================================
// STATE
// ============================================================================
Adafruit_INA219    ina219;
OneWire            oneWire(ONEWIRE_PIN);
DallasTemperature  tempSensor(&oneWire);

bool rly[4] = {false, false, false, false};

// switches
bool     swStable[4], swRaw[4], swPending[4], swChanged[4];
uint32_t swFirstUs[4], swLastUs[4];
int      swEdges[4];
uint32_t evtEdgeUs[4];
int      evtBounces[4];
float    evtBounceMs[4];

// analog values and smoothed INA219 values
float curEmaMa = 0, busEmaV = 5.0;
int   ldrRaw = 0, fuelRaw = 0;
float fuelPct = 0;
bool  night = false;

// temperature
bool     tempValid = false, tempPending = false;
float    tempC = 0;
uint32_t tempReqMs = 0;

// counters and timers
uint32_t telN = 0, evtSeq = 0;
uint32_t lastIdleMs = 0, lastAnalogMs = 0, lastTelMs = 0;

// one measurement can run at a time: the window after a load switches ON
struct Meas {
  bool        active = false;
  int         ch = 0;
  const char* src = "SW";
  bool        hasBounce = false;
  int         bounces = 0;
  float       bounceMs = 0;
  uint32_t    edgeUs = 0, startUs = 0, riseUs = 0;
  float       baseMa = 0, busBefore = 0, minBus = 0, peakMa = 0, steadySum = 0, earlySum = 0, lastMa = 0;
  int         steadyN = 0, earlyN = 0, riseCount = 0;
  bool        risen = false;
};
Meas meas;

// ============================================================================
// JSON LINE BUILDERS (every line stays under 256 bytes)
// ============================================================================
void jsonBegin(char* b, size_t cap, const char* type) {
  snprintf(b, cap, "{\"t\":\"%s\",", type);
}
void jsonUInt(char* b, size_t cap, const char* key, unsigned long v) {
  size_t n = strlen(b);
  if (n >= cap) return;
  snprintf(b + n, cap - n, "\"%s\":%lu,", key, v);
}
void jsonStr(char* b, size_t cap, const char* key, const char* v) {
  size_t n = strlen(b);
  if (n >= cap) return;
  snprintf(b + n, cap - n, "\"%s\":\"%s\",", key, v);
}
void jsonF(char* b, size_t cap, const char* key, bool valid, float v, int dec) {
  size_t n = strlen(b);
  if (n >= cap) return;
  if (valid) snprintf(b + n, cap - n, "\"%s\":%.*f,", key, dec, v);
  else       snprintf(b + n, cap - n, "\"%s\":null,", key);
}
void jsonEnd(char* b, size_t cap) {
  size_t n = strlen(b);
  if (n > 0 && b[n - 1] == ',') b[n - 1] = '}';
  else if (n + 1 < cap) { b[n] = '}'; b[n + 1] = 0; }
  Serial.println(b);
}

void emitEvt(int ch, bool on, const char* src, bool hasBounce, int bounces, float bounceMs,
             uint32_t edgeUs, bool hasLat, float latMs, bool hasMeas, float baseA, float inrushA,
             float steadyA, float busV, float sagV, const char* res) {
  char b[256];
  jsonBegin(b, sizeof b, "evt");
  jsonUInt(b, sizeof b, "seq", ++evtSeq);
  jsonUInt(b, sizeof b, "us", edgeUs);
  jsonUInt(b, sizeof b, "ch", ch + 1);
  jsonUInt(b, sizeof b, "state", on ? 1 : 0);
  jsonStr(b, sizeof b, "src", src);
  if (hasBounce) jsonUInt(b, sizeof b, "bounces", bounces);
  else           jsonF(b, sizeof b, "bounces", false, 0, 0);
  jsonF(b, sizeof b, "bounce_ms", hasBounce, bounceMs, 2);
  jsonF(b, sizeof b, "lat_ms", hasLat, latMs, 2);
  jsonF(b, sizeof b, "base_a", hasMeas, baseA, 4);
  jsonF(b, sizeof b, "inrush_a", hasMeas, inrushA, 4);
  jsonF(b, sizeof b, "steady_a", hasMeas, steadyA, 4);
  jsonF(b, sizeof b, "bus_v", hasMeas, busV, 3);
  jsonF(b, sizeof b, "sag_v", hasMeas, sagV, 3);
  jsonStr(b, sizeof b, "res", res);
  jsonEnd(b, sizeof b);
}

void sendTelemetry() {
  char b[256];
  jsonBegin(b, sizeof b, "tel");
  jsonUInt(b, sizeof b, "n", ++telN);
  jsonUInt(b, sizeof b, "ms", millis());
  jsonF(b, sizeof b, "bus_v", true, busEmaV, 3);
  jsonF(b, sizeof b, "cur_a", true, curEmaMa / 1000.0f, 4);
  jsonF(b, sizeof b, "temp_c", tempValid, tempC, 2);
  jsonUInt(b, sizeof b, "ldr", ldrRaw);
  jsonUInt(b, sizeof b, "night", night ? 1 : 0);
  jsonUInt(b, sizeof b, "fuel_raw", fuelRaw);
  jsonF(b, sizeof b, "fuel_pct", true, fuelPct, 1);
  size_t n = strlen(b);
  snprintf(b + n, sizeof b - n, "\"sw\":[%d,%d,%d,%d],\"rly\":[%d,%d,%d,%d],",
           swStable[0], swStable[1], swStable[2], swStable[3], rly[0], rly[1], rly[2], rly[3]);
  jsonStr(b, sizeof b, "mode", (night && !swStable[1]) ? "AUTO" : "MAN");
  jsonEnd(b, sizeof b);
}

// ============================================================================
// SENSOR READS
// ============================================================================
float sampleCurrentMa() {
  float c = (ina219.getCurrent_mA() - CUR_OFFSET_MA) * CUR_GAIN;
  curEmaMa += 0.3f * (c - curEmaMa);
  return c;
}
float sampleBusV() {
  float v = ina219.getBusVoltage_V() + BUS_V_OFFSET;
  busEmaV += 0.3f * (v - busEmaV);
  return v;
}

int readAvg(int pin) {
  long s = 0;
  for (int k = 0; k < 8; k++) s += analogRead(pin);
  return (int)(s / 8);
}

void updateAnalog() {
  ldrRaw = readAvg(LDR_PIN);
  fuelRaw = readAvg(FUEL_PIN);
  float span = (float)(FUEL_FULL_RAW - FUEL_EMPTY_RAW);
  fuelPct = (span != 0) ? (fuelRaw - FUEL_EMPTY_RAW) * 100.0f / span : 0;
  if (fuelPct < 0) fuelPct = 0;
  if (fuelPct > 100) fuelPct = 100;

  bool inverted = LDR_NIGHT_BELOW > LDR_DAY_ABOVE;       // this sensor reads higher in the dark
  if (!night) {
    if (inverted ? (ldrRaw > LDR_NIGHT_BELOW) : (ldrRaw < LDR_NIGHT_BELOW)) night = true;
  } else {
    if (inverted ? (ldrRaw < LDR_DAY_ABOVE) : (ldrRaw > LDR_DAY_ABOVE)) night = false;
  }
}

void updateTemperature() {
  if (meas.active) return;                               // keep the loop fast while measuring
  for (int i = 0; i < 4; i++) if (swPending[i]) return;
  uint32_t now = millis();
  if (!tempPending) {
    if (now - tempReqMs >= 1000) {
      tempSensor.requestTemperatures();
      tempReqMs = now;
      tempPending = true;
    }
  } else if (now - tempReqMs >= 800) {
    float t = tempSensor.getTempCByIndex(0);
    tempValid = (t > -100.0f && t < 125.0f);             // -127 means sensor not found
    if (tempValid) tempC = t;
    tempPending = false;
  }
}

// ============================================================================
// SWITCHES (debounce, bounce counting)
// ============================================================================
void readSwitches() {
  uint32_t now = micros();
  for (int i = 0; i < 4; i++) {
    bool raw = (digitalRead(SW_PIN[i]) == LOW);
    if (raw != swRaw[i]) {
      swRaw[i] = raw;
      swLastUs[i] = now;
      if (!swPending[i]) {
        swPending[i] = true;
        swFirstUs[i] = now;
        swEdges[i] = 0;
      }
      swEdges[i]++;
    }
    if (swPending[i] && (now - swLastUs[i]) >= DEBOUNCE_US) {
      swPending[i] = false;
      if (swRaw[i] != swStable[i]) {
        swStable[i] = swRaw[i];
        evtEdgeUs[i] = swFirstUs[i];
        evtBounces[i] = (swEdges[i] > 0) ? swEdges[i] - 1 : 0;
        evtBounceMs[i] = (swLastUs[i] - swFirstUs[i]) / 1000.0f;
        swChanged[i] = true;
      }
    }
  }
}

// ============================================================================
// RELAYS AND MEASUREMENT
// ============================================================================
void setRelay(int i, bool on) {
  if (on) {                         // ON = pin driven LOW
    pinMode(RLY_PIN[i], OUTPUT);
    digitalWrite(RLY_PIN[i], LOW);
  } else {                          // OFF = pin released; the module pulls it up to 5 V
    pinMode(RLY_PIN[i], INPUT);
  }
  rly[i] = on;
}

void abortMeasurement() {
  emitEvt(meas.ch, true, meas.src, meas.hasBounce, meas.bounces, meas.bounceMs, meas.edgeUs,
          false, 0, false, 0, 0, 0, 0, 0, "ABORT");
  meas.active = false;
}

// Called when the normal window is over, or early when the same load is switched off (a short horn tap).
void finishMeasurement(bool early) {
  if (early && !meas.risen) { abortMeasurement(); return; }     // released before any current rise was seen
  float avgMa;
  if (meas.steadyN > 0)     avgMa = meas.steadySum / meas.steadyN;
  else if (meas.earlyN > 0) avgMa = meas.earlySum / meas.earlyN;
  else                      avgMa = meas.lastMa;
  float steadyMa = avgMa - meas.baseMa;
  float inrushMa = meas.peakMa - meas.baseMa;
  float sag = meas.busBefore - meas.minBus;
  if (sag < 0) sag = 0;
  float latMs = meas.risen ? (meas.riseUs - meas.edgeUs) / 1000.0f : 0;
  emitEvt(meas.ch, true, meas.src, meas.hasBounce, meas.bounces, meas.bounceMs, meas.edgeUs,
          meas.risen, latMs, true, meas.baseMa / 1000.0f, inrushMa / 1000.0f, steadyMa / 1000.0f,
          meas.busBefore, sag, meas.risen ? "OK" : "NORISE");
  meas.active = false;
}

void updateMeasurement() {
  if (!meas.active) return;
  uint32_t now = micros();
  float c = sampleCurrentMa();
  float v = sampleBusV();
  uint32_t dt = now - meas.startUs;
  meas.lastMa = c;

  if (dt < PEAK_WINDOW_US) {
    if (c > meas.peakMa) meas.peakMa = c;
    if (v < meas.minBus) meas.minBus = v;
  }
  if (!meas.risen) {                                      // two samples in a row above the threshold
    if (c - meas.baseMa >= LOAD_RISE_MA[meas.ch]) {
      if (meas.riseCount == 0) meas.riseUs = now;
      if (++meas.riseCount >= 2) meas.risen = true;
    } else {
      meas.riseCount = 0;
    }
  }
  if (meas.risen && (now - meas.riseUs) >= 60000UL) { meas.earlySum += c; meas.earlyN++; }   // used if the load is switched off early
  uint32_t s0 = STEADY_START_MS[meas.ch] * 1000UL;
  uint32_t s1 = s0 + STEADY_LEN_MS * 1000UL;
  if (dt >= s0 && dt < s1) { meas.steadySum += c; meas.steadyN++; }
  if (dt >= s1) finishMeasurement(false);
}

void startChange(int i, bool on, bool fromSw, uint32_t edgeUs, bool hasBounce, int bounces, float bounceMs) {
  if (meas.active) {
    if (meas.ch == i && !on) finishMeasurement(true);      // same load switched off: keep what was measured
    else                     abortMeasurement();            // another load changed: this measurement is spoiled
  }
  float baseMa = curEmaMa;
  float busBefore = busEmaV;
  const char* src = (fromSw || i != 1) ? "SW" : "AUTO";   // only the anchor light changes by itself
  setRelay(i, on);
  uint32_t startUs = micros();
  if (!on) {                                              // OFF events are not measured
    emitEvt(i, false, src, hasBounce, bounces, bounceMs, edgeUs, false, 0, false, 0, 0, 0, 0, 0, "OK");
    return;
  }
  meas = Meas();
  meas.active = true;
  meas.ch = i;
  meas.src = src;
  meas.hasBounce = hasBounce;
  meas.bounces = bounces;
  meas.bounceMs = bounceMs;
  meas.edgeUs = edgeUs;
  meas.startUs = startUs;
  meas.baseMa = baseMa;
  meas.busBefore = busBefore;
  meas.minBus = busBefore;
  meas.peakMa = baseMa;
}

// Compare what the relays should be doing with what they are doing, and act on the difference.
void reconcile() {
  bool want[4] = {swStable[0], (bool)(swStable[1] || night), swStable[2], swStable[3]};
  for (int i = 0; i < 4; i++) {
    if (want[i] != rly[i]) {
      bool fromSw = swChanged[i];
      if (fromSw) startChange(i, want[i], true, evtEdgeUs[i], true, evtBounces[i], evtBounceMs[i]);
      else        startChange(i, want[i], false, micros(), false, 0, 0);
    }
    swChanged[i] = false;
  }
}

// ============================================================================
// SETUP AND LOOP
// ============================================================================
void setup() {
  Serial.setTxBufferSize(2048);          // so printing never stalls the measurement
  Serial.begin(115200);
  for (int i = 0; i < 4; i++) {
    pinMode(RLY_PIN[i], INPUT);          // relays off
    pinMode(SW_PIN[i], INPUT_PULLUP);
  }
  delay(1000);

  Wire.begin(21, 22);
  tempSensor.begin();
  tempSensor.setWaitForConversion(false);

  Serial.println();
  {
    char b[96];
    jsonBegin(b, sizeof b, "boot");
    jsonStr(b, sizeof b, "fw", FW_VERSION);
    jsonUInt(b, sizeof b, "ms", millis());
    jsonEnd(b, sizeof b);
  }

  while (!ina219.begin()) {              // keep trying until the INA219 answers
    Serial.println("{\"t\":\"sys\",\"msg\":\"INA219 not found, retrying\"}");
    delay(1000);
  }
  Wire.setClock(400000);
  ina219.setCalibration_32V_2A();

  for (int i = 0; i < 4; i++) {
    swRaw[i] = swStable[i] = (digitalRead(SW_PIN[i]) == LOW);
    swPending[i] = swChanged[i] = false;
  }
  updateAnalog();                        // sets ldrRaw, fuel, and night with hysteresis
  int mid = (LDR_DARK_RAW + LDR_BRIGHT_RAW) / 2;
  night = (LDR_DARK_RAW > LDR_BRIGHT_RAW) ? (ldrRaw > mid) : (ldrRaw < mid);
  for (int k = 0; k < 20; k++) { sampleCurrentMa(); sampleBusV(); delay(5); }
}

void loop() {
  readSwitches();
  reconcile();
  updateMeasurement();

  uint32_t ms = millis();
  if (!meas.active && ms - lastIdleMs >= 20) {
    lastIdleMs = ms;
    sampleCurrentMa();
    sampleBusV();
  }
  if (ms - lastAnalogMs >= 100) {
    lastAnalogMs = ms;
    updateAnalog();
    reconcile();
  }
  bool quiet = !(meas.active && (micros() - meas.startUs) < 200000UL);   // not during the key part of a measurement
  if (ms - lastTelMs >= TEL_PERIOD_MS && quiet) {
    lastTelMs = ms;
    sendTelemetry();
  }
  updateTemperature();
}
