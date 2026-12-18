/*
  EMG mouse - LEFT / RIGHT only (2 channels) - Arduino Leonardo
  MPHY0010 Scenario 4 "Regaining Control"

  A3 = LEFT   A4 = RIGHT      (same pins as the 5-channel sketch; change PINS[] to move them)
  Each input is the smoothed EMG envelope from one v0.4 channel (0-5 V, rest ~5-10 counts).
  No clicking and no up/down: a contraction moves the cursor sideways only, faster the harder you contract.

  Calibration detects each channel's direction: normally the reading RISES on a contraction (EMG).
  If it FALLS (mains hum reduced by the contraction) that channel runs inverted, with a warning.

  Pin 2 -> GND enables the mouse. Open = the sketch runs and plots but never moves the cursor.
  Serial 115200: 'c' = recalibrate, 'p' = print thresholds, 'g' = pause/resume the graph.
*/

#include <Mouse.h>

// ===================== STAGE 1: SETTINGS =====================
const uint8_t NUM_CH = 2;
enum { CH_LEFT = 0, CH_RIGHT };
const uint8_t     PINS[NUM_CH]  = { A3, A4 };
const char* const NAMES[NUM_CH] = { "LEFT", "RIGHT" };

const uint8_t ENABLE_PIN = 2;
const uint8_t LED_PIN    = LED_BUILTIN;

const unsigned long SAMPLE_US     = 5000;  // read both channels every 5 ms (200 Hz)
const uint8_t       MOVE_EVERY    = 2;     // move the cursor every 2nd sample (100 Hz)
const unsigned long DEBOUNCE_MS   = 30;
const float ON_FRAC  = 0.40;
const float OFF_FRAC = 0.20;
const int   MIN_ON_ABOVE_REST_NOISE = 10;  // ON at least this far above the rest noise ceiling
const float REST_NOISE_SD = 3.0;           // rest noise ceiling = rest mean + 3 standard deviations
const float MAX_ON_FRAC   = 0.70;          // ON above 70 % of span = rest too noisy -> reject
const int   REST_WARN     = 100;           // rest above this (0.49 V) = not relaxed / interference

const float MIN_SPEED = 1.0;      // pixels per move step just above threshold
const float MAX_SPEED = 8.0;      // pixels per move step at full contraction

const unsigned long CAL_REST_MS     = 3000;
const unsigned long CAL_CONTRACT_MS = 3000;
const unsigned long CAL_SETTLE_MS   = 700;
const int MIN_SPAN       = 40;
const int DEFAULT_REST   = 8;
const int DEFAULT_FULL   = 235;
const uint8_t PLOT_EVERY = 4;     // print every 4th sample (50 Hz)

// ===================== STAGE 2: DATA FOR EACH CHANNEL =====================
struct Channel {
  uint8_t pin;
  const char* name;
  int rest, full;           // calibration levels
  int onThr, offThr;        // hysteresis thresholds
  int raw;                  // latest reading, 0-1023
  int value;                // raw x polarity: 'higher' always means 'more contraction'
  int polarity;             // +1 = rises on contraction (EMG), -1 = falls (inverted mode)
  bool active;              // ON/OFF after hysteresis + debounce
  bool timing;              // a change is waiting for the debounce time
  unsigned long timerStart;
};

Channel ch[NUM_CH];

float accX = 0;
unsigned long nextSampleUs = 0;
uint8_t sampleCount = 0;

// ===================== STAGE 3: READING THE INPUTS =====================
int readPin(uint8_t pin) {
  analogRead(pin);                          // throw-away read: lets the ADC settle after switching pin
  return (analogRead(pin) + analogRead(pin)) / 2;
}

void readAll() {
  for (uint8_t i = 0; i < NUM_CH; i++) {
    ch[i].raw = readPin(ch[i].pin);
    ch[i].value = ch[i].polarity * ch[i].raw;
  }
}

bool mouseEnabled() {
  return digitalRead(ENABLE_PIN) == LOW;
}

// ===================== STAGE 4: CALIBRATION =====================
// Returns false if ON would be too close to the full level to be reachable.
bool computeThresholds(int rest, int full, int restNoise, int &on, int &off) {
  int span = full - rest;
  on  = rest + (int)(ON_FRAC  * span + 0.5);
  off = rest + (int)(OFF_FRAC * span + 0.5);
  if (on < restNoise + MIN_ON_ABOVE_REST_NOISE) on = restNoise + MIN_ON_ABOVE_REST_NOISE;
  if (off >= on)  off = on - 5;
  if (off <= rest) off = rest + 1;
  return on <= rest + (int)(MAX_ON_FRAC * span);
}

// Average and standard deviation of each channel's raw reading.
void measureAll(unsigned long durationMs, unsigned long skipMs, int avg[], float sd[]) {
  long sum[NUM_CH] = { 0 };
  float sumSq[NUM_CH] = { 0 };
  long n = 0;
  unsigned long t0 = millis();
  while (millis() - t0 < durationMs) {
    digitalWrite(LED_PIN, ((millis() - t0) / 100) % 2);   // fast blink = measuring
    readAll();
    if (millis() - t0 >= skipMs) {
      for (uint8_t i = 0; i < NUM_CH; i++) {
        sum[i] += ch[i].raw;
        sumSq[i] += (float)ch[i].raw * ch[i].raw;
      }
      n++;
    }
    delay(5);
  }
  digitalWrite(LED_PIN, LOW);
  for (uint8_t i = 0; i < NUM_CH; i++) {
    if (n == 0) { avg[i] = 0; sd[i] = 0; continue; }
    float mean = (float)sum[i] / n;
    float var = sumSq[i] / n - mean * mean;
    avg[i] = (int)(mean + 0.5);
    sd[i] = var > 0 ? sqrt(var) : 0;
  }
}

void countdown() {
  for (int s = 3; s > 0; s--) {
    Serial.print(s); Serial.println(F("..."));
    digitalWrite(LED_PIN, HIGH); delay(150);
    digitalWrite(LED_PIN, LOW);  delay(850);
  }
}

void printThresholds() {
  for (uint8_t i = 0; i < NUM_CH; i++) {
    int p = ch[i].polarity;                       // print in real counts
    Serial.print(ch[i].name);
    Serial.print(F(": rest="));  Serial.print(p * ch[i].rest);
    Serial.print(F(" full="));   Serial.print(p * ch[i].full);
    Serial.print(F(" ON="));     Serial.print(p * ch[i].onThr);
    Serial.print(F(" OFF="));    Serial.print(p * ch[i].offThr);
    Serial.println(p > 0 ? F(" RISE") : F(" FALL (inverted)"));
  }
}

void calibrate() {
  int avg[NUM_CH], restAvg[NUM_CH];
  float sd[NUM_CH], restSd[NUM_CH];

  Serial.println(F("\n=== CALIBRATION ==="));
  Serial.println(F("RELAX both muscles and keep still."));
  countdown();
  measureAll(CAL_REST_MS, 0, restAvg, restSd);
  for (uint8_t i = 0; i < NUM_CH; i++) {
    if (restAvg[i] > REST_WARN) {
      Serial.print(F("WARNING: ")); Serial.print(ch[i].name);
      Serial.println(F(" rest is high - not relaxed, interference, or loose electrode."));
    }
  }

  for (uint8_t i = 0; i < NUM_CH; i++) {
    Serial.print(F("Contract the ")); Serial.print(ch[i].name);
    Serial.println(F(" muscle firmly and hold (relax the other)."));
    countdown();
    measureAll(CAL_CONTRACT_MS, CAL_SETTLE_MS, avg, sd);
    Serial.println(F("Relax."));

    Channel &c = ch[i];
    Serial.print(c.name);
    int pol = 0;                                         // which way did the reading move?
    if (avg[i] - restAvg[i] >= MIN_SPAN)      pol = 1;
    else if (restAvg[i] - avg[i] >= MIN_SPAN) pol = -1;

    if (pol == 0) {
      Serial.println(F(" REJECTED: contraction not clearly different from rest (power, electrodes, wiring?)"));
    } else {
      int r = pol * restAvg[i];                          // flip so a contraction is always 'up'
      int f = pol * avg[i];
      int noise = r + (int)(REST_NOISE_SD * restSd[i] + 0.5);
      int on, off;
      if (!computeThresholds(r, f, noise, on, off)) {
        Serial.println(F(" REJECTED: rest too noisy - ON would be beyond the contraction level"));
      } else {
        c.polarity = pol;
        c.rest = r;
        c.full = f;
        c.onThr = on;
        c.offThr = off;
        if (pol > 0) Serial.println(F(" OK"));
        else Serial.println(F(" OK but INVERTED: reading falls on contraction = mains hum, not EMG. Fit a reference electrode."));
      }
    }
    // a rejected channel keeps its previous (or default) thresholds; send 'c' to retry
    c.active = false;
    c.timing = false;
    delay(1000);                              // let the envelope fall before the next channel
  }
  printThresholds();
  accX = 0;
}

// ===================== STAGE 5: ON/OFF DECISION (hysteresis + debounce) =====================
void updateActive(Channel &c, unsigned long now) {
  bool want = c.active ? (c.value > c.offThr) : (c.value > c.onThr);
  // Inverted-mode safety: if the hum vanishes the reading drops far past the calibrated
  // contraction. That is not a contraction, so treat the channel as OFF.
  if (c.polarity < 0 && c.value > c.full + (c.full - c.rest)) want = false;

  if (want == c.active) {
    c.timing = false;
    return;
  }
  if (!c.timing) {
    c.timing = true;
    c.timerStart = now;
    return;
  }
  if (now - c.timerStart >= DEBOUNCE_MS) {
    c.active = want;
    c.timing = false;
  }
}

// ===================== STAGE 6: CURSOR MOVEMENT =====================
float speedOf(const Channel &c) {
  if (!c.active) return 0;
  float x = (float)(c.value - c.onThr) / (float)(c.full - c.onThr);
  x = constrain(x, 0.0, 1.0);
  return MIN_SPEED + (MAX_SPEED - MIN_SPEED) * x * x;
}

void updateMovement(unsigned long now) {
  for (uint8_t i = 0; i < NUM_CH; i++) updateActive(ch[i], now);

  float dx = speedOf(ch[CH_RIGHT]) - speedOf(ch[CH_LEFT]);   // both on = they cancel
  if (!mouseEnabled()) { accX = 0; return; }

  accX += dx;
  int mx = constrain((int)accX, -127, 127);
  accX -= mx;
  if (mx != 0) Mouse.move(mx, 0, 0);
}

// ===================== STAGE 7: SERIAL (plotter + commands) =====================
// The graph lines are paused during calibration and for GRAPH_HOLD_MS afterwards,
// so the calibration messages stay on screen. 'g' pauses/resumes it.
const unsigned long GRAPH_HOLD_MS = 15000;
bool graphOn = true;
unsigned long graphHoldUntil = 0;
bool graphAllowed() { return graphOn && (long)(millis() - graphHoldUntil) >= 0; }
void toggleGraph() {
  graphOn = !graphOn;
  Serial.println(graphOn ? F("Graph ON") : F("Graph PAUSED - send 'g' to resume"));
}
void holdGraphAfterCalibration() {
  graphHoldUntil = millis() + GRAPH_HOLD_MS;
  Serial.println(F("------------------------------------------------"));
  Serial.println(F("Graph resumes in 15 s.  'g' = pause/resume graph, 'c' = recalibrate, 'p' = thresholds"));
  Serial.println(F("------------------------------------------------"));
}

void plot() {
  Serial.print(F("MIN:0,MAX:1023,"));   // constant lines pin the plotter's auto-scale to 0-1023
  Serial.print(F("LEFT:"));  Serial.print(ch[CH_LEFT].raw);
  Serial.print(F(",RIGHT:")); Serial.println(ch[CH_RIGHT].raw);
}

void handleSerial() {
  while (Serial.available()) {
    char k = Serial.read();
    if (k == 'c' || k == 'C') { calibrate(); holdGraphAfterCalibration(); nextSampleUs = micros(); }
    else if (k == 'p' || k == 'P') printThresholds();
    else if (k == 'g' || k == 'G') toggleGraph();
  }
}

// ===================== STAGE 8: SETUP AND MAIN LOOP =====================
void setup() {
  pinMode(ENABLE_PIN, INPUT_PULLUP);
  pinMode(LED_PIN, OUTPUT);
  Serial.begin(115200);
  unsigned long t0 = millis();
  while (!Serial && millis() - t0 < 3000) { }

  for (uint8_t i = 0; i < NUM_CH; i++) {
    ch[i].pin = PINS[i];
    ch[i].name = NAMES[i];
    ch[i].rest = DEFAULT_REST;
    ch[i].full = DEFAULT_FULL;
    ch[i].polarity = 1;
    computeThresholds(DEFAULT_REST, DEFAULT_FULL, DEFAULT_REST, ch[i].onThr, ch[i].offThr);
    ch[i].active = false;
    ch[i].timing = false;
  }

  Mouse.begin();
  calibrate();
  holdGraphAfterCalibration();
  nextSampleUs = micros();
}

void loop() {
  handleSerial();

  if ((long)(micros() - nextSampleUs) < 0) return;
  nextSampleUs += SAMPLE_US;

  unsigned long now = millis();
  readAll();

  sampleCount++;
  if (sampleCount % MOVE_EVERY == 0) updateMovement(now);
  if (sampleCount % PLOT_EVERY == 0 && graphAllowed()) plot();

  digitalWrite(LED_PIN, ch[CH_LEFT].active || ch[CH_RIGHT].active);
}
