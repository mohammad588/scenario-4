#include <Mouse.h>

// Connections
const byte EMG_PIN = A0;
const byte ENABLE_PIN = 2;

// Replace <A> and <B> with measured values
const int A = <A>;
const int B = <B>;

// Sample every 10 ms = 100 Hz
const unsigned long SAMPLE_INTERVAL = 10;

unsigned long lastSampleTime = 0;

bool readyForClick = false;
bool contractionActive = false;

void setup() {
  pinMode(ENABLE_PIN, INPUT_PULLUP);

  Serial.begin(115200);
  Mouse.begin();
}

void loop() {
  unsigned long currentTime = millis();

  // Read A0
  if (currentTime - lastSampleTime < SAMPLE_INTERVAL) {
    return;
  }

  lastSampleTime = currentTime;

  int emgValue = analogRead(EMG_PIN);

  Serial.print("EMG:");
  Serial.println(emgValue);

  // D2 is not connected to GND: mouse disabled
  bool mouseEnabled = digitalRead(ENABLE_PIN) == LOW;

  if (!mouseEnabled) {
    readyForClick = false;
    contractionActive = false;
    return;
  }

  // After enabling, first confirm that the muscle is relaxed
  if (!readyForClick) {
    if (emgValue <= B) {
      readyForClick = true;
    }

    return;
  }

  // New contraction: send one left click
  if (!contractionActive && emgValue >= A) {
    Mouse.press(MOUSE_LEFT);
    delay(25);
    Mouse.release(MOUSE_LEFT);

    contractionActive = true;
    Serial.println("CLICK SENT");
  }

  // Muscle relaxed: prepare for the next click
  if (contractionActive && emgValue <= B) {
    contractionActive = false;
    Serial.println("READY FOR NEXT CLICK");
  }
}
