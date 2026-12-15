void setup() {
  Serial.begin(115200);
}

void loop() {
  int emgValue = analogRead(A0);

  Serial.print("EMG:");
  Serial.println(emgValue);

  delay(10);
}
