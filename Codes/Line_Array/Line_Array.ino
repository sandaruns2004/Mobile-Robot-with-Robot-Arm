const int lineSensorPins[7] = {1, 2, 3, 4, 5, 6, 7};

void setup() {
  Serial.begin(115200);
}

void loop() {
  for (int i = 0; i < 7; i++) {
    int val = analogRead(lineSensorPins[i]);
    Serial.print("Sensor "); Serial.print(i); Serial.print(": "); Serial.print(val);
  }
  Serial.println();
  delay(200);
}
