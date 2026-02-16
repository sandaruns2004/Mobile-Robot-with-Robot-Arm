// Define sensor pins
int sensors[5] = {6,7,8,9,10};
int readings[5];

void setup() {
  Serial.begin(9600);
  for (int i = 0; i < 5; i++) {
    pinMode(sensors[i], INPUT);
  }
}

void loop() {
  for (int i = 0; i < 5; i++) {
    readings[i] = digitalRead(sensors[i]);
    Serial.print(readings[i]);
    Serial.print(" ");
  }
  Serial.println();
  delay(200);
}
