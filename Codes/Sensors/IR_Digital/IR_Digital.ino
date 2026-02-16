#define IR_PIN 2   // connect OUT pin to D2 (Arduino) or GPIO 2 (ESP32)

void setup() {
  Serial.begin(9600);
  pinMode(IR_PIN, INPUT);
}

void loop() {
  int irValue = digitalRead(IR_PIN);
  
  if (irValue == LOW) {
    Serial.println("Object detected (IR reflection)");
  } else {
    Serial.println("No object");
  }
  
  delay(500);
}
