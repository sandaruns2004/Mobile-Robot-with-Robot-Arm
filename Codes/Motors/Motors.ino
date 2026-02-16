// Motor Test
const int motorAIN1 = 15;
const int motorAIN2 = 16;
const int motorPWMA  = 17;
const int motorBIN1 = 18;
const int motorBIN2 = 19;
const int motorPWMB  = 20;

void setup() {
  Serial.begin(115200);
  pinMode(motorAIN1, OUTPUT);
  pinMode(motorAIN2, OUTPUT);
  pinMode(motorPWMA, OUTPUT);
  pinMode(motorBIN1, OUTPUT);
  pinMode(motorBIN2, OUTPUT);
  pinMode(motorPWMB, OUTPUT);
}

void loop() {
  // Forward
  Serial.println("OK");
  digitalWrite(motorAIN1, HIGH);
  digitalWrite(motorAIN2, LOW);
  analogWrite(motorPWMA, 200);

  digitalWrite(motorBIN1, HIGH);
  digitalWrite(motorBIN2, LOW);
  analogWrite(motorPWMB, 200);

  delay(2000);

  // Backward
  digitalWrite(motorAIN1, LOW);
  digitalWrite(motorAIN2, HIGH);
  digitalWrite(motorBIN1, LOW);
  digitalWrite(motorBIN2, HIGH);

  delay(2000);

  // Stop
  digitalWrite(motorAIN1, LOW);
  digitalWrite(motorAIN2, LOW);
  digitalWrite(motorBIN1, LOW);
  digitalWrite(motorBIN2, LOW);

  delay(1000);
}
