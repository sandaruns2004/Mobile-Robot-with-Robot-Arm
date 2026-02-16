#include <Servo.h>

Servo SecondArm;
Servo Griper;
Servo FirstArm;

void setup() {
  SecondArm.attach(9);
  Griper.attach(6);
  FirstArm.attach(5);


}

void loop() {
  for (int pos = 0; pos <= 90; pos++) {
    FirstArm.write(pos);
    delay(15);
  }
  delay(1000);
  for (int pos = 90; pos >= 0; pos--) {
    FirstArm.write(pos);
    delay(15);
  }
  delay(1000);
  for (int pos = 90; pos >= 45; pos--) {
    SecondArm.write(pos);
    delay(15);
  }
  delay(1000);
  for (int pos = 45; pos <= 90; pos++) {
    SecondArm.write(pos);
    delay(15);
  }
  delay(1000);
}
