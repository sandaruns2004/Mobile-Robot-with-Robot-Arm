void pickBall(){
  Serial.print("Picking Ball");
}

void storeRedBox(){
  Serial.print("storeRedBox");
}

void storeBlueBox(){
  Serial.print("storeBlueBox");
}

void dropBox(){
  Serial.print("dropBox");
}

void pickBox(){
  Serial.print("pickBox");
}

// void Box1pick(){
//   for (int pos = 90; pos >= 25; pos--) {
//     writeServo(3,pos);
//     delay(15);
//   }
//   delay(500);
//   for (int pos = 10; pos <= 90; pos++) {
//     Graber.write(pos);
//     delay(15);
//   }
//   delay(500);
//   for (int pos = 25; pos <= 120; pos++) {
//     FirstArm.write(pos);
//     delay(15);
//   }
//   delay(500);
//   for (int pos = 2; pos <= 135; pos++) {
//     Base.write(pos);
//     delay(15);
//   }
//   delay(500);
//   for (int pos = 90; pos >= 10; pos--) {
//     Graber.write(pos);
//     delay(15);
//   }
//   delay(500);
//   for (int pos = 165; pos >= 90; pos--) {
//     SecondArm.write(pos);
//     delay(15);
//   }
//   delay(500);
//   for (int pos = 135; pos >= 2; pos--) {
//     Base.write(pos);
//     delay(15);
//   }
//   delay(500);
//   for (int pos = 90; pos <= 165; pos++) {
//     SecondArm.write(pos);
//     delay(15);
//   }
//   delay(500);
//   for (int pos = 120; pos >= 90; pos--) {
//     FirstArm.write(pos);
//     delay(15);
//   }
// }
