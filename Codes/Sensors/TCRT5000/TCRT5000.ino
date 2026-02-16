// --- 7 TCRT5000 Analog Sensor Reading Example ---

// Define analog pins for the 7 sensors
const int SENSOR_PINS[7] = {3,5,6,7,8,9,10};

void setup() {
  Serial.begin(115200);
  Serial.println("TCRT5000 7-sensor analog reading started...");
}

void loop() {
  // Read and print all sensor values
  for (int i = 0; i < 7; i++) {
    int sensorValue = analogRead(SENSOR_PINS[i]); // Read analog value (0–1023)
    Serial.print("S");
    Serial.print(i + 1);
    Serial.print(": ");
    Serial.print(sensorValue);
    Serial.print("\t"); // Tab space for readability
  }
  
  Serial.println(); // New line after each full reading
  delay(100);       // Small delay for readability
}
