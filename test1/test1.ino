#include <Arduino.h>

// ========== CONFIGURATION ==========
#define NUM_SENSORS 8

// QTR Sensor pins (your mapping from the diagram)
const uint8_t sensorPins[NUM_SENSORS] = {32, 33, 34, 35, 36, 39, 25, 26};

// Calibration storage
uint16_t sensorValues[NUM_SENSORS];
uint16_t sensorMin[NUM_SENSORS];
uint16_t sensorMax[NUM_SENSORS];

// ========== SETUP ==========
void setup() {
  Serial.begin(115200);
  Serial.println("\n=== QTR Calibration Test ===");
  Serial.println("Move the sensor array over the line (black and white) for ~10 seconds...");
  Serial.println("Calibration running...\n");

  // Initialize min/max
  for (int i = 0; i < NUM_SENSORS; i++) {
    sensorMin[i] = 4095;  // ADC max for ESP32
    sensorMax[i] = 0;
  }

  // Calibration loop (10 seconds)
  unsigned long startTime = millis();
  while (millis() - startTime < 10000) { // 10 seconds total
    for (int i = 0; i < NUM_SENSORS; i++) {
      uint16_t val = analogRead(sensorPins[i]);
      if (val < sensorMin[i]) sensorMin[i] = val;
      if (val > sensorMax[i]) sensorMax[i] = val;
    }
    delay(10);
  }

  // Print calibration results
  Serial.println("\n=== Calibration Complete ===");
  for (int i = 0; i < NUM_SENSORS; i++) {
    Serial.printf("Sensor %d: min=%4d, max=%4d\n", i + 1, sensorMin[i], sensorMax[i]);
  }

  Serial.println("\nNow reading normalized values (0–1000).");
  Serial.println("Place the array over the line to verify readings...");
  delay(2000);
}

// ========== MAIN LOOP ==========
void loop() {
  // Read normalized sensor values
  for (int i = 0; i < NUM_SENSORS; i++) {
    uint16_t raw = analogRead(sensorPins[i]);
    uint16_t norm = map(raw, sensorMin[i], sensorMax[i], 0, 1000);
    norm = constrain(norm, 0, 1000);

    Serial.printf("%4d\t", norm);
  }
  Serial.println();
  delay(100);
}
