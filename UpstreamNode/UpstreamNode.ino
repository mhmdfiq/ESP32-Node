
#include <SPI.h>
#include <LoRa.h>
#include <Preferences.h>
#include <math.h>
#include <ctype.h>
#include <stdio.h>
#include <string.h>

// Ultrasonic sensor pins
const int TRIG_PIN = 27;
const int ECHO_PIN = 33;

// LoRa pins
const int LORA_SS   = 5;
const int LORA_RST  = 14;
const int LORA_DIO0 = 26;

// IMPORTANT:
// Replace this example with your measured reference distance.
// Measure from the sensor probe face to your zero-water-level point.
const float DEFAULT_REFERENCE_DISTANCE_CM = 37.2f;
float referenceDistanceCm = DEFAULT_REFERENCE_DISTANCE_CM;
Preferences preferences;

// Measurement settings
const unsigned long ECHO_TIMEOUT_US = 30000;
const unsigned long SEND_INTERVAL_MS = 2000;
const unsigned long RATE_INTERVAL_MS = 10000;

const float alpha = 0.3;

unsigned long packetNumber = 0;
unsigned long lastSendTime = 0;
unsigned long lastRateTime = 0;

float filteredDistance = -1.0;
float previousRateLevel = -1.0;
float rateOfRise = 0.0;

bool isValidRequestId(const char *requestId) {
  if (strlen(requestId) != 32) return false;
  for (size_t i = 0; i < 32; i++) {
    if (!isxdigit((unsigned char)requestId[i])) return false;
  }
  return true;
}

void sendCalibrationAcknowledgement(const char *requestId) {
  String acknowledgement =
    String("CALIBRATION_ACK,") + requestId + "," + String(referenceDistanceCm, 2);
  LoRa.beginPacket();
  LoRa.print(acknowledgement);
  LoRa.endPacket();
  Serial.println(acknowledgement);
}

void handleCalibrationCommand() {
  int packetSize = LoRa.parsePacket();
  if (!packetSize) return;

  String message;
  while (LoRa.available()) {
    message += (char)LoRa.read();
  }
  if (!message.startsWith("CALIBRATE,")) return;

  char requestId[33] = {0};
  float requestedDistanceCm = 0.0f;
  int parsed = sscanf(
    message.c_str(),
    "CALIBRATE,%32[^,],%f",
    requestId,
    &requestedDistanceCm
  );
  if (parsed != 2 || !isValidRequestId(requestId) ||
      !isfinite(requestedDistanceCm) ||
      requestedDistanceCm < 1.0f || requestedDistanceCm > 500.0f) {
    Serial.println("Rejected invalid calibration command.");
    return;
  }

  referenceDistanceCm = requestedDistanceCm;
  preferences.putFloat("reference_cm", referenceDistanceCm);
  previousRateLevel = -1.0f;
  rateOfRise = 0.0f;
  sendCalibrationAcknowledgement(requestId);
}

float readDistanceCm() {
  digitalWrite(TRIG_PIN, LOW);
  delayMicroseconds(3);

  digitalWrite(TRIG_PIN, HIGH);
  delayMicroseconds(10);

  digitalWrite(TRIG_PIN, LOW);

  unsigned long duration =
    pulseIn(ECHO_PIN, HIGH, ECHO_TIMEOUT_US);

  if (duration == 0) {
    return -1.0;
  }

  return duration * 0.0343f / 2.0f;
}


String classifyRisk(float waterLevel, float rateOfRise) {

  // High risk conditions
  if (waterLevel > 12.0 || rateOfRise > 1.5) {
    return "HIGH";
  }

  // Moderate risk conditions
  else if (waterLevel >= 8.0 || rateOfRise >= 0.5) {
    return "MODERATE";
  }

  // Normal conditions
  else {
    return "LOW";
  }
}

void setup() {
  Serial.begin(115200);
  preferences.begin("aquapredict", false);
  referenceDistanceCm = preferences.getFloat(
    "reference_cm",
    DEFAULT_REFERENCE_DISTANCE_CM
  );

  pinMode(TRIG_PIN, OUTPUT);
  pinMode(ECHO_PIN, INPUT);

  SPI.begin(18, 19, 23, LORA_SS);

  LoRa.setPins(LORA_SS, LORA_RST, LORA_DIO0);

  if (!LoRa.begin(433E6)) {
    Serial.println("LoRa initialisation failed!");
    while (true) {
      delay(1000);
    }
  }

  Serial.println("Water-level transmitter ready.");
  Serial.printf("Reference distance: %.2f cm\n", referenceDistanceCm);
}

void loop() {
  handleCalibrationCommand();

  unsigned long currentTime = millis();

  if (currentTime - lastSendTime < SEND_INTERVAL_MS) {
    return;
  }

  lastSendTime = currentTime;

  float distanceCm = readDistanceCm();

  if (distanceCm <= 0) {
    Serial.println("No valid ultrasonic reading.");
    return;
  }

  // Apply exponential moving average filter
  if (filteredDistance < 0) {
    filteredDistance = distanceCm;
  } else {
    filteredDistance =
      alpha * distanceCm +
      (1.0 - alpha) * filteredDistance;
  }

  // Calculate estimated water level
  float waterLevel =
    referenceDistanceCm - filteredDistance;

  // Reject readings outside the reference range
  /*if (waterLevel < 0 ||
      waterLevel > REFERENCE_DISTANCE_CM) {
    Serial.println("Reading outside reference range.");
    return;
  }*/

  // Calculate rate of rise every 10 seconds
  if (previousRateLevel < 0) {
    previousRateLevel = waterLevel;
    lastRateTime = currentTime;
  } else if (currentTime - lastRateTime >= RATE_INTERVAL_MS) {
    float elapsedMinutes =
      (currentTime - lastRateTime) / 60000.0f;

    rateOfRise =
      (waterLevel - previousRateLevel) / elapsedMinutes;

    previousRateLevel = waterLevel;
    lastRateTime = currentTime;
  }
  String riskLevel = classifyRisk(waterLevel, rateOfRise);

  // Create LoRa data packet:
  // packet number, raw distance, filtered distance,
  // water level, rate of rise, reference distance, risk level
  packetNumber++;

  String message =
    String(packetNumber) + "," +
    String(distanceCm, 2) + "," +
    String(filteredDistance, 2) + "," +
    String(waterLevel, 2) + "," +
    String(rateOfRise, 2) + "," +
    String(referenceDistanceCm, 2) + "," +
    riskLevel;

  LoRa.beginPacket();
  LoRa.print(message);
  int result = LoRa.endPacket();

  Serial.print("Sent: ");
  Serial.println(message);

  if (result != 1) {
    Serial.println("Transmission failed.");
  }
}
