
#include <WiFi.h>
#include <esp_now.h>
#include <esp_wifi.h>

// ===============================
// RGB LED PINS
// Actual pin mapping
// ===============================
#define RED_PIN    32
#define GREEN_PIN  25
#define BLUE_PIN   13

// ===============================
// RELAY
// Active-HIGH
// ===============================
#define RELAY_PIN 4

#define RELAY_ON  HIGH
#define RELAY_OFF LOW

// ===============================
// COMMUNICATION
// ===============================
#define COMM_TIMEOUT 15000
#define ESPNOW_CHANNEL 5

unsigned long lastPacketTime = 0;
unsigned long lastBlinkTime = 0;
unsigned long lastBeepTime = 0;

bool newDataReceived = false;
bool blinkState = false;

portMUX_TYPE mux = portMUX_INITIALIZER_UNLOCKED;

// ===============================
// SENSOR DATA
// Must match Master
// ===============================
typedef struct {
  uint32_t packetNumber;
  float rawDistance;
  float filteredDistance;
  float waterLevel;
  float rateOfRise;
  char riskLevel[15];
} SensorData;

SensorData receivedData;

// ===============================
// RGB CONTROL
// ===============================
void setRGB(bool red, bool green, bool blue) {
  digitalWrite(RED_PIN, red);
  digitalWrite(GREEN_PIN, green);
  digitalWrite(BLUE_PIN, blue);
}

// ===============================
// RELAY CONTROL
// ===============================
void relayOn() {
  digitalWrite(RELAY_PIN, RELAY_ON);
}

void relayOff() {
  digitalWrite(RELAY_PIN, RELAY_OFF);
}

// ===============================
// ESP-NOW CALLBACK
// ===============================
void OnDataRecv(
  const esp_now_recv_info_t *info,
  const uint8_t *incomingData,
  int len
) {
  if (len != sizeof(SensorData)) return;

  SensorData tempData;
  memcpy(&tempData, incomingData, sizeof(tempData));

  bool validRisk =
    strcmp(tempData.riskLevel, "LOW") == 0 ||
    strcmp(tempData.riskLevel, "MODERATE") == 0 ||
    strcmp(tempData.riskLevel, "HIGH") == 0;

  if (!validRisk) return;

  portENTER_CRITICAL(&mux);
  receivedData = tempData;
  lastPacketTime = millis();
  newDataReceived = true;
  portEXIT_CRITICAL(&mux);
}

// ===============================
// SETUP
// ===============================
void setup() {
  Serial.begin(115200);

  pinMode(RED_PIN, OUTPUT);
  pinMode(GREEN_PIN, OUTPUT);
  pinMode(BLUE_PIN, OUTPUT);

  pinMode(RELAY_PIN, OUTPUT);

  setRGB(false, false, false);
  relayOff();

  WiFi.mode(WIFI_STA);
  uint8_t primaryChannel = 0;
  wifi_second_chan_t secondaryChannel;

  if (esp_wifi_set_channel(ESPNOW_CHANNEL, WIFI_SECOND_CHAN_NONE) != ESP_OK) {
    Serial.println("Failed to set ESP-NOW channel");
    while (true) delay(1000);
  }

  if (esp_wifi_get_channel(&primaryChannel, &secondaryChannel) == ESP_OK) {
    Serial.printf("Current ESP-NOW channel: %u\n", primaryChannel);
  } else {
    Serial.println("Could not read Wi-Fi channel");
  }

  if (esp_now_init() != ESP_OK) {
    Serial.println("ESP-NOW initialization failed!");
    while (true) delay(1000);
  }

  esp_now_register_recv_cb(OnDataRecv);

  Serial.println("Slave RGB + Relay controller ready");
}

// ===============================
// MAIN LOOP
// ===============================
void loop() {

  bool hasNewData = false;
  static SensorData currentData = {};
  unsigned long packetTime;

  portENTER_CRITICAL(&mux);

  if (newDataReceived) {
    currentData = receivedData;
    newDataReceived = false;
    hasNewData = true;
  }

  packetTime = lastPacketTime;

  portEXIT_CRITICAL(&mux);

  if (hasNewData) {
    Serial.print("Received risk: ");
    Serial.println(currentData.riskLevel);
    Serial.println(currentData.packetNumber);
  }

  unsigned long now = millis();

  // COMMUNICATION LOST
  if (packetTime == 0 || now - packetTime > COMM_TIMEOUT) {

    relayOff();

    if (now - lastBlinkTime >= 500) {
      lastBlinkTime = now;
      blinkState = !blinkState;
      setRGB(blinkState, false, false);
    }

    return;
  }

  // LOW = GREEN, RELAY OFF
  if (strcmp(currentData.riskLevel, "LOW") == 0) {
    setRGB(false, true, false);
    relayOff();
  }

  // MODERATE = YELLOW, RELAY TIMING
  else if (strcmp(currentData.riskLevel, "MODERATE") == 0) {
    setRGB(true, true, false);

    if (now - lastBeepTime >= 2000) {
      lastBeepTime = now;
      relayOn();
    }

    if (now - lastBeepTime >= 200) {
      relayOff();
    }
  }

  // HIGH = RED, RELAY TIMING
  else if (strcmp(currentData.riskLevel, "HIGH") == 0) {
    setRGB(true, false, false);

    if (now - lastBeepTime >= 1000) {
      lastBeepTime = now;
      relayOn();
    }

    if (now - lastBeepTime >= 500) {
      relayOff();
    }
  }
}
