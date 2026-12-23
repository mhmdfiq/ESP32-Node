
#include <SPI.h>
#include <LoRa.h>
#include <WiFi.h>
#include <esp_now.h>
#include <esp_wifi.h>

const char* WIFI_SSID = "His Maxis_2.4G";
const char* WIFI_PASSWORD = "03080103";


// ===============================
// LORA PINS
// ===============================
#define LORA_SS   5
#define LORA_RST  14
#define LORA_DIO0 26

// ===============================
// ESP-NOW SLAVE MAC ADDRESS
// ===============================
uint8_t slaveAddress[] = {
  0xB4, 0xBF, 0xE9, 0xFC, 0x04, 0x24
};

// ===============================
// SENSOR DATA STRUCTURE
// ===============================
typedef struct {
  uint32_t packetNumber;
  float rawDistance;
  float filteredDistance;
  float waterLevel;
  float rateOfRise;
  char riskLevel[15];
} SensorData;

SensorData outgoingData;

// Packet-loss statistics are calculated by the receiver (this gateway).
uint32_t lastReceivedPacketNumber = 0;
bool hasLastPacketNumber = false;
uint64_t packetsReceived = 0;
uint64_t packetsLost = 0;

bool recordPacketNumber(uint32_t packetNumber) {
  if (!hasLastPacketNumber) {
    lastReceivedPacketNumber = packetNumber;
    hasLastPacketNumber = true;
    packetsReceived++;
    return true;
  }

  if (packetNumber == lastReceivedPacketNumber) {
    Serial.printf("Duplicate LoRa packet %lu ignored\n", (unsigned long)packetNumber);
    return false;
  }

  if (packetNumber > lastReceivedPacketNumber) {
    packetsLost += (uint64_t)packetNumber - lastReceivedPacketNumber - 1;
  } else {
    // The transmitter likely restarted and began its sequence again.
    Serial.printf(
      "Upstream packet sequence restarted (%lu -> %lu)\n",
      (unsigned long)lastReceivedPacketNumber,
      (unsigned long)packetNumber
    );
  }

  lastReceivedPacketNumber = packetNumber;
  packetsReceived++;
  return true;
}

double packetLossPercent() {
  uint64_t packetsExpected = packetsReceived + packetsLost;
  if (packetsExpected == 0) return 0.0;
  return (double)packetsLost * 100.0 / (double)packetsExpected;
}

// ===============================
// ESP-NOW SEND CALLBACK
// ESP32 CORE 3.x
// ===============================
void OnDataSent(
  const wifi_tx_info_t *info,
  esp_now_send_status_t status
) {
  Serial.print("ESP-NOW Send: ");

  if (status == ESP_NOW_SEND_SUCCESS) {
    Serial.println("Success");
  } else {
    Serial.println("Failed");
  }
}

// ===============================
// SETUP
// ===============================
void setup() {

  Serial.begin(115200);

  // WiFi initialization
  WiFi.mode(WIFI_STA);

  Serial.println();
  Serial.println("MASTER ESP32 STARTING");

  Serial.print("Master MAC: ");
  Serial.println(WiFi.macAddress());

  WiFi.begin(WIFI_SSID, WIFI_PASSWORD);
  Serial.print("Connecting to Wi-Fi");

  unsigned long wifiStart = millis();
  while (WiFi.status() != WL_CONNECTED &&
        millis() - wifiStart < 20000) {
    delay(500);
    Serial.print(".");
  }

  if (WiFi.status() != WL_CONNECTED) {
    Serial.println("\nWi-Fi connection failed; stopping setup.");
    while (true) delay(1000);
  }

  uint8_t channel = 0;
  wifi_second_chan_t secondaryChannel;
  if (esp_wifi_get_channel(&channel, &secondaryChannel) == ESP_OK) {
    Serial.printf("\nMaster Wi-Fi channel: %u\n", channel);
  }
  
  Serial.print("Master IP: ");
  Serial.println(WiFi.localIP());
  Serial.print("Master gateway: ");
  Serial.println(WiFi.gatewayIP());


  // Initialize ESP-NOW
  if (esp_now_init() != ESP_OK) {
    Serial.println("ESP-NOW initialization failed!");
    while (true) delay(1000);
  }

  esp_now_register_send_cb(OnDataSent);

  // Register Slave
  esp_now_peer_info_t peerInfo = {};

  memcpy(
    peerInfo.peer_addr,
    slaveAddress,
    6
  );

  peerInfo.channel = 0;
  peerInfo.encrypt = false;

  if (esp_now_add_peer(&peerInfo) != ESP_OK) {
    Serial.println("Failed to add Slave!");
    while (true) delay(1000);
  }

  Serial.println("ESP-NOW ready");

  // Initialize LoRa SPI
  SPI.begin(18, 19, 23, LORA_SS);

  LoRa.setPins(
    LORA_SS,
    LORA_RST,
    LORA_DIO0
  );

  if (!LoRa.begin(433E6)) {
    Serial.println("LoRa initialization failed!");

    while (true) delay(1000);
  }

  Serial.println("LoRa receiver ready");
  Serial.println("--------------------------");
}

// ===============================
// MAIN LOOP
// ===============================
void loop() {

  int packetSize = LoRa.parsePacket();

  if (packetSize) {

    String message = "";

    while (LoRa.available()) {
      message += (char)LoRa.read();
    }

    unsigned long packetNumber;
    float rawDistance;
    float filteredDistance;
    float waterLevel;
    float rateOfRise;
    char riskLevel[15];

    int parsed = sscanf(
      message.c_str(),
      "%lu,%f,%f,%f,%f,%14s",
      &packetNumber,
      &rawDistance,
      &filteredDistance,
      &waterLevel,
      &rateOfRise,
      riskLevel
    );

    if (parsed == 6) {

      bool validRisk =
        strcmp(riskLevel, "LOW") == 0 ||
        strcmp(riskLevel, "MODERATE") == 0 ||
        strcmp(riskLevel, "HIGH") == 0;

      if (!validRisk) {
        Serial.println("Invalid risk level");
        return;
      }

      // The upstream node's sequence number lets this gateway count missing packets.
      if (!recordPacketNumber((uint32_t)packetNumber)) {
        return;
      }

      // Copy received data
      outgoingData.packetNumber =
        (uint32_t)packetNumber;

      outgoingData.rawDistance =
        rawDistance;

      outgoingData.filteredDistance =
        filteredDistance;

      outgoingData.waterLevel =
        waterLevel;

      outgoingData.rateOfRise =
        rateOfRise;

      strncpy(
        outgoingData.riskLevel,
        riskLevel,
        sizeof(outgoingData.riskLevel) - 1
      );

      outgoingData.riskLevel[
        sizeof(outgoingData.riskLevel) - 1
      ] = '\0';

      // Display received LoRa data
      Serial.println();
      Serial.println("LORA DATA RECEIVED");

      Serial.print("Packet: ");
      Serial.println(outgoingData.packetNumber);

      Serial.print("Raw Distance: ");
      Serial.println(outgoingData.rawDistance);

      Serial.print("Filtered Distance: ");
      Serial.println(outgoingData.filteredDistance);

      Serial.print("Water Level: ");
      Serial.println(outgoingData.waterLevel);

      Serial.print("Rate of Rise: ");
      Serial.println(outgoingData.rateOfRise);

      Serial.print("Risk: ");
      Serial.println(outgoingData.riskLevel);

      int rssi = LoRa.packetRssi();
      Serial.print("RSSI: ");
      Serial.println(rssi);

      uint64_t packetsExpected = packetsReceived + packetsLost;
      double lossPercent = packetLossPercent();
      Serial.printf(
        "Packet statistics: received=%llu lost=%llu expected=%llu loss=%.2f%%\n",
        (unsigned long long)packetsReceived,
        (unsigned long long)packetsLost,
        (unsigned long long)packetsExpected,
        lossPercent
      );

      Serial.printf(
        "MQTT_DATA {\"device_id\":\"master-esp32-01\","
        "\"packet_number\":%lu,"
        "\"packets_received\":%llu,"
        "\"packets_lost\":%llu,"
        "\"packets_expected\":%llu,"
        "\"packet_loss_pct\":%.2f,"
        "\"raw_distance\":%.2f,"
        "\"filtered_distance\":%.2f,"
        "\"water_level\":%.2f,"
        "\"rate_of_rise\":%.2f,"
        "\"device_risk\":\"%s\","
        "\"rssi\":%d}\n",
        (unsigned long)outgoingData.packetNumber,
        (unsigned long long)packetsReceived,
        (unsigned long long)packetsLost,
        (unsigned long long)packetsExpected,
        lossPercent,
        outgoingData.rawDistance,
        outgoingData.filteredDistance,
        outgoingData.waterLevel,
        outgoingData.rateOfRise,
        outgoingData.riskLevel,
        rssi
      );

      // Forward through ESP-NOW
      esp_err_t result = esp_now_send(
        slaveAddress,
        (uint8_t *)&outgoingData,
        sizeof(outgoingData)
      );

      if (result == ESP_OK) {
        Serial.println("ESP-NOW forwarding queued");
      } else {
        Serial.println("ESP-NOW forwarding error");
      }

      Serial.println("--------------------------");
    }
    else {
      Serial.println("Invalid LoRa packet format");
      Serial.println(message);
    }
  }
}
