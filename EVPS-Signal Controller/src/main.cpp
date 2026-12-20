#include <Arduino.h>
// =======================================================
// ESP32 #2: Traffic Signal Unit (RSU)
// Step 7: ESP-NOW Receiver + Normal Traffic Signal Cycle
// =======================================================

#include <WiFi.h>
#include <esp_now.h>

// Pin Definitions
const int RED_LED    = 25;
const int YELLOW_LED = 26;
const int GREEN_LED  = 27;

// Shared ESP-NOW Message Structure (MUST match Ambulance OBU)
typedef struct struct_message {
  uint8_t  msgType;      // 1 = Ambulance Broadcast
  bool     emergency;    // true = Priority ON, false = OFF
  double   latitude;
  double   longitude;
  float    speedKmph;
  uint32_t sequenceNum;
} struct_message;

struct_message rxMessage;
volatile bool newPacketReceived = false;
uint32_t lastSeqNum = 0;

// Traffic Light States
enum SignalState {
  STATE_RED,
  STATE_GREEN,
  STATE_YELLOW
};

SignalState currentState = STATE_RED;
unsigned long stateStartTime = 0;

const unsigned long RED_DURATION    = 5000;
const unsigned long GREEN_DURATION  = 5000;
const unsigned long YELLOW_DURATION = 2000;

void setLights(bool redOn, bool yellowOn, bool greenOn) {
  digitalWrite(RED_LED,    redOn    ? HIGH : LOW);
  digitalWrite(YELLOW_LED, yellowOn ? HIGH : LOW);
  digitalWrite(GREEN_LED,  greenOn  ? HIGH : LOW);
}

// ESP-NOW Receive Callback (ESP32 Arduino Core v3.x signature)
void OnDataRecv(const esp_now_recv_info_t *info, const uint8_t *incomingData, int len) {
  if (len == sizeof(rxMessage)) {
    memcpy(&rxMessage, incomingData, sizeof(rxMessage));
    newPacketReceived = true;
  }
}

void setup() {
  Serial.begin(115200);

  pinMode(RED_LED, OUTPUT);
  pinMode(YELLOW_LED, OUTPUT);
  pinMode(GREEN_LED, OUTPUT);

  // Start safely in RED
  currentState = STATE_RED;
  stateStartTime = millis();
  setLights(true, false, false);

  // Set Wi-Fi Station Mode (required for ESP-NOW)
  WiFi.mode(WIFI_STA);

  Serial.println("=== Traffic Signal Unit (RSU) Started ===");
  Serial.print("RSU MAC Address: ");
  Serial.println(WiFi.macAddress());

  // Initialize ESP-NOW
  if (esp_now_init() != ESP_OK) {
    Serial.println("[ERROR] ESP-NOW initialization failed!");
    return;
  }

  // Register receive callback
  esp_now_register_recv_cb(OnDataRecv);

  Serial.println("[ESP-NOW] Listening for Ambulance broadcasts...");
  Serial.println("[NORMAL] Signal -> RED (5s)");
}

void loop() {
  // 1. Process any newly received ESP-NOW message
  if (newPacketReceived) {
    newPacketReceived = false;

    // Validate message type & freshness (ignore duplicate/stale packets)
    if (rxMessage.msgType == 1 && rxMessage.sequenceNum != lastSeqNum) {
      lastSeqNum = rxMessage.sequenceNum;

      Serial.println("--------------------------------");
      Serial.print("[RX] Seq #");
      Serial.print(rxMessage.sequenceNum);
      Serial.print(" | Emergency: ");
      Serial.print(rxMessage.emergency ? "YES (PRIORITY)" : "NO");
      Serial.print(" | Lat: ");
      Serial.print(rxMessage.latitude, 6);
      Serial.print(" | Lng: ");
      Serial.print(rxMessage.longitude, 6);
      Serial.print(" | Speed: ");
      Serial.println(rxMessage.speedKmph, 2);
    }
  }

  // 2. Normal Traffic Light Cycle (Non-Blocking)
  unsigned long now = millis();

  switch (currentState) {
    case STATE_RED:
      if (now - stateStartTime >= RED_DURATION) {
        currentState = STATE_GREEN;
        stateStartTime = now;
        setLights(false, false, true);
        Serial.println("[NORMAL] Signal -> GREEN (5s)");
      }
      break;

    case STATE_GREEN:
      if (now - stateStartTime >= GREEN_DURATION) {
        currentState = STATE_YELLOW;
        stateStartTime = now;
        setLights(false, true, false);
        Serial.println("[NORMAL] Signal -> YELLOW (2s)");
      }
      break;

    case STATE_YELLOW:
      if (now - stateStartTime >= YELLOW_DURATION) {
        currentState = STATE_RED;
        stateStartTime = now;
        setLights(true, false, false);
        Serial.println("[NORMAL] Signal -> RED (5s)");
      }
      break;
  }
}
