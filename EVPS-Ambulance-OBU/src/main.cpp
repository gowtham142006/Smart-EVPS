#include <Arduino.h>

// =======================================================
// ESP32 #1: Ambulance Unit (OBU)
// Step 6: Simulated GPS + ESP-NOW Wireless Transmitter
// =======================================================

#include <WiFi.h>
#include <esp_now.h>
#include <TinyGPS++.h>

// Pin Definitions
const int EMERGENCY_BTN = 4;

// TinyGPS++ Object
TinyGPSPlus gps;

// Shared ESP-NOW Message Structure (must match receivers)
typedef struct struct_message {
  uint8_t  msgType;      // 1 = Ambulance Broadcast
  bool     emergency;    // true = Priority ON, false = OFF
  double   latitude;
  double   longitude;
  float    speedKmph;
  uint32_t sequenceNum;
} struct_message;

struct_message txMessage;

// Broadcast MAC address (sends to all nearby ESP-NOW peers)
uint8_t broadcastAddress[] = {0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF};
esp_now_peer_info_t peerInfo;

// Simulated NMEA sentences (Chennai coordinates, no trailing *XX)
const char* sampleNMEA[] = {
  "$GPRMC,143000.00,A,1304.9620,N,08016.2420,E,32.40,180.0,181226,,,A",
  "$GPGGA,143000.00,1304.9620,N,08016.2420,E,1,08,0.9,14.5,M,-89.0,M,,"
};

bool emergencyActive = false;
bool lastButtonState = HIGH;
uint32_t packetCounter = 0;
unsigned long lastSendTime = 0;

// Helper: Feed NMEA sentences with automatic XOR checksum
void feedSimulatedGPS() {
  for (int i = 0; i < 2; i++) {
    const char* s = sampleNMEA[i];
    byte checksum = 0;

    gps.encode(s[0]); // '$'
    for (int j = 1; s[j] != '\0'; j++) {
      checksum ^= s[j];
      gps.encode(s[j]);
    }

    char trailer[6];
    snprintf(trailer, sizeof(trailer), "*%02X\r\n", checksum);
    for (int j = 0; trailer[j] != '\0'; j++) {
      gps.encode(trailer[j]);
    }
  }
}

// ESP-NOW Send Callback (reports whether the packet left the radio)
void OnDataSent(const wifi_tx_info_t *info, esp_now_send_status_t status) {
  Serial.print("[ESP-NOW] Delivery Status: ");
  Serial.println(status == ESP_NOW_SEND_SUCCESS ? "SUCCESS" : "FAIL");
}

void setup() {
  Serial.begin(115200);
  pinMode(EMERGENCY_BTN, INPUT_PULLUP);

  // Set ESP32 to Wi-Fi Station Mode (required for ESP-NOW)
  WiFi.mode(WIFI_STA);

  Serial.println("=== Ambulance Unit (OBU) Started ===");
  Serial.print("Ambulance MAC Address: ");
  Serial.println(WiFi.macAddress());

  // Initialize ESP-NOW
  if (esp_now_init() != ESP_OK) {
    Serial.println("[ERROR] ESP-NOW initialization failed!");
    return;
  }

  // Register send callback
  esp_now_register_send_cb(OnDataSent);

  // Register broadcast peer
  memcpy(peerInfo.peer_addr, broadcastAddress, 6);
  peerInfo.channel = 0;
  peerInfo.encrypt = false;

  if (esp_now_add_peer(&peerInfo) != ESP_OK) {
    Serial.println("[ERROR] Failed to add ESP-NOW peer!");
    return;
  }

  Serial.println("[ESP-NOW] Ready to transmit.");
}

void loop() {
  // 1. Check Emergency Pushbutton (with debounce)
  bool currentButtonState = digitalRead(EMERGENCY_BTN);
  if (lastButtonState == HIGH && currentButtonState == LOW) {
    emergencyActive = !emergencyActive;
    Serial.print("[BUTTON] Emergency Mode -> ");
    Serial.println(emergencyActive ? "ACTIVE (ON)" : "INACTIVE (OFF)");
    delay(200);
  }
  lastButtonState = currentButtonState;

  // 2. Transmit GPS + Emergency status every 2 seconds
  if (millis() - lastSendTime >= 2000) {
    lastSendTime = millis();

    feedSimulatedGPS();

    // Only populate GPS fields when fix is confirmed valid
    if (gps.location.isValid() && gps.speed.isValid()) {
      packetCounter++;
      txMessage.msgType     = 1;
      txMessage.emergency   = emergencyActive;
      txMessage.latitude    = gps.location.lat();
      txMessage.longitude   = gps.location.lng();
      txMessage.speedKmph   = gps.speed.kmph();
      txMessage.sequenceNum = packetCounter;

      esp_err_t result = esp_now_send(broadcastAddress, (uint8_t *)&txMessage, sizeof(txMessage));

      Serial.println("--------------------------------");
      Serial.print("[TX] Seq #");
      Serial.print(txMessage.sequenceNum);
      Serial.print(" | Emergency: ");
      Serial.print(txMessage.emergency ? "YES" : "NO");
      Serial.print(" | Lat: ");
      Serial.print(txMessage.latitude, 6);
      Serial.print(" | Lng: ");
      Serial.print(txMessage.longitude, 6);
      Serial.print(" | Speed: ");
      Serial.println(txMessage.speedKmph, 2);

      if (result != ESP_OK) {
        Serial.println("[ERROR] esp_now_send failed to queue packet.");
      }
    } else {
      Serial.println("[GPS] Waiting for valid fix...");
    }
  }
}
