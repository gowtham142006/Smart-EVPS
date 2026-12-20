#include <Arduino.h>
#include <WiFi.h>
#include <esp_now.h>

// ======================================================
// ESP32 #2: Traffic Signal Unit (RSU)
// Step 9: Emergency Green Override + 5s Timeout Logic
// ======================================================

// Pin Definitions
const int RED_LED    = 25;
const int YELLOW_LED = 26;
const int GREEN_LED  = 27;

// Traffic Light States
enum SignalState {
  STATE_RED,
  STATE_GREEN,
  STATE_YELLOW,
  STATE_EMERGENCY_GREEN
};

SignalState currentState = STATE_RED;
unsigned long stateStartTime = 0;

// Normal Signal Durations (ms)
const unsigned long RED_DURATION    = 5000;
const unsigned long GREEN_DURATION  = 5000;
const unsigned long YELLOW_DURATION = 2000;

// Emergency Priority Timeout (ms)
const unsigned long EMERGENCY_TIMEOUT = 5000; // Return to normal if no packet for 5s

// Emergency Tracking Variables
volatile bool emergencyActive = false;
volatile unsigned long lastEmergencyPacketTime = 0;
volatile uint32_t lastSeqNum = 0;
volatile double ambLat = 0.0;
volatile double ambLng = 0.0;
volatile float ambSpeed = 0.0;
volatile bool newPacketReceived = false;

// Shared ESP-NOW Message Structure (must match Ambulance OBU)
typedef struct struct_message {
  uint8_t  msgType;      // 1 = Ambulance Broadcast
  bool     emergency;    // true = Priority ON, false = OFF
  double   latitude;
  double   longitude;
  float    speedKmph;
  uint32_t sequenceNum;
} struct_message;

struct_message rxMessage;

// Helper function to set the LEDs cleanly
void setLights(bool redOn, bool yellowOn, bool greenOn) {
  digitalWrite(RED_LED,    redOn    ? HIGH : LOW);
  digitalWrite(YELLOW_LED, yellowOn ? HIGH : LOW);
  digitalWrite(GREEN_LED,  greenOn  ? HIGH : LOW);
}

// Switch state helper
void enterState(SignalState newState) {
  currentState = newState;
  stateStartTime = millis();

  switch (newState) {
    case STATE_RED:
      setLights(true, false, false);
      Serial.println("[NORMAL] Signal -> RED (5s)");
      break;
    case STATE_GREEN:
      setLights(false, false, true);
      Serial.println("[NORMAL] Signal -> GREEN (5s)");
      break;
    case STATE_YELLOW:
      setLights(false, true, false);
      Serial.println("[NORMAL] Signal -> YELLOW (2s)");
      break;
    case STATE_EMERGENCY_GREEN:
      setLights(false, false, true);
      Serial.println("[PRIORITY] >>> EMERGENCY OVERRIDE -> GREEN (HOLDING) <<<");
      break;
  }
}

// Process a validated packet (used by both ESP-NOW callback and Serial test)
void handleEmergencyState(bool isEmergency, uint32_t seq, double lat, double lng, float spd) {
  lastSeqNum = seq;
  ambLat = lat;
  ambLng = lng;
  ambSpeed = spd;
  newPacketReceived = true;

  if (isEmergency) {
    emergencyActive = true;
    lastEmergencyPacketTime = millis();
  } else {
    emergencyActive = false;
  }
}

// ESP-NOW Receive Callback (ESP32 Arduino Core v3.x signature)
void OnDataRecv(const esp_now_recv_info_t *recv_info, const uint8_t *incomingData, int len) {
  if (len != sizeof(struct_message)) {
    Serial.println("[WARN] Ignored packet with unexpected size.");
    return;
  }

  memcpy(&rxMessage, incomingData, sizeof(rxMessage));

  // Validate message type (1 = Ambulance Broadcast)
  if (rxMessage.msgType != 1) {
    Serial.println("[WARN] Ignored unknown message type.");
    return;
  }

  handleEmergencyState(
    rxMessage.emergency,
    rxMessage.sequenceNum,
    rxMessage.latitude,
    rxMessage.longitude,
    rxMessage.speedKmph
  );
}

void setup() {
  Serial.begin(115200);
  delay(500);

  pinMode(RED_LED, OUTPUT);
  pinMode(YELLOW_LED, OUTPUT);
  pinMode(GREEN_LED, OUTPUT);

  WiFi.mode(WIFI_STA);
  Serial.println("=== Traffic Signal Unit (RSU) Started ===");
  Serial.print("RSU MAC Address: ");
  Serial.println(WiFi.macAddress());

  if (esp_now_init() != ESP_OK) {
    Serial.println("[ERROR] ESP-NOW initialization failed!");
    return;
  }

  esp_now_register_recv_cb(OnDataRecv);
  Serial.println("[ESP-NOW] Listening for Ambulance broadcasts...");
  Serial.println("[TEST] Type 'e' + Enter for Emergency ON, 'n' + Enter for Normal.");

  enterState(STATE_RED);
}

void loop() {
  unsigned long now = millis();

  // 1. Optional Serial Test Trigger (for Wokwi single-board testing)
  if (Serial.available() > 0) {
    char cmd = Serial.read();
    if (cmd == 'e' || cmd == 'E') {
      Serial.println("\n[SIM-TEST] Simulating incoming EMERGENCY packet...");
      handleEmergencyState(true, lastSeqNum + 1, 13.082700, 80.270700, 60.0);
    } else if (cmd == 'n' || cmd == 'N') {
      Serial.println("\n[SIM-TEST] Simulating EMERGENCY CLEARED packet...");
      handleEmergencyState(false, lastSeqNum + 1, 13.082700, 80.270700, 45.0);
    }
  }

  // 2. Log newly received packet safely outside the ISR/callback
  if (newPacketReceived) {
    newPacketReceived = false;
    Serial.print("[RX] Seq #");
    Serial.print(lastSeqNum);
    Serial.print(" | Emergency: ");
    Serial.print(emergencyActive ? "YES (PRIORITY)" : "NO");
    Serial.print(" | Lat: ");
    Serial.print(ambLat, 6);
    Serial.print(" | Lng: ");
    Serial.print(ambLng, 6);
    Serial.print(" | Speed: ");
    Serial.println(ambSpeed, 2);
  }

  // 3. Check Emergency Timeout (fail-safe return to normal)
  if (emergencyActive && (now - lastEmergencyPacketTime >= EMERGENCY_TIMEOUT)) {
    emergencyActive = false;
    Serial.println("[TIMEOUT] No Ambulance packet for 5s -> Releasing priority.");
  }

  // 4. Priority Override State Machine
  if (emergencyActive) {
    if (currentState != STATE_EMERGENCY_GREEN) {
      enterState(STATE_EMERGENCY_GREEN);
    }
    return; // Skip normal cycling while emergency is active
  }

  // If we were in EMERGENCY_GREEN and it just ended (cleared or timed out)
  if (currentState == STATE_EMERGENCY_GREEN) {
    Serial.println("[RESUME] Returning to normal signal cycle (via YELLOW safety).");
    enterState(STATE_YELLOW);
    return;
  }

  // 5. Normal Non-Blocking Traffic Signal Cycle
  switch (currentState) {
    case STATE_RED:
      if (now - stateStartTime >= RED_DURATION) {
        enterState(STATE_GREEN);
      }
      break;
    case STATE_GREEN:
      if (now - stateStartTime >= GREEN_DURATION) {
        enterState(STATE_YELLOW);
      }
      break;
    case STATE_YELLOW:
      if (now - stateStartTime >= YELLOW_DURATION) {
        enterState(STATE_RED);
      }
      break;
    default:
      enterState(STATE_RED);
      break;
  }
}
