#include <Arduino.h>
#include <WiFi.h>
#include <esp_now.h>
#include <Wire.h>
#include <LiquidCrystal_I2C.h>

// ======================================================
// ESP32 #3: Nearby Vehicle Unit (V2V Alert Receiver)
// Step 10: 16x2 I2C LCD + LED/Buzzer Alert + 5s Timeout
// ======================================================

// Pin Definitions
const int ALERT_LED  = 25;
const int BUZZER_PIN = 26;

// I2C LCD at address 0x27 (16 columns, 2 rows)
LiquidCrystal_I2C lcd(0x27, 16, 2);

// Timeout (ms) to clear alert if no packet is received
const unsigned long ALERT_TIMEOUT = 5000;

// Shared ESP-NOW Message Structure (matches OBU & RSU)
typedef struct struct_message {
  uint8_t  msgType;      // 1 = Ambulance, 2 = Fire Truck, 3 = Police
  bool     emergency;    // true = Priority ON, false = OFF
  double   latitude;
  double   longitude;
  float    speedKmph;
  uint32_t sequenceNum;
} struct_message;

struct_message rxMessage;

// Alert Tracking Variables
volatile bool alertActive = false;
volatile uint8_t activeVehicleType = 0;
volatile unsigned long lastAlertPacketTime = 0;
volatile uint32_t lastSeqNum = 0;
volatile float ambSpeed = 0.0;
volatile bool newPacketReceived = false;

bool lcdShowingAlert = false;
uint8_t lastDisplayedType = 255;

// Convert msgType into a short LCD-friendly vehicle name
const char* getVehicleName(uint8_t type) {
  switch (type) {
    case 1: return "AMBULANCE";
    case 2: return "FIRE TRUCK";
    case 3: return "POLICE";
    default: return "EMERGENCY";
  }
}

void showNormalScreen() {
  lcd.clear();
  lcd.setCursor(0, 0);
  lcd.print("EVPS V2V ACTIVE");
  lcd.setCursor(0, 1);
  lcd.print("Road Clear - OK");
  digitalWrite(ALERT_LED, LOW);
  noTone(BUZZER_PIN);
  lcdShowingAlert = false;
  lastDisplayedType = 255;
  Serial.println("[LCD] Normal -> Road Clear - OK");
}

void showAlertScreen(uint8_t type) {
  lcd.clear();
  lcd.setCursor(0, 0);
  lcd.print("!");
  lcd.print(getVehicleName(type));
  lcd.print(" NEAR!");

  lcd.setCursor(0, 1);
  lcd.print("PLS MAKE A WAY!");

  digitalWrite(ALERT_LED, HIGH);
  tone(BUZZER_PIN, 1000, 300); // Short warning beep

  lcdShowingAlert = true;
  lastDisplayedType = type;

  Serial.print("[ALERT] ");
  Serial.print(getVehicleName(type));
  Serial.println(" approaching -> Display: PLS MAKE A WAY!");
}

// Process a validated packet
void handleAlertPacket(uint8_t type, bool isEmergency, uint32_t seq, float spd) {
  lastSeqNum = seq;
  ambSpeed = spd;
  newPacketReceived = true;

  if (isEmergency) {
    alertActive = true;
    activeVehicleType = type;
    lastAlertPacketTime = millis();
  } else {
    alertActive = false;
  }
}

// ESP-NOW Receive Callback (ESP32 Arduino Core v3.x signature)
void OnDataRecv(const esp_now_recv_info_t *recv_info, const uint8_t *incomingData, int len) {
  if (len != sizeof(struct_message)) {
    return;
  }
  memcpy(&rxMessage, incomingData, sizeof(rxMessage));

  if (rxMessage.msgType >= 1 && rxMessage.msgType <= 3) {
    handleAlertPacket(
      rxMessage.msgType,
      rxMessage.emergency,
      rxMessage.sequenceNum,
      rxMessage.speedKmph
    );
  }
}

void setup() {
  Serial.begin(115200);
  delay(500);

  pinMode(ALERT_LED, OUTPUT);
  pinMode(BUZZER_PIN, OUTPUT);

  // Initialize I2C LCD
  Wire.begin(21, 22);
  lcd.init();
  lcd.backlight();
  showNormalScreen();

  WiFi.mode(WIFI_STA);
  Serial.println("=== Nearby Vehicle Unit (V2V) Started ===");
  Serial.print("Vehicle Unit MAC: ");
  Serial.println(WiFi.macAddress());

  if (esp_now_init() != ESP_OK) {
    Serial.println("[ERROR] ESP-NOW init failed!");
    return;
  }

  esp_now_register_recv_cb(OnDataRecv);
  Serial.println("[ESP-NOW] Listening for Emergency Vehicle broadcasts...");
  Serial.println("[TEST] Type 'a' (Ambulance), 'f' (Fire), 'p' (Police), or 'n' (Clear) + Enter");
}

void loop() {
  unsigned long now = millis();

  // 1. Wokwi Serial Test Trigger
  if (Serial.available() > 0) {
    char cmd = Serial.read();
    if (cmd == 'a' || cmd == 'A') {
      handleAlertPacket(1, true, lastSeqNum + 1, 60.0);
    } else if (cmd == 'f' || cmd == 'F') {
      handleAlertPacket(2, true, lastSeqNum + 1, 55.0);
    } else if (cmd == 'p' || cmd == 'P') {
      handleAlertPacket(3, true, lastSeqNum + 1, 70.0);
    } else if (cmd == 'n' || cmd == 'N') {
      handleAlertPacket(1, false, lastSeqNum + 1, 0.0);
    }
  }

  // 2. Log packet details outside callback
  if (newPacketReceived) {
    newPacketReceived = false;
    Serial.print("[RX] Seq #");
    Serial.print(lastSeqNum);
    Serial.print(" | Type: ");
    Serial.print(getVehicleName(activeVehicleType));
    Serial.print(" | Emergency: ");
    Serial.print(alertActive ? "YES" : "NO");
    Serial.print(" | Speed: ");
    Serial.println(ambSpeed, 1);
  }

  // 3. Auto-clear alert after 5 seconds without packets
  if (alertActive && (now - lastAlertPacketTime >= ALERT_TIMEOUT)) {
    alertActive = false;
    Serial.println("[TIMEOUT] Vehicle passed -> Clearing alert.");
  }

  // 4. Update LCD Display State
  if (alertActive) {
    if (!lcdShowingAlert || lastDisplayedType != activeVehicleType) {
      showAlertScreen(activeVehicleType);
    }
  } else {
    if (lcdShowingAlert) {
      showNormalScreen();
    }
  }
}
