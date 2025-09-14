#include <WiFi.h>
#include <Firebase_ESP_Client.h>
#include <SPI.h>
#include <MFRC522.h>
#include "DHT.h"

// -------- WiFi credentials --------
#define WIFI_SSID "AditiShambhavi"
#define WIFI_PASSWORD "7903907226"

// -------- Firebase credentials --------
#define API_KEY "AIzaSyCvI0nJbKaMDTfuNO_SeC2JSfL5ZkBFhPk"
#define DATABASE_URL "https://homeautomationandmonitoring-default-rtdb.firebaseio.com/"

// -------- Firebase objects --------
FirebaseData fbdo;
FirebaseAuth auth;
FirebaseConfig config;

// -------- DHT11 setup --------
#define DHTPIN 4
#define DHTTYPE DHT11
DHT dht(DHTPIN, DHTTYPE);

// -------- Motion sensor --------
#define PIR_PIN 15

// -------- Voltage & Current sensors --------
#define Line_PIN 32
#define ZMPT_PIN 34
#define ZMCT_PIN 35

// -------- Water flow sensor --------
#define FLOW_PIN  14
volatile int pulseCount = 0;
float flowRate = 0;

// -------- Valve Relay --------
#define VALVE_PIN 27
unsigned long flowStartTime = 0;
bool flowRunning = false;

// -------- RFID setup --------
#define SS_PIN 5
#define RST_PIN 2
MFRC522 mfrc522(SS_PIN, RST_PIN);

// -------- Relay (Solenoid Lock) --------
#define RELAY_PIN 26

// -------- Light pin --------
#define LIGHT_PIN 33

// -------- Fan & AC Relay --------
#define FAN_PIN  21
#define AC_PIN   25


// Authorized card UID list
String authorizedCards[] = {"BE FB 57 80", "5D 04 2D 00"};

// -------- RMS/Filter settings --------
const float MAINS_FREQ_HZ = 50.0;
const int   WINDOW_CYCLES = 10;
const float WINDOW_MS     = (WINDOW_CYCLES / MAINS_FREQ_HZ) * 1000.0;
const float EMA_ALPHA     = 0.20f;

// -------- Calibration --------
// -------- Calibration --------
// float CAL_V = 54.53f;   // ⚡ Voltage Calibration Factor
float CAL_V = 230.0 / 4.2;
float emaVrms = 0.0f;

float CAL_I  = 1.0f;    // Current ke liye baad me calibrate karna padega
float emaIrms = 0.0f;

const float I_ZERO_FLOOR = 0.005f; // 5 mA noise floor

// -------- Energy Calculation --------
float energy_Wh = 0.0f;
unsigned long lastEnergyUpdate = 0;

// -------- Flow ISR --------
void IRAM_ATTR pulseCounter() {
  pulseCount++;
}

// -------- Measure Vrms (ZMPT) --------
// -------- Measure Vrms (ZMPT) --------
float measureVrms() {
  uint32_t start = millis();
  double sumRaw = 0; 
  uint32_t n = 0;

  while ((millis() - start) < WINDOW_MS) {
    int raw = analogRead(ZMPT_PIN);
    sumRaw += raw; 
    n++;
    delayMicroseconds(200);
  }
  if (n < 10) return 0.0f;
  double meanRaw = sumRaw / (double)n;

  start = millis();
  double sumSq = 0; 
  n = 0;
  while ((millis() - start) < WINDOW_MS) {
    int raw = analogRead(ZMPT_PIN);
    double centered = raw - meanRaw;
    double volts = centered * (3.3 / 4095.0);
    sumSq += volts * volts; 
    n++;
    delayMicroseconds(200);
  }
  if (n < 10) return 0.0f;

  double vrms_pin = sqrt(sumSq / (double)n);

  // ✅ Calibration apply karo
  float vrms = (float)(vrms_pin * CAL_V);
  return vrms;  // ← ye line important hai
}



// -------- Measure Irms (ZMCT) --------
float measureIrms() {
  uint32_t start = millis();
  double sumRaw = 0; uint32_t n = 0;

  while ((millis() - start) < WINDOW_MS) {
    int raw = analogRead(ZMCT_PIN);
    sumRaw += raw; n++;
    delayMicroseconds(200);
  }
  if (n < 10) return 0.0f;
  double meanRaw = sumRaw / (double)n;

  start = millis();
  double sumSq = 0; n = 0;
  while ((millis() - start) < WINDOW_MS) {
    int raw = analogRead(ZMCT_PIN);
    double centered = raw - meanRaw;
    double volts = centered * (3.3 / 4095.0);
    sumSq += volts * volts; n++;
    delayMicroseconds(200);
  }
  if (n < 10) return 0.0f;

  double vrms_pin = sqrt(sumSq / (double)n);
  float irms = (float)(vrms_pin * CAL_I);
  if (irms < I_ZERO_FLOOR) irms = 0.0f;

  return irms;
}

void setup() {
  Serial.begin(115200);
  dht.begin();

  pinMode(PIR_PIN, INPUT);
  pinMode(Line_PIN, OUTPUT); digitalWrite(Line_PIN, LOW);

  pinMode(FLOW_PIN, INPUT_PULLUP);
  attachInterrupt(digitalPinToInterrupt(FLOW_PIN), pulseCounter, RISING);

  pinMode(RELAY_PIN, OUTPUT); digitalWrite(RELAY_PIN, HIGH);
  pinMode(LIGHT_PIN, OUTPUT); digitalWrite(LIGHT_PIN, HIGH);

  pinMode(VALVE_PIN, OUTPUT); digitalWrite(VALVE_PIN, HIGH);

  pinMode(FAN_PIN, OUTPUT);  digitalWrite(FAN_PIN, LOW);
  pinMode(AC_PIN, OUTPUT);   digitalWrite(AC_PIN, LOW);


  analogReadResolution(12);
  analogSetPinAttenuation(ZMPT_PIN, ADC_11db);
  analogSetPinAttenuation(ZMCT_PIN, ADC_11db);

  WiFi.begin(WIFI_SSID, WIFI_PASSWORD);
  Serial.print("Connecting to Wi-Fi");
  while (WiFi.status() != WL_CONNECTED) { Serial.print("."); delay(300); }
  Serial.println("\nConnected to WiFi");

  config.api_key = API_KEY;
  config.database_url = DATABASE_URL;
  if (Firebase.signUp(&config, &auth, "", "")) Serial.println("Firebase signUp successful");
  else Serial.printf("Firebase signUp failed: %s\n", config.signer.signupError.message.c_str());
  Firebase.begin(&config, &auth);
  Firebase.reconnectWiFi(true);

  SPI.begin();
  mfrc522.PCD_Init();

  lastEnergyUpdate = millis();
}

void loop() {
  if (Firebase.ready()) {
    float temp = dht.readTemperature();
    float hum  = dht.readHumidity();
    int pirRaw = digitalRead(PIR_PIN);

    // ✅ Motion sensor fix (HIGH = Motion Detected)
    int motionStatus = (pirRaw == HIGH) ? 0 : 1;

    float v_inst = measureVrms();
    if (emaVrms == 0.0f) emaVrms = v_inst;
    else emaVrms = EMA_ALPHA * v_inst + (1.0f - EMA_ALPHA) * emaVrms;


    float i_inst = measureIrms();
    if (emaIrms == 0.0f) emaIrms = i_inst;
    else emaIrms = EMA_ALPHA * i_inst + (1.0f - EMA_ALPHA) * emaIrms;

    float power_W = emaVrms * emaIrms;

    unsigned long now = millis();
    float delta_h = (now - lastEnergyUpdate) / 3600000.0;
    energy_Wh += power_W * delta_h;
    lastEnergyUpdate = now;

    flowRate = pulseCount * 0.25f;
    pulseCount = 0;

    if (emaIrms >= 0.04) {
      digitalWrite(Line_PIN, HIGH);
    }

    // ---------- Flow + Valve logic ----------
    if (flowRate > 0) {
      if (!flowRunning) {
        flowRunning = true;
        flowStartTime = millis();
      }
      if (millis() - flowStartTime >= 5000) {
        Serial.println("🚨 5 sec continuous flow detected! Closing valve...");
        digitalWrite(VALVE_PIN, LOW);
      }
    } else {
      flowRunning = false;
      digitalWrite(VALVE_PIN, HIGH);
    }

        // ---------- Control Fan from Firebase ----------
    if (Firebase.RTDB.getInt(&fbdo, "/Controls/Fan")) {
      int fanState = fbdo.intData();
      digitalWrite(FAN_PIN, fanState ? HIGH : LOW);
      Serial.print("Fan: ");
      Serial.println(fanState ? "ON" : "OFF");
    }

    // ---------- Control AC from Firebase ----------
    if (Firebase.RTDB.getInt(&fbdo, "/Controls/AC")) {
      int acState = fbdo.intData();
      digitalWrite(AC_PIN, acState ? HIGH : LOW);
      Serial.print("AC: ");
      Serial.println(acState ? "ON" : "OFF");
    }


    // ---------- Serial Output ----------
    Serial.println("---- Sensor Data ----");
    Serial.printf("Temp: %.2f °C  Hum: %.2f %%\n", temp, hum);

    if (motionStatus == 1) Serial.println("✅ Motion Detected");
    else Serial.println("❌ Motion not Detected");

    Serial.printf("Voltage: %.2f V\n", emaVrms);
    Serial.printf("Current: %.4f A\n", emaIrms);
    Serial.printf("Power: %.2f W\n", power_W);
    Serial.printf("Energy: %.2f Wh\n", energy_Wh);
    Serial.printf("Flow: %.2f L/min\n", flowRate);

    // ---------- Firebase Update ----------
    Firebase.RTDB.setFloat(&fbdo, "/Sensors/Temperature", temp);
    Firebase.RTDB.setFloat(&fbdo, "/Sensors/Humidity", hum);
    Firebase.RTDB.setInt(&fbdo,   "/Sensors/Motion", motionStatus);
    Firebase.RTDB.setFloat(&fbdo, "/Sensors/Voltage", emaVrms);
    Firebase.RTDB.setFloat(&fbdo, "/Sensors/Current", emaIrms);
    Firebase.RTDB.setFloat(&fbdo, "/Sensors/Power", power_W);
    Firebase.RTDB.setFloat(&fbdo, "/Sensors/Energy", energy_Wh);
    Firebase.RTDB.setFloat(&fbdo, "/Sensors/FlowRate", flowRate);

    // ---------- RFID Access ----------
    if (mfrc522.PICC_IsNewCardPresent() && mfrc522.PICC_ReadCardSerial()) {
      String readUID = "";
      for (byte i = 0; i < mfrc522.uid.size; i++) {
        readUID += String(mfrc522.uid.uidByte[i] < 0x10 ? "0" : "");
        readUID += String(mfrc522.uid.uidByte[i], HEX);
        if (i != mfrc522.uid.size - 1) readUID += " ";
      }
      readUID.toUpperCase();
      Serial.print("Scanned UID: "); Serial.println(readUID);

      bool authorized = false;
      for (String uid : authorizedCards) {
        if (readUID == uid) { authorized = true; break; }
      }

      String path = "/AccessLogs/" + String(millis());
      if (authorized) {
        Serial.println("✅ Access Granted! Unlocking...");
        digitalWrite(RELAY_PIN, LOW);
        digitalWrite(LIGHT_PIN, LOW);
        Firebase.RTDB.setString(&fbdo, path + "/UID", readUID);
        Firebase.RTDB.setString(&fbdo, path + "/Status", "Access Granted");
      } else {
        Serial.println("❌ Access Denied!");
        digitalWrite(RELAY_PIN, HIGH);
        digitalWrite(LIGHT_PIN, HIGH);
        Firebase.RTDB.setString(&fbdo, path + "/UID", readUID);
        Firebase.RTDB.setString(&fbdo, path + "/Status", "Access Denied");
      }
      Firebase.RTDB.setString(&fbdo, path + "/Time", String(millis()));

      delay(2000);
      digitalWrite(RELAY_PIN, HIGH);
      digitalWrite(LIGHT_PIN, HIGH);
    }
  }

  delay(2000);
}
