#include <Arduino.h>
#include <Wire.h>
#include <DHT.h>
#include <LiquidCrystal_I2C.h>
#include <ArduinoJson.h>
#include <ESP8266HTTPClient.h>
#include <ESP8266WiFi.h>
#include <WiFiClientSecure.h>

#include "secrets.h"

// Tunable control constants
const int DRY_RAW = 1000;
const int WET_RAW = 350;
const int FAULT_RAW = 1015;
const int START_PERCENT = 35;
const int STOP_PERCENT = 60;
const float HOT_C = 32.0;
const float DRY_AIR_RH = 50.0;
// 2-channel High/Low trigger module with the jumper on H: IN HIGH switches on.
// Set to true for a module or jumper setting that switches on when IN is LOW.
const bool RELAY_ACTIVE_LOW = false;
const unsigned long MAX_OPEN_MS = 20000UL;
const unsigned long SOAK_MS = 60000UL;

// Pin assignments for the NodeMCU ESP8266 LoLin V3
const uint8_t RELAY_PIN = D6;  // drives the pump
const uint8_t DHT_PIN = D5;
const uint8_t SOIL_POWER_PIN = D7;
const uint8_t SOIL_PIN = A0;
const uint8_t LED_TEMP_PIN = D8;
const uint8_t LED_HUMIDITY_PIN = D4;
const uint8_t LCD_SDA_PIN = D2;
const uint8_t LCD_SCL_PIN = D1;

#define DHT_TYPE DHT11

const unsigned long SOIL_INTERVAL_MS = 2000UL;
const unsigned long SOIL_SETTLE_MS = 100UL;
const uint8_t SOIL_SAMPLE_COUNT = 10;

DHT dht(DHT_PIN, DHT_TYPE);
LiquidCrystal_I2C lcd(0x27, 16, 2);

enum SoilReadState { SOIL_IDLE, SOIL_SETTLING };
SoilReadState soilReadState = SOIL_IDLE;
unsigned long soilPowerStartedAt = 0;
unsigned long lastSoilReadStartedAt = 0;
unsigned long lastDhtReadAt = 0;
unsigned long valveOpenedAt = 0;
unsigned long lockoutStartedAt = 0;
bool soilReadStarted = false;
bool dhtReadStarted = false;
bool valveOpen = false;
bool lockoutActive = false;
bool sensorFault = false;
int soilRaw = 0;
int soilPercent = 0;
float temperatureC = NAN;
float humidityRH = NAN;

// Dashboard link. Without it the board runs the automatic rules on its own.
const unsigned long COMMAND_INTERVAL_MS = 3000UL;
const unsigned long REPORT_INTERVAL_MS = 5000UL;
const unsigned long LINK_TIMEOUT_MS = 30000UL;
const unsigned long WIFI_RETRY_MS = 20000UL;

BearSSL::WiFiClientSecure client;
HTTPClient http;
unsigned long lastCommandOkAt = 0;
bool commandReceived = false;
bool remoteManual = false;
bool remotePumpOn = false;
bool manualBlocked = false;  // closed for safety; wait for the dashboard to say off
float remoteDryThreshold = START_PERCENT;
bool valveReportPending = true;
bool valveForced = false;

bool timeReached(unsigned long now, unsigned long since, unsigned long interval) {
  return (unsigned long)(now - since) >= interval;
}

// "Open" means water flows: the pump is running.
void writeRelay(bool on) {
  digitalWrite(RELAY_PIN, on != RELAY_ACTIVE_LOW ? HIGH : LOW);
}

void setValve(bool open, unsigned long now) {
  if (valveOpen == open) return;
  valveOpen = open;
  valveReportPending = true;
  if (open) valveForced = false;
  writeRelay(open);
  if (open) {
    valveOpenedAt = now;
  }
}

int rawToPercent(int raw) {
  if (DRY_RAW == WET_RAW) return 0;
  long percent = ((long)DRY_RAW - (long)raw) * 100L /
                 ((long)DRY_RAW - (long)WET_RAW);
  if (percent < 0) percent = 0;
  if (percent > 100) percent = 100;
  return (int)percent;
}

void beginSoilRead(unsigned long now) {
  digitalWrite(SOIL_POWER_PIN, HIGH);
  soilPowerStartedAt = now;
  lastSoilReadStartedAt = now;
  soilReadStarted = true;
  soilReadState = SOIL_SETTLING;
}

bool linked(unsigned long now) {
  return commandReceived && !timeReached(now, lastCommandOkAt, LINK_TIMEOUT_MS);
}

void closeForSafety(unsigned long now) {
  if (!valveOpen) return;
  valveForced = true;
  if (remoteManual) manualBlocked = true;
  setValve(false, now);
}

void controlValve(unsigned long now) {
  // A faulty soil reading stops automatic watering only. In manual mode the
  // dashboard button stays in charge.
  if (sensorFault && !(linked(now) && remoteManual)) {
    closeForSafety(now);
    return;
  }
  // No time limit in manual: the pump runs until the dashboard switches it off.
  if (valveOpen && !(linked(now) && remoteManual) && timeReached(now, valveOpenedAt, MAX_OPEN_MS)) {
    closeForSafety(now);
    lockoutActive = true;
    lockoutStartedAt = now;
    return;
  }
  if (lockoutActive && timeReached(now, lockoutStartedAt, SOAK_MS)) {
    lockoutActive = false;
  }

  if (linked(now) && remoteManual) {
    if (!remotePumpOn) manualBlocked = false;
    setValve(remotePumpOn && !manualBlocked, now);
    return;
  }

  if (lockoutActive) return;
  int startPercent = linked(now) ? constrain((int)remoteDryThreshold, 10, STOP_PERCENT - 5)
                                 : START_PERCENT;
  if (!valveOpen && soilPercent < startPercent) {
    setValve(true, now);
  } else if (valveOpen && soilPercent >= STOP_PERCENT) {
    setValve(false, now);
  }
}

void finishSoilRead(unsigned long now) {
  unsigned long total = 0;
  for (uint8_t i = 0; i < SOIL_SAMPLE_COUNT; ++i) {
    total += analogRead(SOIL_PIN);
  }
  soilRaw = (int)(total / SOIL_SAMPLE_COUNT);
  digitalWrite(SOIL_POWER_PIN, LOW);
  soilReadState = SOIL_IDLE;

  sensorFault = (soilRaw >= FAULT_RAW);
  soilPercent = rawToPercent(soilRaw);
  controlValve(now);

  Serial.print(now);
  Serial.print(',');
  Serial.print(soilRaw);
  Serial.print(',');
  Serial.print(soilPercent);
  Serial.print(',');
  if (isnan(temperatureC)) Serial.print("--");
  else Serial.print(temperatureC, 1);
  Serial.print(',');
  if (isnan(humidityRH)) Serial.print("--");
  else Serial.print(humidityRH, 1);
  Serial.print(',');
  Serial.println(valveOpen ? "BUKA" : "TUTUP");
}

void updateDht(unsigned long now) {
  if (dhtReadStarted && !timeReached(now, lastDhtReadAt, SOIL_INTERVAL_MS)) return;
  lastDhtReadAt = now;
  dhtReadStarted = true;
  humidityRH = dht.readHumidity();
  temperatureC = dht.readTemperature();

  digitalWrite(LED_TEMP_PIN,
               (!isnan(temperatureC) && temperatureC >= HOT_C) ? HIGH : LOW);
  // Active-low blue LED: LOW turns it on.
  digitalWrite(LED_HUMIDITY_PIN,
               (!isnan(humidityRH) && humidityRH < DRY_AIR_RH) ? LOW : HIGH);
}

// Writes a row only when its text changes, so the display does not flicker.
void printRow(uint8_t row, const char *text) {
  static char shown[2][17] = {"", ""};
  char padded[17];
  snprintf(padded, sizeof(padded), "%-16s", text);
  if (strcmp(padded, shown[row]) == 0) return;
  strcpy(shown[row], padded);
  lcd.setCursor(0, row);
  lcd.print(padded);
}

// "Suhu:30C Tn: 42%", or "Tn: ERR" when the soil probe reads a fault
// "Udara: 70% TUTUP"
void updateLcd() {
  char line1[24];
  char line2[24];

  if (sensorFault && isnan(temperatureC)) {
    snprintf(line1, sizeof(line1), "Suhu:--C Tn: ERR");
  } else if (sensorFault) {
    snprintf(line1, sizeof(line1), "Suhu:%2dC Tn: ERR", (int)temperatureC);
  } else if (isnan(temperatureC)) {
    snprintf(line1, sizeof(line1), "Suhu:--C Tn:%3d%%", soilPercent);
  } else {
    snprintf(line1, sizeof(line1), "Suhu:%2dC Tn:%3d%%", (int)temperatureC, soilPercent);
  }

  if (isnan(humidityRH)) {
    snprintf(line2, sizeof(line2), "Udara: --%% %s", valveOpen ? "BUKA" : "TUTUP");
  } else {
    snprintf(line2, sizeof(line2), "Udara:%3d%% %s", (int)humidityRH, valveOpen ? "BUKA" : "TUTUP");
  }

  printRow(0, line1);
  printRow(1, line2);
}

bool beginRequest(const char *path) {
  if (!http.begin(client, String(SIRAMI_API_URL) + path)) return false;
  http.setTimeout(5000);
  http.addHeader("Content-Type", "application/json");
  if (strlen(SIRAMI_DEVICE_KEY) > 0) http.addHeader("X-Device-Key", SIRAMI_DEVICE_KEY);
  return true;
}

bool postJson(const char *path, JsonDocument &doc) {
  if (!beginRequest(path)) return false;
  String body;
  serializeJson(doc, body);
  int code = http.POST(body);
  http.end();
  if (code < 200 || code >= 300) Serial.printf("# POST %s -> HTTP %d\n", path, code);
  return code >= 200 && code < 300;
}

void fetchCommand() {
  if (!beginRequest("/device/command")) return;
  int code = http.GET();
  JsonDocument command;
  bool ok = code == HTTP_CODE_OK && !deserializeJson(command, http.getString());
  http.end();
  if (!ok) {
    Serial.printf("# GET /device/command -> HTTP %d\n", code);
    return;
  }
  remoteManual = strcmp(command["mode"] | "auto", "manual") == 0;
  remotePumpOn = command["pump_on"] | false;
  remoteDryThreshold = command["dry_threshold"] | (float)START_PERCENT;
  commandReceived = true;
  lastCommandOkAt = millis();
}

void sendReport() {
  if (isnan(temperatureC) || isnan(humidityRH)) return;
  JsonDocument report;
  // A faulty soil probe is sent as null, so the air readings still get through.
  if (sensorFault) report["soil_moisture"] = nullptr;
  else report["soil_moisture"] = soilPercent;
  report["temperature"] = temperatureC;
  report["air_humidity"] = humidityRH;
  report["self_controlled"] = true;
  postJson("/sensor", report);
}

void sendValveState() {
  JsonDocument report;
  report["open"] = valveOpen;
  report["forced"] = valveForced;
  if (postJson("/device/valve", report)) valveReportPending = false;
}

// Takes turns between the saved networks while disconnected.
void keepOnline() {
  static bool useSecond = false;
  if (WiFi.status() == WL_CONNECTED) return;
  bool second = useSecond && strlen(WIFI_SSID_2) > 0;
  Serial.printf("# connecting to WiFi \"%s\"\n", second ? WIFI_SSID_2 : WIFI_SSID);
  WiFi.begin(second ? WIFI_SSID_2 : WIFI_SSID, second ? WIFI_PASSWORD_2 : WIFI_PASSWORD);
  useSecond = !useSecond;
}

// One request per loop pass, so the sensors and valve are never held up long.
void syncDashboard(unsigned long now) {
  static unsigned long wifiAt = 0, commandAt = 0, reportAt = 0;
  if (timeReached(now, wifiAt, WIFI_RETRY_MS)) {
    wifiAt = now;
    keepOnline();
  }
  if (WiFi.status() != WL_CONNECTED) return;

  if (timeReached(now, commandAt, COMMAND_INTERVAL_MS)) {
    commandAt = now;
    fetchCommand();
  } else if (commandReceived && valveReportPending) {
    sendValveState();
  } else if (commandReceived && timeReached(now, reportAt, REPORT_INTERVAL_MS)) {
    reportAt = now;
    sendReport();
  }
}

void setup() {
  Serial.begin(115200);

  pinMode(SOIL_POWER_PIN, OUTPUT);
  digitalWrite(SOIL_POWER_PIN, LOW);
  pinMode(LED_TEMP_PIN, OUTPUT);
  digitalWrite(LED_TEMP_PIN, LOW);
  pinMode(LED_HUMIDITY_PIN, OUTPUT);
  digitalWrite(LED_HUMIDITY_PIN, HIGH); // Active-low LED off

  // Set the off level before the pin becomes an output, so the pump stays off.
  writeRelay(false);
  pinMode(RELAY_PIN, OUTPUT);
  valveOpen = false;

  dht.begin();
  Wire.begin(LCD_SDA_PIN, LCD_SCL_PIN);
  lcd.init();
  lcd.backlight();
  lcd.clear();
  updateLcd();

  WiFi.mode(WIFI_STA);
  // No certificate validation, same shortcut as the other course sketches.
  client.setInsecure();
  client.setBufferSizes(1024, 512);
  http.setReuse(true);
  keepOnline();
}

void loop() {
  unsigned long now = millis();

  if (valveOpen && timeReached(now, valveOpenedAt, MAX_OPEN_MS)) {
    controlValve(now);
  }
  // A dashboard switch should not wait for the next soil reading.
  if (soilReadStarted && linked(now) && remoteManual) controlValve(now);

  updateDht(now);

  if (soilReadState == SOIL_IDLE &&
      (!soilReadStarted || timeReached(now, lastSoilReadStartedAt, SOIL_INTERVAL_MS))) {
    beginSoilRead(now);
  }

  if (soilReadState == SOIL_SETTLING &&
      timeReached(now, soilPowerStartedAt, SOIL_SETTLE_MS)) {
    finishSoilRead(now);
    now = millis();
  }

  updateLcd();
  syncDashboard(millis());
}
