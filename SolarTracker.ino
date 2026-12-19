#include <Arduino.h>
#include <Wire.h>
#include <WiFi.h>
#include <WebServer.h>
#include <Adafruit_GFX.h>
#include <Adafruit_SH110X.h>  // Install Adafruit SH110X in Library Manager
#include "dashboard.h"

// Solar_Tracker_Connected_Breadboard: the circled numbers below are wire labels.
constexpr int LDR_A = 4;      // Wire 23: B12 to pin 4
constexpr int LDR_B = 5;      // Wire 29: B13 to pin 5
constexpr int SERVO = 6;      // Wire 46: SG90 orange signal
constexpr int GREEN_LED = 7;  // Wire 33: A17 to pin 7
constexpr int SDA_PIN = 8;    // Wire 15: A8; INA219 and OLED share row 8
constexpr int SCL_PIN = 9;    // Wire 18: A9; INA219 and OLED share row 9
// The white LED is wired to the panel. It has no GPIO assignment.
constexpr uint8_t INA_ADDRESS = 0x40;
constexpr int DIRECTION = 1;       // Set to -1 if the panel turns away.
constexpr int BALANCE_OFFSET = 0;  // A minus B under equal light.
constexpr int DARK_LEVEL = 300, MIN_DEADBAND = 90;
constexpr int MIN_ANGLE = 0, MAX_ANGLE = 75;
// One degree per update. Smaller intervals give quicker movement.
constexpr uint32_t FAST_STEP_MS = 30;   // Large light difference, ~33 deg/s
constexpr uint32_t FINE_STEP_MS = 100;  // Near balance, 10 deg/s
uint32_t trackIntervalMs = FINE_STEP_MS;
constexpr bool CENTER_ONLY = false;  // true holds the midpoint of the allowed range (37 degrees).
constexpr float SHUNT_OHMS = 0.1f;   // R100 marking on the INA219.
constexpr float ZERO_MA = 0.0f;      // Signed reading with the solar load unplugged.
const char* AP_NAME = "SolarTracker-S3";
const char* AP_KEY = "sunlight32";

WebServer server(80);
// 4-pin I2C SH1106 / SH1106G, 128 x 64, no separate reset line.
Adafruit_SH1106G screen(128, 64, &Wire, -1);
char displayReport[440];
int a = 0, b = 0, angle = CENTER_ONLY ? (MIN_ANGLE + MAX_ANGLE) / 2 : MIN_ANGLE;
bool valid = false, generating = false, pwmOK = false, screenOK = false;
bool inaConfigured = false, priorValid = false;
const char* tracking = "Starting";
float volts = 0, milliamps = 0, powerMW = 0, previousEnergyPowerMW = 0;
double energyMWh = 0;
uint32_t previousSample = 0, bootTime = 0, lastTrack = 0, lastRead = 0, lastDraw = 0;

bool responds(uint8_t address) {
  Wire.beginTransmission(address);
  return Wire.endTransmission() == 0;
}

void beginDisplay() {
  delay(250);  // Let the display power up before probing the shared I2C bus.
  const bool at3C = responds(0x3C);
  const bool at3D = responds(0x3D);
  const bool at27 = responds(0x27); // Probe only. Never send OLED commands here.
  const bool at40 = responds(INA_ADDRESS);
  const uint8_t address = at3C ? 0x3C : (at3D ? 0x3D : 0);
  screenOK = address && screen.begin(address, false);
  if (screenOK) {
    screen.clearDisplay();
    screen.setTextSize(1);
    screen.setTextColor(SH110X_WHITE);
    screen.setTextWrap(false);
    screen.setCursor(0, 0);
    screen.println("Solar Tracker");
    screen.printf("SH1106 at 0x%02X\n", unsigned(address));
    screen.println("Starting");
    screen.display();
  }
  const char* status = screenOK ? "Driver initialized" :
      (address ? "Driver initialization failed" : "No OLED address responded");
  snprintf(displayReport, sizeof(displayReport),
      "Solar Tracker - I2C at startup\nSDA GPIO %d, SCL GPIO %d\n"
      "Driver SH1106G, 128 x 64\n0x3C  %s\n0x3D  %s\n"
      "0x27  %s (probe only)\n0x40  %s (meter)\n"
      "Selected address  %s\n%s\n%s\n",
      SDA_PIN, SCL_PIN, at3C ? "yes" : "no", at3D ? "yes" : "no",
      at27 ? "yes" : "no", at40 ? "yes" : "no",
      at3C ? "0x3C" : (at3D ? "0x3D" : "none"), status,
      screenOK ? "If text is garbled, check the module controller and resolution." :
      "Check the module type, power and pin labels. Restart after changes.");
  Serial.print(displayReport);
}

bool configureMeter() {
  // 16 V bus, +/-40 mV shunt, 12-bit conversion, continuous shunt + bus.
  Wire.beginTransmission(INA_ADDRESS);
  Wire.write(0x00);
  Wire.write(0x01);
  Wire.write(0x9F);
  return Wire.endTransmission() == 0;
}

bool readRegister(uint8_t reg, uint16_t &result) {
  Wire.beginTransmission(INA_ADDRESS);
  Wire.write(reg);
  if (Wire.endTransmission(false) != 0) return false;
  if (Wire.requestFrom(INA_ADDRESS, (uint8_t)2) != 2) return false;
  result = (uint16_t(Wire.read()) << 8);
  result |= uint16_t(Wire.read());
  return true;
}

void samplePower(uint32_t now) {
  valid = false;
  uint16_t shunt = 0, bus = 0;
  if (!inaConfigured) {
    inaConfigured = configureMeter();
    // First conversion must finish before we report a sample.
  } else if (readRegister(0x01, shunt) && readRegister(0x02, bus)) {
    const float shuntV = int16_t(shunt) * 0.000010f;
    volts = (bus >> 3) * 0.004f + shuntV;
    milliamps = shuntV * 1000.0f / SHUNT_OHMS - ZERO_MA;
    valid = true;
  } else {
    inaConfigured = false; // Reconfigure after reconnection.
  }
  if (valid) {
    // Instantaneous power from panel-terminal voltage and signed load current.
    powerMW = volts * milliamps;  // volts times milliamps gives milliwatts
    // Session energy counts forward production above the small-current noise floor.
    const float energyPowerMW = milliamps >= 1.2f ? max(0.0f, powerMW) : 0.0f;
    if (milliamps >= 2.5f) generating = true;
    if (milliamps <= 1.5f) generating = false;
    uint32_t elapsed = now - previousSample;
    if (priorValid && elapsed <= 1500) {
      energyMWh += (previousEnergyPowerMW + energyPowerMW) * 0.5 * elapsed / 3600000.0;
    }
    previousEnergyPowerMW = energyPowerMW;
    previousSample = now;
  } else {
    generating = false;
  }
  priorValid = valid;
  digitalWrite(GREEN_LED, generating ? HIGH : LOW);
}

const char* outputState() {
  if (!valid) return "Meter offline";
  if (milliamps < -1.5f) return "Check polarity";
  return generating ? "Generating" : "Low output";
}

void writeAngle() {
  angle = constrain(angle, MIN_ANGLE, MAX_ANGLE);
  // 50 Hz gives a 20,000 us period. These conservative pulse widths suit initial tests.
  uint32_t pulseUs = 1000 + (angle * 1000L) / 180;
  ledcWrite(SERVO, (pulseUs * 16384UL + 10000UL) / 20000UL);
}

int averageADC(int pin) {
  uint32_t sum = 0;
  analogRead(pin);
  for (int i = 0; i < 8; i++) sum += analogRead(pin);
  return sum / 8;
}

void trackLight(uint32_t now) {
  a = averageADC(LDR_A);
  b = averageADC(LDR_B);
  const int difference = a - b - BALANCE_OFFSET;
  const int tolerance = max(MIN_DEADBAND, (a + b) / 40);
  // Follow a moving light quickly, then slow down as the two readings converge.
  trackIntervalMs = abs(difference) > 3 * tolerance ? FAST_STEP_MS : FINE_STEP_MS;
  if (!pwmOK) tracking = "PWM error";
  else if (CENTER_ONLY) tracking = "Centering";
  else if (now - bootTime < 4000) tracking = "Starting";
  else if (max(a, b) < DARK_LEVEL) tracking = "Dark - hold";
  else if (min(a, b) > 4000) tracking = "Sensors saturated";
  else if (abs(difference) <= tolerance) tracking = "Balanced";
  else {
    int next = constrain(angle + (difference > 0 ? DIRECTION : -DIRECTION),
                         MIN_ANGLE, MAX_ANGLE);
    if (next == angle) tracking = "Travel limit";
    else {
      angle = next;
      writeAngle();
      tracking = difference > 0 ? "Toward A" : "Toward B";
    }
  }
}

void sendData() {
  char v[18] = "null", i[18] = "null", p[18] = "null";
  if (valid) {
    snprintf(v, sizeof(v), "%.3f", volts);
    snprintf(i, sizeof(i), "%.2f", milliamps);
    snprintf(p, sizeof(p), "%.2f", powerMW);
  }
  char json[400];
  snprintf(json, sizeof(json),
      "{\"volts\":%s,\"mA\":%s,\"mW\":%s,\"mWh\":%.3f,\"a\":%d,\"b\":%d,"
      "\"angle\":%d,\"tracking\":\"%s\",\"output\":\"%s\",\"uptime\":%lu}",
      v, i, p, energyMWh, a, b, angle, tracking, outputState(),
      (unsigned long)(millis() / 1000));
  server.sendHeader("Cache-Control", "no-store");
  server.send(200, "application/json", json);
}

void drawScreen() {
  if (!screenOK) return;
  screen.clearDisplay();
  screen.setCursor(0, 0);
  screen.println(outputState());
  if (valid) {
    screen.printf("Panel  %.2f V\nLoad   %.1f mA\nPower  %.1f mW\n", volts, milliamps, powerMW);
  } else {
    screen.print("Check INA219 at 0x40\n\n\n");
  }
  screen.printf("Energy %.2f mWh\nCmd    %d deg\n", energyMWh, angle);
  screen.println(tracking);
  screen.print(WiFi.softAPIP());
  screen.display();
}

void setup() {
  Serial.begin(115200);
  pinMode(GREEN_LED, OUTPUT);
  digitalWrite(GREEN_LED, LOW);
  analogReadResolution(12);
  analogSetPinAttenuation(LDR_A, ADC_11db);
  analogSetPinAttenuation(LDR_B, ADC_11db);
  Wire.begin(SDA_PIN, SCL_PIN, 100000);
  Wire.setTimeOut(35);
  beginDisplay();
  pwmOK = ledcAttach(SERVO, 50, 14);
  if (pwmOK) writeAngle();
  WiFi.mode(WIFI_AP);
  const IPAddress gateway(192, 168, 4, 1);
  WiFi.softAPConfig(gateway, gateway, IPAddress(255, 255, 255, 0));
  if (!WiFi.softAP(AP_NAME, AP_KEY)) Serial.println("Access point failed");
  server.on("/", HTTP_GET, []() {
    server.sendHeader("Cache-Control", "no-store");
    server.send_P(200, "text/html; charset=utf-8", DASHBOARD);
  });
  server.on("/api/status", HTTP_GET, sendData);
  server.on("/display", HTTP_GET, []() {
    server.sendHeader("Cache-Control", "no-store");
    server.send(200, "text/plain; charset=utf-8", displayReport);
  });
  server.begin();
  bootTime = millis();
  Serial.print("Open http://");
  Serial.println(WiFi.softAPIP());
  Serial.printf("OLED %s | servo PWM %s\n", screenOK ? "initialized" : "unavailable", pwmOK ? "ready" : "failed");
}

void loop() {
  server.handleClient();
  const uint32_t now = millis();
  if (now - lastTrack >= trackIntervalMs) { lastTrack = now; trackLight(now); }
  if (now - lastRead >= 250) { lastRead = now; samplePower(now); }
  if (now - lastDraw >= 1000) { lastDraw = now; drawScreen(); }
  delay(1);
}
