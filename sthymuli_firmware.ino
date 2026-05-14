#include <WiFi.h>
#include <WebServer.h>
#include <Wire.h>
#include <Adafruit_MCP23X17.h>
#include <SparkFunLSM6DS3.h>

// =========================
// WiFi AP
// =========================

const char* ssid = "sthymuli";
const char* password = "sthymuli";

WebServer server(80);

// =========================
// I2C
// =========================

#define I2C_SDA 48
#define I2C_SCL 47

Adafruit_MCP23X17 mcp;
LSM6DS3 imu(I2C_MODE, 0x6A);

bool i2c_ok = false;
bool mcp_ok = false;
bool imu_ok = false;

// =========================
// Pins
// =========================

#define IR_MODULATION_PIN  10
#define IR_ANALOG_PIN      11

// MCP mux pins (IMPORTANT: on MCP GPIO)
#define IR_S0 5
#define IR_S1 6
#define IR_S2 7

// MCP button pins
#define NORTH_BTN_A 8
#define NORTH_BTN_B 9
#define EAST_BTN_A  10
#define EAST_BTN_B  11
#define SOUTH_BTN_A 12
#define SOUTH_BTN_B 13
#define WEST_BTN_A  14
#define WEST_BTN_B  15

// =========================
// State
// =========================

static const int IR_CHANNELS = 8;
int irValues[IR_CHANNELS];
bool buttons[8];

uint32_t lastPoll = 0;
uint32_t lastIRToggle = 0;
bool irPwmState = false;

// =========================
// I2C check
// =========================

void checkI2C()
{
  Wire.beginTransmission(0x20);
  i2c_ok = (Wire.endTransmission() == 0);
}

// =========================
// MCP setup (CRITICAL FIX)
// =========================

void initMCP()
{
  mcp_ok = mcp.begin_I2C(0x20);
  if (!mcp_ok) return;

  // IR mux outputs
  mcp.pinMode(IR_S0, OUTPUT);
  mcp.pinMode(IR_S1, OUTPUT);
  mcp.pinMode(IR_S2, OUTPUT);

  // buttons inputs
  uint8_t pins[8] = {
    NORTH_BTN_A, NORTH_BTN_B,
    EAST_BTN_A,  EAST_BTN_B,
    SOUTH_BTN_A, SOUTH_BTN_B,
    WEST_BTN_A,  WEST_BTN_B
  };

  for (int i = 0; i < 8; i++)
  {
    mcp.pinMode(pins[i], INPUT_PULLUP);
  }
}

// =========================
// IMU safe init
// =========================

void initIMU()
{
  imu_ok = (imu.begin() == 0);
}

// =========================
// IR mux control (FIXED)
// =========================

void setIRChannel(uint8_t ch)
{
  mcp.digitalWrite(IR_S0, ch & 0x01);
  mcp.digitalWrite(IR_S1, (ch >> 1) & 0x01);
  mcp.digitalWrite(IR_S2, (ch >> 2) & 0x01);
}

// =========================
// MCP read
// =========================

void readMCP()
{
  if (!mcp_ok) return;

  uint8_t pins[8] = {
    NORTH_BTN_A, NORTH_BTN_B,
    EAST_BTN_A,  EAST_BTN_B,
    SOUTH_BTN_A, SOUTH_BTN_B,
    WEST_BTN_A,  WEST_BTN_B
  };

  for (int i = 0; i < 8; i++)
  {
    buttons[i] = !mcp.digitalRead(pins[i]);
  }
}

// =========================
// IMU read (safe, no fake OK)
// =========================

void readIMU()
{
  if (!imu_ok) return;

  float ax = imu.readFloatAccelX();
  if (isnan(ax)) imu_ok = false;
}

// =========================
// IR read (FIXED MULTIPLEXING)
// =========================

void readIR()
{
  if (!mcp_ok) return;

  for (int ch = 0; ch < IR_CHANNELS; ch++)
  {
    setIRChannel(ch);

    delayMicroseconds(80); // settle mux + ADC

    irValues[ch] = analogRead(IR_ANALOG_PIN);
  }
}

// =========================
// Web page
// =========================

String page()
{
  String html = "<html><head>";
  html += "<meta http-equiv='refresh' content='0.2'>";
  html += "</head><body>";

  html += "<h2>STHYMULI STATUS</h2>";

  html += "<p>I2C: ";
  html += (i2c_ok ? "OK" : "FAIL");
  html += "</p>";

  html += "<p>IMU: ";
  html += (imu_ok ? "OK" : "FAIL");
  html += "</p>";

  html += "<p>MCP: ";
  html += (mcp_ok ? "OK" : "FAIL");
  html += "</p>";

  html += "<h3>Buttons</h3>";

  const char* names[8] = {
    "N_A","N_B","E_A","E_B","S_A","S_B","W_A","W_B"
  };

  for (int i = 0; i < 8; i++)
  {
    html += names[i];
    html += ": ";
    html += (buttons[i] ? "1" : "0");
    html += "<br>";
  }

  html += "<h3>IR Raw ADC (muxed)</h3>";

  for (int i = 0; i < IR_CHANNELS; i++)
  {
    html += "CH";
    html += i;
    html += ": ";
    html += irValues[i];
    html += "<br>";
  }

  html += "</body></html>";
  return html;
}

// =========================
// Setup
// =========================

void setup()
{
  pinMode(6, OUTPUT);
  digitalWrite(6, HIGH); // PWR_ON latch

  pinMode(IR_MODULATION_PIN, OUTPUT);
  digitalWrite(IR_MODULATION_PIN, LOW);

  delay(100);

  WiFi.mode(WIFI_AP);
  WiFi.softAP(ssid, password);

  Wire.begin(I2C_SDA, I2C_SCL);
  Wire.setTimeOut(50);

  checkI2C();

  if (i2c_ok)
  {
    initMCP();
    initIMU();
  }

  server.on("/", []()
  {
    server.send(200, "text/html", page());
  });

  server.begin();
}

// =========================
// Loop
// =========================

void loop()
{
  server.handleClient();

  if (millis() - lastPoll > 50)
  {
    lastPoll = millis();

    checkI2C();
    readMCP();
    readIMU();
    readIR();

    // 1 Hz IR modulation
    if (millis() - lastIRToggle >= 500)
    {
      lastIRToggle = millis();
      irPwmState = !irPwmState;
      digitalWrite(IR_MODULATION_PIN, irPwmState);
    }
  }
}