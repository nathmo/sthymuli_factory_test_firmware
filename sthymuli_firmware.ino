#include <WiFi.h>
#include <WebServer.h>
#include <Wire.h>
#include <Adafruit_MCP23X17.h>
#include <SparkFunLSM6DS3.h>

#include <math.h>
#include <cstdarg>
#include "driver/i2s.h"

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

// MCP pin tracking (for web control)
// outputs: IR_S0, IR_S1, IR_S2, and any user-defined outputs
// inputs: button pins
#define MCP_OUTPUT_COUNT 3
#define MCP_INPUT_COUNT 8
static const uint8_t mcpOutputPins[MCP_OUTPUT_COUNT] = {IR_S0, IR_S1, IR_S2};
static const uint8_t mcpInputPins[MCP_INPUT_COUNT] = {NORTH_BTN_A, NORTH_BTN_B, EAST_BTN_A, EAST_BTN_B, SOUTH_BTN_A, SOUTH_BTN_B, WEST_BTN_A, WEST_BTN_B};
bool mcpOutputState[MCP_OUTPUT_COUNT] = {false, false, false};

// =========================
// State
// =========================

static const int IR_CHANNELS = 8;
int irValues[IR_CHANNELS];
bool buttons[8];
int irRawAdc = 0;
uint8_t muxChannel = 0;
bool irModEnabled = false;

// Goertzel config
const int GOERTZEL_SAMPLES = 64; // samples per channel for Goertzel
int16_t goertzelBuf[IR_CHANNELS][GOERTZEL_SAMPLES];
float goertzelVal[IR_CHANNELS];

// PWM frequency (change in code between 1 and 1000 Hz)
const int PWM_FREQUENCY_HZ = 500;

// I2S / audio
#define I2S_BCK_PIN 12 // IO12 = I2S_SCLK
#define I2S_WS_PIN  13 // IO13 = I2S_LCLK
#define I2S_DIN_PIN 14 // IO14 = I2S_DSIN
#define I2S_DOUT_PIN 15 // IO15 = I2S_DOUT
#define I2S_MCLK_PIN 16 // IO16 = I2S_MCLK

volatile bool tonePlaying = false;
volatile float toneFrequency = 440.0f;

// audio task state
static const int AUDIO_SAMPLE_RATE = 44100;
static const int AUDIO_BUF_SAMPLES = 512;

// IMU data (LSM6DS3)
float imu_ax = 0.0f, imu_ay = 0.0f, imu_az = 0.0f;
float imu_gx = 0.0f, imu_gy = 0.0f, imu_gz = 0.0f;
static const uint8_t LSM6DS3_ADDR = 0x6A;
static const uint8_t LSM6DS3_WHO_AM_I = 0x0F;
static const uint8_t LSM6DS3_CTRL1_XL = 0x10;
static const uint8_t LSM6DS3_CTRL2_G = 0x11;
static const uint8_t LSM6DS3_OUTX_L_G = 0x22;
static const uint8_t LSM6DS3_OUTX_L_XL = 0x28;

uint32_t lastPoll = 0;
uint32_t lastIRToggle = 0;
bool irPwmState = false;

// Serial log buffer (for web UI)
#define SERIAL_LOG_SIZE 512
#define SERIAL_LOG_LINES 100
char serialLogBuf[SERIAL_LOG_SIZE];
int serialLogPos = 0;
String serialLogLines[SERIAL_LOG_LINES];
int serialLogIdx = 0;
int serialLogCount = 0;

void logSerial(const char* msg)
{
  // Add to circular line buffer
  if (serialLogCount < SERIAL_LOG_LINES) serialLogCount++;
  serialLogLines[serialLogIdx] = String(msg);
  serialLogIdx = (serialLogIdx + 1) % SERIAL_LOG_LINES;
  Serial.println(msg);
}

void logSerialF(const char* fmt, ...)
{
  char buf[256];
  va_list args;
  va_start(args, fmt);
  vsnprintf(buf, sizeof(buf), fmt, args);
  va_end(args);
  logSerial(buf);
}

void checkI2C()
{
  // quick check for expected device
  Wire.beginTransmission(0x20);
  i2c_ok = (Wire.endTransmission() == 0);
}

// full I2C bus scan and return list as a String
String scanI2C()
{
  String found = "";
  for (uint8_t addr = 1; addr < 127; addr++)
  {
    Wire.beginTransmission(addr);
    uint8_t err = Wire.endTransmission();
    if (err == 0)
    {
      if (found.length()) found += ",";
      char buf[8];
      sprintf(buf, "0x%02X", addr);
      found += buf;
      Serial.print("I2C device found at ");
      Serial.println(buf);
    }
  }
  return found;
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
// ES8374 Audio Codec Init
// =========================
#define ES8374_ADDR 0x11

void initES8374()
{
  logSerial("ES8374: Initializing audio codec...");
  
  // Check if device responds
  Wire.beginTransmission(ES8374_ADDR);
  uint8_t err = Wire.endTransmission();
  if (err != 0) {
    logSerialF("ES8374: No device at 0x%02X (err=%d)", ES8374_ADDR, err);
    return;
  }
  logSerial("ES8374: Device detected");
  
  // Reset
  Wire.beginTransmission(ES8374_ADDR);
  Wire.write(0x00); // reg 0x00
  Wire.write(0x1F); // reset value
  Wire.endTransmission();
  delay(20);
  
  // System clock divider
  Wire.beginTransmission(ES8374_ADDR);
  Wire.write(0x01);
  Wire.write(0x00);
  Wire.endTransmission();
  
  // I2S interface config (reg 0x02): I2S, 16-bit
  Wire.beginTransmission(ES8374_ADDR);
  Wire.write(0x02);
  Wire.write(0x00); // I2S format
  Wire.endTransmission();
  
  // I2S sample rate (reg 0x03): 44.1kHz
  Wire.beginTransmission(ES8374_ADDR);
  Wire.write(0x03);
  Wire.write(0x10); // 44.1kHz config
  Wire.endTransmission();
  
  // ADC/DAC clock divider (reg 0x04)
  Wire.beginTransmission(ES8374_ADDR);
  Wire.write(0x04);
  Wire.write(0x10);
  Wire.endTransmission();
  
  // Power up sequence - Analog power (reg 0x19)
  Wire.beginTransmission(ES8374_ADDR);
  Wire.write(0x19);
  Wire.write(0x80); // PDMIXL enable
  Wire.endTransmission();
  delay(10);
  
  // DAC power (reg 0x1A)
  Wire.beginTransmission(ES8374_ADDR);
  Wire.write(0x1A);
  Wire.write(0x80); // PDAC enable
  Wire.endTransmission();
  delay(10);
  
  // I2S enable (reg 0x1B)
  Wire.beginTransmission(ES8374_ADDR);
  Wire.write(0x1B);
  Wire.write(0x80); // I2S enable
  Wire.endTransmission();
  
  // DAC mute (reg 0x37): unmute
  Wire.beginTransmission(ES8374_ADDR);
  Wire.write(0x37);
  Wire.write(0x00); // unmute
  Wire.endTransmission();
  
  // DAC volume (reg 0x38): max volume
  Wire.beginTransmission(ES8374_ADDR);
  Wire.write(0x38);
  Wire.write(0xFF); // max DAC volume
  Wire.endTransmission();
  
  delay(50);
  logSerial("ES8374: Initialized");
}

// =========================
// IMU direct I2C read (LSM6DS3)
// =========================

uint8_t readIMUReg(uint8_t reg)
{
  // Write register address
  Wire.beginTransmission(LSM6DS3_ADDR);
  Wire.write(reg);
  uint8_t err = Wire.endTransmission(false); // repeated START
  if (err != 0) {
    char buf[64];
    snprintf(buf, sizeof(buf), "readIMUReg: write err=%d", err);
    logSerial(buf);
    return 0xFF;
  }
  
  // Read 1 byte
  uint8_t nRead = Wire.requestFrom(LSM6DS3_ADDR, (uint8_t)1, (uint8_t)true);
  if (nRead < 1) {
    logSerial("readIMUReg: no data available");
    return 0xFF;
  }
  uint8_t val = Wire.read();
  char buf[64];
  snprintf(buf, sizeof(buf), "readIMUReg(0x%02X) -> 0x%02X", reg, val);
  logSerial(buf);
  return val;
}

// Alternative: read multiple bytes in sequence to bypass repeated START issues
uint8_t readIMURegs(uint8_t startReg, uint8_t* buffer, uint8_t len)
{
  // Write starting register address
  Wire.beginTransmission(LSM6DS3_ADDR);
  Wire.write(startReg);
  uint8_t err = Wire.endTransmission(false);
  if (err != 0) return 0;
  
  // Request multiple bytes - LSM6DS3 auto-increments
  uint8_t nRead = Wire.requestFrom(LSM6DS3_ADDR, len, (uint8_t)true);
  if (nRead != len) {
    char buf[64];
    snprintf(buf, sizeof(buf), "readIMURegs: requested %d, got %d", len, nRead);
    logSerial(buf);
    return 0;
  }
  
  for (int i = 0; i < len; i++) {
    buffer[i] = Wire.read();
  }
  return len;
}

void writeIMUReg(uint8_t reg, uint8_t val)
{
  Wire.beginTransmission(LSM6DS3_ADDR);
  Wire.write(reg);
  Wire.write(val);
  Wire.endTransmission();
}

void readIMUData()
{
  // Read 12 bytes starting from OUTX_L_G (0x22) - includes gyro XYZ and accel XYZ
  uint8_t regs[12];
  uint8_t nRead = readIMURegs(LSM6DS3_OUTX_L_G, regs, 12);
  if (nRead != 12) {
    return;
  }
  
  // Assemble 16-bit values from low/high bytes
  int16_t gx_raw = regs[0] | (regs[1] << 8);
  int16_t gy_raw = regs[2] | (regs[3] << 8);
  int16_t gz_raw = regs[4] | (regs[5] << 8);
  int16_t ax_raw = regs[6] | (regs[7] << 8);
  int16_t ay_raw = regs[8] | (regs[9] << 8);
  int16_t az_raw = regs[10] | (regs[11] << 8);
  
  imu_gx = (float)gx_raw * 0.035f;
  imu_gy = (float)gy_raw * 0.035f;
  imu_gz = (float)gz_raw * 0.035f;
  imu_ax = (float)ax_raw * 0.000061f;
  imu_ay = (float)ay_raw * 0.000061f;
  imu_az = (float)az_raw * 0.000061f;
  
  if (!imu_ok) { imu_ok = true; logSerial("IMU data read OK"); }
}

void initIMU()
{
  logSerial("IMU init: reading registers 0x0E-0x10 in burst...");
  
  uint8_t regs[3];
  uint8_t nRead = readIMURegs(0x0E, regs, 3);
  if (nRead != 3) {
    logSerial("Failed to read register burst");
    imu_ok = false;
    return;
  }
  
  char buf[128];
  snprintf(buf, sizeof(buf), "Burst read: 0x0E=0x%02X, 0x0F=0x%02X, 0x10=0x%02X", regs[0], regs[1], regs[2]);
  logSerial(buf);
  
  // WHO_AM_I check: should be 0x69, but if we get 0x6A (address), try anyway
  if (regs[1] != 0x69) {
    snprintf(buf, sizeof(buf), "WARNING: WHO_AM_I is 0x%02X (expected 0x69), continuing anyway...", regs[1]);
    logSerial(buf);
  }
  
  // Try to enable the device anyway - write control registers
  writeIMUReg(LSM6DS3_CTRL1_XL, 0x80);
  delay(10);
  writeIMUReg(LSM6DS3_CTRL2_G, 0x80);
  delay(10);
  
  // Try to read actual sensor data to verify device is working
  delay(50); // wait for first data
  uint8_t sensorData[12];
  uint8_t nSensor = readIMURegs(LSM6DS3_OUTX_L_G, sensorData, 12);
  
  if (nSensor == 12) {
    int16_t gx = sensorData[0] | (sensorData[1] << 8);
    int16_t gy = sensorData[2] | (sensorData[3] << 8);
    int16_t gz = sensorData[4] | (sensorData[5] << 8);
    int16_t ax = sensorData[6] | (sensorData[7] << 8);
    int16_t ay = sensorData[8] | (sensorData[9] << 8);
    int16_t az = sensorData[10] | (sensorData[11] << 8);
    
    snprintf(buf, sizeof(buf), "Sensor data: GX=%d GY=%d GZ=%d AX=%d AY=%d AZ=%d", gx, gy, gz, ax, ay, az);
    logSerial(buf);
    
    imu_ok = true;
    logSerial("LSM6DS3 initialized (sensor data valid)");
  } else {
    imu_ok = false;
    logSerial("LSM6DS3 failed: could not read sensor data");
  }
}

// =========================
// IR mux control (FIXED)
// =========================

void setIRChannel(uint8_t ch)
{
  ch &= 0x07;
  muxChannel = ch;
  mcpOutputState[0] = (ch & 0x01) != 0;
  mcpOutputState[1] = (ch & 0x02) != 0;
  mcpOutputState[2] = (ch & 0x04) != 0;
  if (!mcp_ok) return;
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
// MCP pin control (for web interface)
// =========================

void toggleMCPPin(uint8_t pin)
{
  if (!mcp_ok) return;
  
  // find pin in output list
  for (int i = 0; i < MCP_OUTPUT_COUNT; i++)
  {
    if (mcpOutputPins[i] == pin)
    {
      mcpOutputState[i] = !mcpOutputState[i];
      mcp.digitalWrite(pin, mcpOutputState[i]);
      return;
    }
  }
}

void getMCPPinStates(String& outJson)
{
  outJson = "{\"outputs\":[";
  for (int i = 0; i < MCP_OUTPUT_COUNT; i++)
  {
    if (i > 0) outJson += ",";
    outJson += "{\"pin\":" + String(mcpOutputPins[i]) + ",\"val\":" + String(mcpOutputState[i] ? 1 : 0) + "}";
  }
  outJson += "],\"inputs\":[";
  for (int i = 0; i < MCP_INPUT_COUNT; i++)
  {
    if (i > 0) outJson += ",";
    uint8_t pin = mcpInputPins[i];
    bool val = mcp_ok ? !mcp.digitalRead(pin) : false;
    outJson += "{\"pin\":" + String(pin) + ",\"val\":" + String(val ? 1 : 0) + "}";
  }
  outJson += "]}";
}

// =========================
// IMU read
// =========================

void readIMU()
{
  readIMUData();
}

// =========================
// IR read (FIXED MULTIPLEXING)
// =========================

void readIR()
{
  if (!mcp_ok) return;

  setIRChannel(muxChannel);
  delayMicroseconds(80); // settle mux + ADC
  irRawAdc = analogRead(IR_ANALOG_PIN);
  irValues[muxChannel] = irRawAdc;
}

// =========================
// Web page
// =========================

String page()
{
  // Single-page UI with one IR raw ADC plot and manual controls
  String html = "<!doctype html><html><head>";
  html += "<meta name=\"viewport\" content=\"width=device-width,initial-scale=1\">";
  html += "<style>body{font-family:Arial,Helvetica,sans-serif;margin:12px;}header{display:flex;align-items:center;gap:12px;}h2{margin:0} .grid{display:grid;grid-template-columns:repeat(2,1fr);gap:12px;} .card{padding:10px;border-radius:6px;border:1px solid #ddd;background:#fff;} canvas{width:100%;height:180px} button{margin:2px;padding:6px 10px} .chip{display:inline-block;padding:2px 8px;border-radius:12px;background:#f0f0f0;margin-left:8px}</style>";
  html += "<script src=\"https://cdn.jsdelivr.net/npm/chart.js\"></script>";
  html += "</head><body>";
  html += "<header><h2>STHYMULI STATUS</h2><div style=\"margin-left:auto\">PWM:" + String(PWM_FREQUENCY_HZ) + " Hz</div></header>";
  html += "<div class=\"grid\">";
  html += "<div class=\"card\"><h3>I2C Devices</h3><div id=\"i2c\">scanning...</div></div>";
  html += "<div class=\"card\"><h3>Health</h3><div id=\"health\"></div></div>";
  html += "<div class=\"card\"><h3>IMU (6-axis)</h3><div id=\"imu\">loading...</div></div>";
  html += "<div class=\"card\"><h3>IR Modulation</h3><div>State: <span id=\"irmod\">OFF</span></div><button onclick=\"setIrMod(1)\">ON</button><button onclick=\"setIrMod(0)\">OFF</button><button onclick=\"toggleIrMod()\">TOGGLE</button></div>";
  html += "</div>";
  html += "<h3>Buttons</h3><div class=\"grid\">";
  for (int i = 0; i < IR_CHANNELS; i++) html += "<div class=\"card\" id=\"btn" + String(i) + "\">CH" + String(i) + "</div>";
  html += "</div>";

  html += "<h3>MUX Control</h3><div class=\"grid\">";
  html += "<div class=\"card\"><h4>S0 / S1 / S2</h4><div>S0: <span id=\"s0\">0</span> <button onclick=\"setMuxBit(0,0)\">0</button><button onclick=\"setMuxBit(0,1)\">1</button></div><div>S1: <span id=\"s1\">0</span> <button onclick=\"setMuxBit(1,0)\">0</button><button onclick=\"setMuxBit(1,1)\">1</button></div><div>S2: <span id=\"s2\">0</span> <button onclick=\"setMuxBit(2,0)\">0</button><button onclick=\"setMuxBit(2,1)\">1</button></div><div>Channel: <span id=\"muxch\">0</span></div></div>";
  html += "<div class=\"card\"><h4>Quick Channel Select</h4>";
  for (int ch = 0; ch < 8; ch++) html += "<button onclick=\"setMuxChannel(" + String(ch) + ")\">CH" + String(ch) + "</button>";
  html += "</div>";
  html += "</div>";

  html += "<h3>IR Analog Raw ADC <span class=\"chip\" id=\"rawv\">0</span></h3>";
  html += "<div class=\"card\"><canvas id=\"irraw\" width=\"800\" height=\"220\"></canvas></div>";

  // Play notes UI
  html += "<h3>Play Notes</h3><div class=\"grid\">";
  html += "<div class=\"card\"><button onmousedown=\"startTone(261.63)\" onmouseup=\"stopTone()\" ontouchstart=\"startTone(261.63)\" ontouchend=\"stopTone()\">C4</button></div>";
  html += "<div class=\"card\"><button onmousedown=\"startTone(293.66)\" onmouseup=\"stopTone()\" ontouchstart=\"startTone(293.66)\" ontouchend=\"stopTone()\">D4</button></div>";
  html += "<div class=\"card\"><button onmousedown=\"startTone(329.63)\" onmouseup=\"stopTone()\" ontouchstart=\"startTone(329.63)\" ontouchend=\"stopTone()\">E4</button></div>";
  html += "<div class=\"card\"><button onmousedown=\"startTone(349.23)\" onmouseup=\"stopTone()\" ontouchstart=\"startTone(349.23)\" ontouchend=\"stopTone()\">F4</button></div>";
  html += "<div class=\"card\"><button onmousedown=\"startTone(392.00)\" onmouseup=\"stopTone()\" ontouchstart=\"startTone(392.00)\" ontouchend=\"stopTone()\">G4</button></div>";
  html += "<div class=\"card\"><button onmousedown=\"startTone(440.00)\" onmouseup=\"stopTone()\" ontouchstart=\"startTone(440.00)\" ontouchend=\"stopTone()\">A4</button></div>";
  html += "<div class=\"card\"><button onmousedown=\"startTone(493.88)\" onmouseup=\"stopTone()\" ontouchstart=\"startTone(493.88)\" ontouchend=\"stopTone()\">B4</button></div>";
  html += "<div class=\"card\"><button onmousedown=\"startTone(523.25)\" onmouseup=\"stopTone()\" ontouchstart=\"startTone(523.25)\" ontouchend=\"stopTone()\">C5</button></div>";
  html += "</div>";

  // Serial Monitor UI
  html += "<h3>Serial Monitor</h3>";
  html += "<div id=\"serial\" style=\"background:#000;color:#0f0;font-family:monospace;padding:10px;height:300px;overflow-y:auto;border:1px solid #333;white-space:pre-wrap;word-wrap:break-word;\"></div>";

  // client JS: poll /status and update charts (use raw string for safety)
  const char* jsPart = R"JS(
let rawBuf=[];
const rawChart=new Chart(document.getElementById('irraw').getContext('2d'),{
  type:'line',
  data:{labels:[],datasets:[{label:'IR_ANALOG raw ADC',data:[],borderColor:'#e4572e',tension:0.15,pointRadius:0}]},
  options:{animation:false,scales:{x:{display:false},y:{beginAtZero:true,max:4095}}}
});
function shiftPush(arr,v,maxlen){arr.push(v);while(arr.length>maxlen) arr.shift();}
function toggleMCP(pin){fetch('/mcppin?pin='+pin+'&toggle=1');}
function setMuxChannel(ch){fetch('/muxctl?ch='+ch).catch(e=>console.log('muxctl err',e));}
function setMuxBit(bit,val){fetch('/muxctl?bit='+bit+'&val='+val).catch(e=>console.log('muxctl err',e));}
function setIrMod(on){fetch('/irmod?on='+on).catch(e=>console.log('irmod err',e));}
function toggleIrMod(){fetch('/irmod?toggle=1').catch(e=>console.log('irmod err',e));}
function updateUI(js){
  document.getElementById('i2c').innerText=(js.i2c.length?js.i2c.join(', '):'none');
  document.getElementById('health').innerText='I2C:'+js.i2c_ok+' MCP:'+js.mcp_ok+' IMU:'+js.imu_ok;
  document.getElementById('imu').innerText='Accel: ('+js.ax.toFixed(2)+', '+js.ay.toFixed(2)+', '+js.az.toFixed(2)+') g | Gyro: ('+js.gx.toFixed(2)+', '+js.gy.toFixed(2)+', '+js.gz.toFixed(2)+') dps';

  document.getElementById('s0').innerText=js.s0?1:0;
  document.getElementById('s1').innerText=js.s1?1:0;
  document.getElementById('s2').innerText=js.s2?1:0;
  document.getElementById('muxch').innerText=js.muxChannel;
  document.getElementById('irmod').innerText=js.irModEnabled?'ON':'OFF';

  for(let i=0;i<channels;i++){
    document.getElementById('btn'+i).innerText='CH'+i+': '+(js.buttons[i]?1:0);
  }

  document.getElementById('rawv').innerText=js.irRaw;
  shiftPush(rawBuf,{x:Date.now(),y:js.irRaw},120);
  rawChart.data.labels=rawBuf.map(d=>new Date(d.x).toLocaleTimeString());
  rawChart.data.datasets[0].data=rawBuf.map(d=>d.y);
  rawChart.update('none');
}
function startTone(freq){
  console.log('startTone called with freq=' + freq);
  fetch('/tone?freq='+freq).then(r=>r.text()).then(t=>{console.log('Tone response: '+t);}).catch(e=>{console.log('Tone error: '+e);});
} 
function stopTone(){
  console.log('stopTone called');
  fetch('/tone?off=1').then(r=>r.text()).then(t=>{console.log('Stop response: '+t);}).catch(e=>{console.log('Stop error: '+e);});
} 
function updateSerial(){
  fetch('/seriallog').then(r=>r.json()).then(logs=>{
    let div=document.getElementById('serial');
    if(logs.length>0) console.log('Serial update: '+logs.length+' lines');
    div.innerHTML=logs.map(l=>l.replace(/</g,'&lt;').replace(/>/g,'&gt;')).join('\n');
    div.scrollTop=div.scrollHeight;
  }).catch(e=>{console.log('Serial error: '+e);});
}
setInterval(()=>{fetch('/status').then(r=>r.json()).then(updateUI).catch(e=>console.log(e));},100);
setInterval(updateSerial,200);
)JS";
  html += String("<script>const channels=") + String(IR_CHANNELS) + String(";") + String(jsPart) + String("</script>");

  html += "</body></html>";
  return html;
}

// audio playback task
void playToneTask(void* pvParameters)
{
  const int BUF = AUDIO_BUF_SAMPLES;
  int16_t buffer[BUF * 2]; // stereo
  double phase = 0.0;
  bool wasPlaying = false;
  int bufferCount = 0;

  logSerial("Audio task started");
  while (1)
  {
    if (!tonePlaying)
    {
      if (wasPlaying) { 
        logSerialF("Tone stopped after %d buffers", bufferCount);
        wasPlaying = false;
        bufferCount = 0;
      }
      vTaskDelay(10 / portTICK_PERIOD_MS);
      continue;
    }
    
    if (!wasPlaying) { 
      logSerialF("Playing tone at %.0f Hz", toneFrequency); 
      wasPlaying = true;
      bufferCount = 0;
    }
    
    double phaseInc = 2.0 * M_PI * (double)toneFrequency / (double)AUDIO_SAMPLE_RATE;
    for (int i = 0; i < BUF; i++)
    {
      int16_t s = (int16_t)(sin(phase) * 30000.0); // max volume
      buffer[2 * i] = s;
      buffer[2 * i + 1] = s;
      phase += phaseInc;
      if (phase > 2.0 * M_PI) phase -= 2.0 * M_PI;
    }
    
    // Log first buffer contents for debugging
    if (bufferCount == 0) {
      char buf[128];
      snprintf(buf, sizeof(buf), "First buffer: [0]=0x%04X [1]=0x%04X [2]=0x%04X [511]=0x%04X", 
        (uint16_t)buffer[0], (uint16_t)buffer[2], (uint16_t)buffer[4], (uint16_t)buffer[BUF*2-1]);
      logSerial(buf);
    }
    
    size_t bytes_written = 0;
    esp_err_t ret = i2s_write(I2S_NUM_0, buffer, BUF * 2 * sizeof(int16_t), &bytes_written, portMAX_DELAY);
    
    if (ret != ESP_OK) { 
      logSerialF("I2S write error: %d (buf %d)", ret, bufferCount);
    }
    
    if (bytes_written != BUF * 2 * sizeof(int16_t)) {
      logSerialF("I2S partial write: %zu / %d bytes", bytes_written, BUF * 2 * (int)sizeof(int16_t));
    }
    
    bufferCount++;
    if (bufferCount % 100 == 0) {
      logSerialF("Audio: %d buffers written", bufferCount);
    }
  }
}

// =========================
// Setup
// =========================

void setup()
{
  Serial.begin(115200);
  delay(500);
  logSerial("\n=== STHYMULI BOOT ===");
  
  pinMode(6, OUTPUT);
  digitalWrite(6, HIGH); // PWR_ON latch

  pinMode(IR_MODULATION_PIN, OUTPUT);
  digitalWrite(IR_MODULATION_PIN, LOW);

  delay(100);

  WiFi.mode(WIFI_AP);
  WiFi.softAP(ssid, password);
  logSerial("WiFi AP started: sthymuli");

  Wire.begin(I2C_SDA, I2C_SCL);
  Wire.setTimeOut(100);
  Wire.setClock(400000); // 400kHz I2C clock
  delay(100);
  logSerial("I2C initialized");

  // scan and report I2C devices
  String devices = scanI2C();
  if (devices.length()) { i2c_ok = true; logSerialF("Devices found: %s", devices.c_str()); } 
  else { i2c_ok = false; logSerial("No I2C devices found"); }

  if (i2c_ok)
  {
    initMCP();
    delay(50);
    initES8374();
    delay(50);
    initIMU();
  }

  // serve UI
  server.on("/", []()
  {
    server.send(200, "text/html", page());
  });

  // status endpoint returns JSON for live updates
  server.on("/status", []()
  {
    String js = "{";
    js += "\"i2c\": [";
    // include scanned devices
    String devs = scanI2C();
    if (devs.length())
    {
      // devs is comma-separated like 0x20,0x68
      int start = 0;
      while (start < devs.length())
      {
        int comma = devs.indexOf(',', start);
        String token;
        if (comma == -1) { token = devs.substring(start); start = devs.length(); }
        else { token = devs.substring(start, comma); start = comma + 1; }
        js += "\"" + token + "\"";
        if (start < devs.length()) js += ",";
      }
    }
    js += "],";
    js += "\"i2c_ok\":" + String(i2c_ok ? "true" : "false") + ",";
    js += "\"mcp_ok\":" + String(mcp_ok ? "true" : "false") + ",";
    js += "\"imu_ok\":" + String(imu_ok ? "true" : "false") + ",";
    js += "\"buttons\": [";
    for (int i = 0; i < IR_CHANNELS; i++) { js += (buttons[i] ? "true" : "false"); if (i < IR_CHANNELS-1) js += ","; }
    js += "],";
    js += "\"irRaw\":" + String(irRawAdc) + ",";
    js += "\"muxChannel\":" + String(muxChannel) + ",";
    js += "\"s0\":" + String((muxChannel & 0x01) ? "true" : "false") + ",";
    js += "\"s1\":" + String((muxChannel & 0x02) ? "true" : "false") + ",";
    js += "\"s2\":" + String((muxChannel & 0x04) ? "true" : "false") + ",";
    js += "\"irModEnabled\":" + String(irModEnabled ? "true" : "false") + ",";
    js += "\"ir\": [";
    for (int i = 0; i < IR_CHANNELS; i++) { js += String(irValues[i]); if (i < IR_CHANNELS-1) js += ","; }
    js += "],";
    js += "\"goertzel\": [";
    for (int i = 0; i < IR_CHANNELS; i++) { js += String(goertzelVal[i]); if (i < IR_CHANNELS-1) js += ","; }
    js += "],";
    js += "\"pwmFreq\":" + String(PWM_FREQUENCY_HZ) + ",";
    js += "\"ax\":" + String(imu_ax, 3) + ",";
    js += "\"ay\":" + String(imu_ay, 3) + ",";
    js += "\"az\":" + String(imu_az, 3) + ",";
    js += "\"gx\":" + String(imu_gx, 3) + ",";
    js += "\"gy\":" + String(imu_gy, 3) + ",";
    js += "\"gz\":" + String(imu_gz, 3) + ",";
    String mcpJson;
    getMCPPinStates(mcpJson);
    js += "\"mcp_pins\":" + mcpJson;
    js += "}";
    server.send(200, "application/json", js);
  });

  // tone control endpoint
  server.on("/tone", []()
  {
    logSerialF("WEB: /tone request received (hasArg freq=%d off=%d)", 
      server.hasArg("freq"), server.hasArg("off"));
    
    if (server.hasArg("freq"))
    {
      toneFrequency = server.arg("freq").toFloat();
      tonePlaying = true;
      logSerialF("WEB: /tone?freq=%.0f -> tonePlaying=true", toneFrequency);
    }
    else if (server.hasArg("off"))
    {
      tonePlaying = false;
      logSerial("WEB: /tone?off -> tonePlaying=false");
    }
    else
    {
      logSerial("WEB: /tone with no arguments");
    }
    server.send(200, "text/plain", "OK");
  });

  // debug endpoint
  server.on("/debug", []()
  {
    char buf[128];
    snprintf(buf, sizeof(buf), "tonePlaying=%d, freq=%.0f", tonePlaying, toneFrequency);
    logSerial(buf);
    server.send(200, "text/plain", buf);
  });

  // MCP pin control endpoint
  server.on("/mcppin", []()
  {
    if (server.hasArg("pin") && server.hasArg("toggle"))
    {
      uint8_t pin = server.arg("pin").toInt();
      toggleMCPPin(pin);
    }
    server.send(200, "text/plain", "OK");
  });

  // Manual MUX control endpoint: /muxctl?ch=0..7 OR /muxctl?bit=0..2&val=0|1
  server.on("/muxctl", []()
  {
    if (server.hasArg("ch"))
    {
      int ch = server.arg("ch").toInt();
      if (ch < 0) ch = 0;
      if (ch > 7) ch = 7;
      setIRChannel((uint8_t)ch);
      logSerialF("MUX: channel set to %d", ch);
    }
    else if (server.hasArg("bit") && server.hasArg("val"))
    {
      int bit = server.arg("bit").toInt();
      int val = server.arg("val").toInt() ? 1 : 0;
      if (bit >= 0 && bit <= 2)
      {
        uint8_t ch = muxChannel;
        if (val) ch |= (1 << bit);
        else ch &= ~(1 << bit);
        setIRChannel(ch);
        logSerialF("MUX: bit S%d set to %d (channel=%d)", bit, val, ch);
      }
    }
    server.send(200, "text/plain", "OK");
  });

  // Manual IR modulation control endpoint: /irmod?on=0|1 OR /irmod?toggle=1
  server.on("/irmod", []()
  {
    if (server.hasArg("on"))
    {
      irModEnabled = server.arg("on").toInt() != 0;
    }
    else if (server.hasArg("toggle"))
    {
      irModEnabled = !irModEnabled;
    }
    digitalWrite(IR_MODULATION_PIN, irModEnabled ? HIGH : LOW);
    logSerialF("IR modulation: %s", irModEnabled ? "ON" : "OFF");
    server.send(200, "text/plain", "OK");
  });

  // Serial log endpoint
  server.on("/seriallog", []()
  {
    String js = "[";
    for (int i = 0; i < serialLogCount; i++)
    {
      if (i > 0) js += ",";
      int idx = (serialLogIdx - serialLogCount + i + SERIAL_LOG_LINES) % SERIAL_LOG_LINES;
      js += "\"";
      String line = serialLogLines[idx];
      line.replace("\\", "\\\\");
      line.replace("\"", "\\\"");
      line.replace("\n", "");
      js += line + "\"";
    }
    js += "]";
    server.send(200, "application/json", js);
  });

  // init I2S
  i2s_config_t i2s_config = {
    .mode = (i2s_mode_t)(I2S_MODE_MASTER | I2S_MODE_TX),
    .sample_rate = AUDIO_SAMPLE_RATE,
    .bits_per_sample = I2S_BITS_PER_SAMPLE_16BIT,
    .channel_format = I2S_CHANNEL_FMT_RIGHT_LEFT,
    .communication_format = I2S_COMM_FORMAT_I2S_MSB,
    .intr_alloc_flags = 0,
    .dma_buf_count = 4,
    .dma_buf_len = 512,
    .use_apll = false
  };
  esp_err_t i2s_install_err = i2s_driver_install(I2S_NUM_0, &i2s_config, 0, NULL);
  logSerialF("I2S driver install: %s", i2s_install_err == ESP_OK ? "OK" : "FAILED");
  
  i2s_pin_config_t pin_config;
  pin_config.bck_io_num = I2S_BCK_PIN;
  pin_config.ws_io_num = I2S_WS_PIN;
  pin_config.data_out_num = I2S_DOUT_PIN;
  pin_config.data_in_num = I2S_DIN_PIN;
  pin_config.mck_io_num = I2S_MCLK_PIN;
  
  esp_err_t i2s_pin_err = i2s_set_pin(I2S_NUM_0, &pin_config);
  logSerialF("I2S set pins: %s", i2s_pin_err == ESP_OK ? "OK" : "FAILED");
  logSerialF("I2S pins: BCK=%d WS=%d DOUT=%d DIN=%d MCLK=%d", 
    I2S_BCK_PIN, I2S_WS_PIN, I2S_DOUT_PIN, I2S_DIN_PIN, I2S_MCLK_PIN);

  // start audio task
  xTaskCreatePinnedToCore(playToneTask, "playTone", 4096, NULL, 1, NULL, 1);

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
    digitalWrite(IR_MODULATION_PIN, irModEnabled ? HIGH : LOW);
  }
}