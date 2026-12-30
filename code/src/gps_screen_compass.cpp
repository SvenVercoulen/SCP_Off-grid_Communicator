// QMC5883L compass + ATGM336H GPS on a TTGO T3 LoRa32, with SH1122 OLED.
#include <Arduino.h>
#include <Wire.h>
#include <U8g2lib.h>
#include <TinyGPSPlus.h>
#include <math.h>

const uint8_t PIN_SDA = 4;
const uint8_t PIN_SCL = 13;
const int GPS_RX_PIN = 36;  // exposed input-only GPIO; connect GPS TX here
// The scanner found 0x2C: this is a QMC5883P, not the older QMC5883L (0x0D).
const uint8_t QMC_ADDR = 0x2C;
uint8_t mpuAddress = 0x68;
const uint8_t CARDKB_ADDR = 0x5F;
const size_t MESSAGE_MAX = 280;
char typedMessage[MESSAGE_MAX + 1] = "";
char commandPrefix[4] = "";
uint8_t commandLength = 0;
uint32_t lastKeyRead = 0;

U8G2_SH1122_256X64_F_HW_I2C u8g2(U8G2_R0, U8X8_PIN_NONE, PIN_SCL, PIN_SDA);
HardwareSerial GPSSerial(2);
TinyGPSPlus gps;

const int CX = 32;
const int CY = 32;
const int RADIUS = 31;

// Set after calibration. Positive declination means magnetic north is east of true north.
const float DECLINATION_DEG = 0.0f;
// Set hard-iron offsets after a full rotation test; scale factors correct elliptical readings.
const float MAG_OFFSET_X = 0.0f;
const float MAG_OFFSET_Y = 0.0f;
const float MAG_SCALE_X = 1.0f;
const float MAG_SCALE_Y = 1.0f;

bool compassAvailable = false;
bool mpuAvailable = false;
bool machineUpright = true;
bool keyboardAvailable = false;
bool textScreen = false;
bool capsLock = false;
float headingDeg = 0.0f;
uint32_t lastMagRead = 0;
uint32_t lastMpuRead = 0;
uint32_t lastDraw = 0;

bool qmcWrite(uint8_t reg, uint8_t value) {
  Wire.beginTransmission(QMC_ADDR);
  Wire.write(reg);
  Wire.write(value);
  return Wire.endTransmission() == 0;
}

bool qmcReadRaw(int16_t &x, int16_t &y) {
  Wire.beginTransmission(QMC_ADDR);
  Wire.write(0x01);  // QMC5883P X LSB through Z MSB
  // Use a STOP between selecting the register and reading it; this is more
  // tolerant of long breadboard wiring than a repeated-start transaction.
  if (Wire.endTransmission() != 0 || Wire.requestFrom(QMC_ADDR, (uint8_t)6) != 6) return false;
  uint8_t xl = Wire.read(), xh = Wire.read();
  uint8_t yl = Wire.read(), yh = Wire.read();
  Wire.read(); Wire.read();  // Z is not needed for a level, 2D compass
  x = (int16_t)((uint16_t)xh << 8 | xl);
  y = (int16_t)((uint16_t)yh << 8 | yl);
  return true;
}

void scanI2C() {
  Serial.println("I2C scan on SDA=4, SCL=13:");
  for (uint8_t address = 1; address < 127; ++address) {
    Wire.beginTransmission(address);
    if (Wire.endTransmission() == 0) {
      if (address == CARDKB_ADDR) keyboardAvailable = true;
      Serial.printf("  found 0x%02X%s\n", address,
                    address == QMC_ADDR ? " (QMC5883P expected)" :
                    address == 0x3C ? " (OLED expected)" : "");
    }
  }
}

bool initQMC() {
  // QMC5883P chip ID is 0x80 at register 0x00.
  Wire.beginTransmission(QMC_ADDR);
  Wire.write(0x00);
  if (Wire.endTransmission() != 0 || Wire.requestFrom(QMC_ADDR, (uint8_t)1) != 1) return false;
  if (Wire.read() != 0x80) return false;

  // Datasheet setup: axis signs, set/reset on with +/-8 G range, continuous 200 Hz.
  if (!qmcWrite(0x0B, 0x80)) return false;  // soft reset
  delay(10);
  return qmcWrite(0x29, 0x06) && qmcWrite(0x0B, 0x08) && qmcWrite(0x0A, 0xCF);
}

bool readCompass(float &heading) {
  int16_t rawX, rawY;
  if (!qmcReadRaw(rawX, rawY)) return false;
  float x = (rawX - MAG_OFFSET_X) * MAG_SCALE_X;
  float y = (rawY - MAG_OFFSET_Y) * MAG_SCALE_Y;
  // This assumes the sensor's +X axis points to the device's right and +Y forward.
  // If rotation is reversed or offset, adjust axis signs/order for your module orientation.
  float angle = atan2f(-x, y) * RAD_TO_DEG + DECLINATION_DEG;
  while (angle < 0) angle += 360.0f;
  while (angle >= 360.0f) angle -= 360.0f;
  heading = angle;
  return true;
}

bool mpuWrite(uint8_t reg, uint8_t value) {
  Wire.beginTransmission(mpuAddress);
  Wire.write(reg);
  Wire.write(value);
  return Wire.endTransmission() == 0;
}

bool initMPU() {
  // AD0 low selects 0x68; AD0 high selects 0x69. Probe both addresses.
  Wire.beginTransmission(0x68);
  if (Wire.endTransmission() == 0) {
    mpuAddress = 0x68;
  } else {
    Wire.beginTransmission(0x69);
    if (Wire.endTransmission() != 0) return false;
    mpuAddress = 0x69;
  }
  // Wake the MPU-6050 and select the +/-2 g accelerometer range.
  if (!mpuWrite(0x6B, 0x00)) return false;
  delay(10);
  return mpuWrite(0x1C, 0x00);
}

bool readMachineOrientation(bool &upright) {
  Wire.beginTransmission(mpuAddress);
  Wire.write(0x3B);  // ACCEL_XOUT_H
  if (Wire.endTransmission() != 0 || Wire.requestFrom(mpuAddress, (uint8_t)6) != 6) return false;
  int16_t ax = (int16_t)((uint16_t)Wire.read() << 8 | Wire.read());
  int16_t ay = (int16_t)((uint16_t)Wire.read() << 8 | Wire.read());
  Wire.read(); Wire.read();  // Z is perpendicular to the module board

  // Mount the MPU with its Y axis parallel to the device's long (top-to-bottom) edge.
  // Gravity then falls mostly on Y when upright and mostly on X when on its side.
  upright = abs((int)ay) >= abs((int)ax);
  return true;
}

void polar(float angle, float r, int &x, int &y) {
  float a = angle * DEG_TO_RAD;
  x = CX + lroundf(r * sinf(a));
  y = CY - lroundf(r * cosf(a));
}

void drawDial(float heading) {
  u8g2.drawCircle(CX, CY, RADIUS);
  for (int bearing = 0; bearing < 360; bearing += 30) {
    int x1, y1, x2, y2;
    polar(bearing - heading, RADIUS - (bearing % 90 == 0 ? 4 : 2), x1, y1);
    polar(bearing - heading, RADIUS, x2, y2);
    u8g2.drawLine(x1, y1, x2, y2);
  }
  const char *letters[] = {"N", "E", "S", "W"};
  u8g2.setFont(u8g2_font_6x10_tf);
  u8g2.setFontPosCenter();
  for (int i = 0; i < 4; i++) {
    int x, y;
    polar(i * 90 - heading, 21, x, y);
    u8g2.drawStr(x - 2, y, letters[i]);
  }
  u8g2.setFontPosBaseline();
  u8g2.drawTriangle(CX, CY - 14, CX - 4, CY, CX + 5, CY);
  u8g2.drawLine(CX - 4, CY, CX, CY + 13);
  u8g2.drawLine(CX + 4, CY, CX, CY + 13);
}

void drawReadout() {
  const char *names[] = {"N", "NE", "E", "SE", "S", "SW", "W", "NW"};
  int degrees = ((int)lroundf(headingDeg) + 360) % 360;
  const char *name = names[((degrees + 22) / 45) % 8];

  u8g2.setFont(u8g2_font_6x10_tf);
  u8g2.drawFrame(72, 1, 84, 14);
  char preview[16];

  u8g2.drawStr(75, 12, preview);
  char text[4];
  snprintf(text, sizeof(text), "%03d", degrees);
  u8g2.setFont(u8g2_font_logisoso24_tn);
  u8g2.drawStr(72, 43, compassAvailable ? text : "---");
  if (compassAvailable) {
    int w = u8g2.getStrWidth(text);
    u8g2.drawCircle(72 + w + 4, 22, 2);
  }
  u8g2.setFont(u8g2_font_7x14B_tf);
  u8g2.drawStr(72, 61, compassAvailable ? name : "--");

  u8g2.setFont(u8g2_font_6x10_tf);
  char satLine[24];
  if (gps.satellites.isValid()) {
    snprintf(satLine, sizeof(satLine), "SAT %u", (unsigned)gps.satellites.value());
  } else {
    snprintf(satLine, sizeof(satLine), "SAT --");
  }
  if (gps.location.isValid() && gps.location.age() < 3000) {
    u8g2.drawStr(160, 12, "GPS FIX");
    char line[24];
    // TinyGPSPlus keeps its previous value after the source sentence stops.
    // Only display speed when a fresh RMC/VTG update arrived recently.
    if (gps.speed.isValid() && gps.speed.age() < 3000) {
      // Suppress low-speed GPS drift while stationary.
      float speedKmph = gps.speed.kmph();
      if (speedKmph < 3.0f) speedKmph = 0.0f;
      snprintf(line, sizeof(line), "%.1f km/h", speedKmph);
      u8g2.drawStr(160, 29, line);
    } else {
      u8g2.drawStr(160, 29, "SPD --.-");
    }
    u8g2.drawStr(160, 46, satLine);
  } else {
    u8g2.drawStr(160, 12, "GPS NO FIX");
    u8g2.drawStr(160, 29, "SPD --.-");
    u8g2.drawStr(160, 46, satLine);
  }
  u8g2.drawStr(160, 61, mpuAvailable ? (machineUpright ? "UPRIGHT" : "ON SIDE") : "IMU OFFLINE");
}

void appendChar(char c) {
  size_t len = strlen(typedMessage);
  if (len < MESSAGE_MAX) { typedMessage[len] = c; typedMessage[len + 1] = '\0'; }
}

void processKeyboardByte(uint8_t key) {
  if (key == 0) return;
  Serial.printf("KB key: 0x%02X '%c'\n", key, (key >= 32 && key <= 126) ? key : '.');
  if (key == 0x0A) {  // Enter confirms command, or is ordinary message newline.
    size_t messageLen = strlen(typedMessage);
    bool atLineStart = messageLen == 0 || typedMessage[messageLen - 1] == '\n';
    bool toggleCommand = commandLength == 3 &&
        (memcmp(commandPrefix, "123", 3) == 0 || memcmp(commandPrefix, "!@#", 3) == 0);
    if (atLineStart && toggleCommand) {
      textScreen = !textScreen;
      Serial.printf("123 command: text screen %s\n", textScreen ? "ON" : "OFF");
      commandLength = 0;
    } else {
      for (uint8_t i = 0; i < commandLength; ++i) appendChar(commandPrefix[i]);
      commandLength = 0;
      appendChar('\n');
    }
    return;
  }
  if (commandLength) {
    const char *target = (commandPrefix[0] == '!') ? "!@#" : "123";
    if (commandLength < 3 && key == (uint8_t)target[commandLength]) {
      commandPrefix[commandLength++] = (char)key;
      commandPrefix[commandLength] = '\0';
      return;
    }
    for (uint8_t i = 0; i < commandLength; ++i) appendChar(commandPrefix[i]);
    commandLength = 0;
  }
  size_t messageLen = strlen(typedMessage);
  bool atLineStart = messageLen == 0 || typedMessage[messageLen - 1] == '\n';
  if ((key == '1' || key == '!') && atLineStart) {
    commandPrefix[0] = (char)key;
    commandLength = 1;
    return;
  }
  if (key == 0x08) {
    size_t n = strlen(typedMessage);
    if (n) typedMessage[n - 1] = '\0';
  } else if (key == 0x20 || (key >= 0x21 && key <= 0x7E)) {
    appendChar(capsLock ? (char)toupper(key) : (char)key);
  }
}

void pollKeyboard() {
  if (!keyboardAvailable || millis() - lastKeyRead < 25) return;
  lastKeyRead = millis();
  if (Wire.requestFrom(CARDKB_ADDR, (uint8_t)1) != 1 || !Wire.available()) return;
  processKeyboardByte(Wire.read());
}

void drawTextScreen() {
  u8g2.setFont(u8g2_font_6x10_tf);
  const int cols = 42, rows = 6;
  int col = 0, row = 0;
  size_t len = strlen(typedMessage);
  size_t start = len > (size_t)(cols * rows) ? len - cols * rows : 0;
  for (size_t i = start; i < len && row < rows; ++i) {
    char one[2] = {typedMessage[i], 0};
    if (typedMessage[i] == '\n' || col >= cols) { row++; col = 0; if (typedMessage[i] == '\n') continue; }
    if (row >= rows) break;
    u8g2.drawStr(col * 6, 9 + row * 8, one);
    col++;
  }
  if (row < rows && col < cols) u8g2.drawStr(col * 6, 9 + row * 8, "_");
  u8g2.drawStr(0, 63, mpuAvailable ? (machineUpright ? "UPRIGHT" : "ON SIDE") : "IMU OFFLINE");
}

void setup() {
  Serial.begin(115200);
  Wire.begin(PIN_SDA, PIN_SCL);
  // Breadboard jumpers and multiple I2C modules are more reliable at 100 kHz.
  Wire.setClock(100000);

  u8g2.setI2CAddress(0x3C * 2);
  u8g2.begin();

  scanI2C();
  compassAvailable = initQMC();
  Serial.printf("QMC init: %s\n", compassAvailable ? "ACK" : "NO ACK");
  mpuAvailable = initMPU();
  if (mpuAvailable) Serial.printf("MPU-6050 init: ACK at 0x%02X\n", mpuAddress);
  else Serial.println("MPU-6050 init: NO ACK at 0x68 or 0x69");
  // GPS output is NMEA at 9600 baud; receive-only is sufficient.
  GPSSerial.begin(9600, SERIAL_8N1, GPS_RX_PIN, -1);
  Serial.printf("GPS UART RX on GPIO%d at 9600 baud; waiting for NMEA/fix\n", GPS_RX_PIN);
}

void loop() {
while (GPSSerial.available()) {
  char c = (char)GPSSerial.read();
  Serial.write(c);       // print raw GPS data
  gps.encode(c);
}

  uint32_t now = millis();
  pollKeyboard();
  if (now - lastMagRead >= 50) {
    lastMagRead = now;
    float measured;
    if (readCompass(measured)) {
      headingDeg = measured;
      compassAvailable = true;
    } else {
      if (compassAvailable) Serial.println("QMC read failed");
      compassAvailable = false;
    }
  }
  if (now - lastMpuRead >= 100) {
    lastMpuRead = now;
    bool upright;
    if (readMachineOrientation(upright)) {
      machineUpright = upright;
      mpuAvailable = true;
    } else {
      mpuAvailable = false;
    }
  }
  if (now - lastDraw >= 250) {
    lastDraw = now;
    u8g2.clearBuffer();
    if (textScreen) drawTextScreen();
    else { drawDial(headingDeg); drawReadout(); }
    u8g2.sendBuffer();
  }
}
