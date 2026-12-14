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
float headingDeg = 0.0f;
uint32_t lastMagRead = 0;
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
  if (Wire.endTransmission(false) != 0 || Wire.requestFrom(QMC_ADDR, (uint8_t)6) != 6) return false;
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
  if (Wire.endTransmission(false) != 0 || Wire.requestFrom(QMC_ADDR, (uint8_t)1) != 1) return false;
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
  u8g2.drawStr(72, 12, compassAvailable ? "MAG HEADING" : "COMPASS ERROR");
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
    if (gps.speed.isValid()) {
      // Suppress low-speed GPS drift while stationary.
      float speedKmph = gps.speed.kmph();
      if (speedKmph < 3.0f) speedKmph = 0.0f;
      snprintf(line, sizeof(line), "%.1f km/h", speedKmph);
      u8g2.drawStr(160, 29, line);
    } else {
      u8g2.drawStr(160, 29, "--.- km/h");
    }
    u8g2.drawStr(160, 46, satLine);
  } else {
    u8g2.drawStr(160, 12, "GPS NO FIX");
    u8g2.drawStr(160, 29, "Waiting...");
    u8g2.drawStr(160, 46, satLine);
  }
}

void setup() {
  Serial.begin(115200);
  Wire.begin(PIN_SDA, PIN_SCL);
  Wire.setClock(400000);

  u8g2.setI2CAddress(0x3C * 2);
  u8g2.begin();

  scanI2C();
  compassAvailable = initQMC();
  Serial.printf("QMC init: %s\n", compassAvailable ? "ACK" : "NO ACK");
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
  if (now - lastDraw >= 250) {
    lastDraw = now;
    u8g2.clearBuffer();
    drawDial(headingDeg);
    drawReadout();
    u8g2.sendBuffer();
  }
}
