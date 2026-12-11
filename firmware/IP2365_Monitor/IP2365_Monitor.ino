/*
  IP2365 Monitor
  ESP32 web console for the Injoinic IP2365 (datasheet V1.0 in this project).

  Board: ESP32 Dev Module. Core libraries only: WiFi, WebServer, Wire.
  Open the Arduino IDE, select the board, and upload this sketch.

  Wiring
    ESP32 GPIO21 SDA -> 3.3 V side of a bidirectional level shifter -> IP2365 pin 9 SDA
    ESP32 GPIO22 SCL -> 3.3 V side of a bidirectional level shifter -> IP2365 pin 7 SCL
    ESP32 GND ------- IP2365 GND
    IP2365 SDA and SCL each have a 2.2k pull-up to 5 V on the charger side.
    The shifter's 5 V side uses those pull-ups. The 3.3 V side needs pull-ups to 3.3 V.

  The IP2365 I2C pins are 5 V. An ESP32 pin is not 5 V tolerant.
  Power the ESP32 first, then apply charger VIN. SCL and SDA must already
  be high when VIN rises or when VINSEN goes high. If VIN is already on
  when the ESP32 starts, the chip never enters I2C mode. Resetting the
  ESP32 does not fix it. Turn VIN off for 2 seconds, then turn it back on.
  I2C stops in standby (VINSEN below 1.3 V). A standby or VIN power loss
  reloads the factory register values.

  Bus: 100 kHz, 7-bit address 0x75 (write byte 0xEA, read byte 0xEB).
  Do not pass 0xEA to Wire. Reserved bits are only ever modified with
  read-modify-write. The last read byte is NACK'd by the ESP32 Wire driver.

  This V1.0 datasheet puts charger enable at SYS_CTL1 address 0x01.
  The later IP2365_LFP manual uses 0x00 for that same bit. The page can
  switch. Nothing else in the map moves.

  There is no voltage or current ADC in this datasheet. Live data is the
  charge phase, the full flag, NTC, input overvoltage, and the setpoints.
  Pack voltage is fixed by the FB divider (4.2 / 8.4 / 12.6 / 16.8 V).

  Battery-side current is refused above 3.05 A. That is the register step
  at the datasheet's 3 A limit (ISET = code * 0.1 A + 0.05 A). Setting both
  the battery side and the input side to 0 ohm is refused: the datasheet
  says the current then exceeds 5 A and can damage the chip.
*/

#include <WiFi.h>
#include <WebServer.h>
#include <Wire.h>
#include <string.h>
#include "ip2365_limits.h"

// ----- board -----
static int kSdaPin = 21;
static int kSclPin = 22;
static uint32_t kI2cHz = 100000;
static uint8_t gLastErr = 2;
static bool gWireUp = false;
static const uint8_t kI2cAddr = 0x75;
static const uint8_t kSysCtlDefault = 0x01;

static const char *kApSsid = "IP2365-Monitor";
static const char *kApPass = "smart-charge";
// Fill these in to also join a router. Leave the SSID empty for the access point only.
static const char *kStaSsid = "";
static const char *kStaPass = "";

// code 30 => 3.05 A in register mode. Datasheet asks for 3 A max at the battery.
static const int kMaxBatteryMa = 3050;

// V1.0 register map
static const uint8_t REG_SYS_LFP = 0x00;    // same charger-enable bit on the LFP manual
static const uint8_t REG_SYS = 0x01;        // SYS_CTL1 bit0 charger enable
static const uint8_t REG_VINOV = 0x04;      // bits 4:3 VINSEN OV level, bit1 mode
static const uint8_t REG_NTC = 0x05;        // NTC_CTL
static const uint8_t REG_RSET = 0x0F;       // bit3 ICHG resistor, bit2 IADP resistor
static const uint8_t REG_VIN_I = 0x19;      // VIN_ISET bits 5:0
static const uint8_t REG_LED = 0x1A;        // bits 5:4 while charging, bit1 when full
static const uint8_t REG_BAT_I = 0x1F;      // BAT_ISET bits 5:0
static const uint8_t REG_NTC_STAT = 0x22;   // bits 6:4 NTC, bit0 VIN overvoltage
static const uint8_t REG_CHG = 0x2B;        // bit5 full, bits 2:0 phase

static const uint8_t MASK_SYS = 0x01;
static const uint8_t MASK_VINOV = 0x1A;     // bits 4:3 and bit 1
static const uint8_t MASK_NTC = 0x7F;       // bits 6:0, bit 7 reserved
static const uint8_t MASK_RSET = 0x0C;      // bits 3 and 2
static const uint8_t MASK_ISET = 0x3F;
static const uint8_t MASK_LED = 0x32;       // bits 5:4 and bit 1

// Power-up fields for this V1.0 part. The datasheet does not print the reset
// numbers. It reloads them after VIN loss or standby. These match boards that
// come up with R_ISET 0x0E, NTC 0x8B, VINOV 0x6B, LED 0x22, and ISET code 9.
// Only the writable fields are listed. Reserved bits stay untouched.
static const uint8_t kDefIset = 9;      // 0.95 A before the onboard resistor
static const uint8_t kDefRset = 0x0C;   // use RICHG and RIADP
static const uint8_t kDefNtc = 0x0B;    // hot 0.56 V, warm 0.58 V, cold 1.49 V, NTC on
static const uint8_t kDefOv = 0x0A;     // VINSEN threshold 2.8 V, trip on VIN above 27 V
static const uint8_t kDefLed = 0x22;    // blink while charging, on when full

WebServer server(80);

static uint8_t gSysCtl = kSysCtlDefault;
static uint32_t gLastOkMs = 0;
static uint8_t gFailStreak = 0;
static bool gHaveRaw = false;
static uint8_t gRaw[10];
// 0x00, 0x01, 0x04, 0x05, 0x0F, 0x19, 0x1A, 0x1F, 0x22, 0x2B

static const uint8_t kRawAddr[10] = {
  0x00, 0x01, 0x04, 0x05, 0x0F, 0x19, 0x1A, 0x1F, 0x22, 0x2B
};

static int rawIndex(uint8_t addr) {
  for (int i = 0; i < 10; i++) {
    if (kRawAddr[i] == addr) return i;
  }
  return -1;
}

static const char *i2cErrText(uint8_t err) {
  switch (err) {
    case 0: return "ACK";
    case 2: return "NACK, nothing at 0x75";
    case 3: return "NACK during the register byte";
    case 5: return "timeout, SDA or SCL is stuck";
    default: return "bus error";
  }
}

static void i2cBegin(int sda, int scl) {
  if (gWireUp) {
    Wire.end();
    gWireUp = false;
  }
  kSdaPin = sda;
  kSclPin = scl;
  pinMode(sda, INPUT_PULLUP);
  pinMode(scl, INPUT_PULLUP);
  delay(2);
  Wire.begin(sda, scl, kI2cHz);
  Wire.setTimeOut(15);
  Wire.setClock(kI2cHz);
  gWireUp = true;
}

static uint8_t pingAddr(uint8_t addr) {
  Wire.beginTransmission(addr);
  gLastErr = Wire.endTransmission(true);
  return gLastErr;
}

static bool pinAllowed(int pin) {
  if (pin < 0 || pin > 33) return false;
  if (pin >= 6 && pin <= 11) return false;
  return true;
}

static bool gStuckReported = false;

// Lets go of both pins, then reads them with the weak pull-ups on.
// A LOW after that is the cable or the charger, not the ESP32 driver.
static void reportLines() {
  if (gWireUp) {
    Wire.end();
    gWireUp = false;
  }
  pinMode(kSdaPin, INPUT_PULLUP);
  pinMode(kSclPin, INPUT_PULLUP);
  delay(3);
  int sdaLvl = digitalRead(kSdaPin);
  int sclLvl = digitalRead(kSclPin);
  i2cBegin(kSdaPin, kSclPin);
  Serial.printf("Idle levels with ESP32 released: SDA GPIO%d = %s, SCL GPIO%d = %s\n",
                kSdaPin, sdaLvl ? "HIGH" : "LOW",
                kSclPin, sclLvl ? "HIGH" : "LOW");
  if (sdaLvl && sclLvl) {
    gStuckReported = false;
    return;
  }
  if (gStuckReported) return;
  gStuckReported = true;
  Serial.println("Clock pulses cannot fix this. Something is holding the wire down.");
  if (!sdaLvl && !sclLvl) {
    Serial.println("Both SDA and SCL are LOW. Usual causes:");
    Serial.println("  both wires are on GND, or the connector is shifted by one pin;");
    Serial.println("  the level shifter's 5 V side is not powered, so it clamps the bus low.");
  } else if (!sdaLvl) {
    Serial.println("Only SDA is LOW. Unplug the SDA wire from the ESP32 and press reset.");
    Serial.println("  If it then reads HIGH, the charger or that wire is pulling SDA down.");
    Serial.println("  If it stays LOW, GPIO21 is shorted on the ESP32 board.");
  } else {
    Serial.println("Only SCL is LOW. Unplug the SCL wire from the ESP32 and press reset.");
    Serial.println("  If it then reads HIGH, the charger or that wire is pulling SCL down.");
    Serial.println("  If it stays LOW, GPIO22 is shorted on the ESP32 board.");
  }
  Serial.println("IP2365 pin 9 is SDA and pin 7 is SCL. LED, NTC, LX, and GND will hold a line low.");
}

static bool readReg(uint8_t reg, uint8_t &val) {
  Wire.beginTransmission(kI2cAddr);
  Wire.write(reg);
  uint8_t err = Wire.endTransmission(false);
  if (err != 0) {
    Wire.beginTransmission(kI2cAddr);
    Wire.write(reg);
    err = Wire.endTransmission(true);
  }
  gLastErr = err;
  if (err != 0) return false;
  if (Wire.requestFrom(static_cast<int>(kI2cAddr), 1) != 1) {
    gLastErr = 5;
    return false;
  }
  val = static_cast<uint8_t>(Wire.read());
  return true;
}

static bool writeReg(uint8_t reg, uint8_t val) {
  Wire.beginTransmission(kI2cAddr);
  Wire.write(reg);
  Wire.write(val);
  return Wire.endTransmission(true) == 0;
}

// Changes only the bits in mask. Reserved bits stay as the chip last reported them.
static bool updateMask(uint8_t reg, uint8_t mask, uint8_t value) {
  uint8_t cur = 0;
  if (!readReg(reg, cur)) return false;
  uint8_t next = static_cast<uint8_t>((cur & ~mask) | (value & mask));
  if (next != cur) {
    if (!writeReg(reg, next)) return false;
    delay(2);
  }
  uint8_t back = 0;
  if (!readReg(reg, back)) return false;
  return (back & mask) == (value & mask);
}

static bool refreshRaw() {
  uint8_t next[10];
  for (int i = 0; i < 10; i++) {
    if (!readReg(kRawAddr[i], next[i])) {
      gFailStreak++;
      if (gFailStreak >= 3) {
        reportLines();
        gFailStreak = 0;
      }
      return false;
    }
  }
  memcpy(gRaw, next, sizeof(gRaw));
  gHaveRaw = true;
  gLastOkMs = millis();
  gFailStreak = 0;
  return true;
}

static uint8_t rawAt(uint8_t addr) {
  int i = rawIndex(addr);
  if (i < 0 || !gHaveRaw) return 0;
  return gRaw[i];
}

// ICC = ISET * 75000 / R when that side's resistor bit is on.
// ISET = code * 0.1 A + 0.05 A. rOhm < 0 means the value was not sent.
static void sideLimit(int code, int useRes, int rOhm, int &ma, bool &inf, bool &missing) {
  int isetMa = code * 100 + 50;
  inf = false;
  missing = false;
  if (!useRes) {
    ma = isetMa;
    return;
  }
  if (rOhm < 0) {
    ma = 0;
    missing = true;
    return;
  }
  if (rOhm == 0) {
    ma = 0;
    inf = true;
    return;
  }
  ma = static_cast<int>((static_cast<int64_t>(isetMa) * 75000LL + rOhm / 2) / rOhm);
}

static Limits computeLimits(int ibat, int useBatR, int rBat, int ivin, int useVinR, int rVin) {
  Limits L;
  sideLimit(ibat, useBatR, rBat, L.batMa, L.batInf, L.batMissing);
  sideLimit(ivin, useVinR, rVin, L.vinMa, L.vinInf, L.vinMissing);
  L.actualBatMa = L.batInf ? -1 : L.batMa;
  return L;
}

static bool currentIsSafe(const Limits &L, int ack, bool batSame, bool vinSame, const char *&err) {
  // An unchanged current path is already on the chip. Missing ohms then only
  // means we cannot display the amps, not that this write raises them.
  if (L.batMissing && !batSame) {
    err = "Battery resistor mode is on. Enter RICHG in ohms, or 0 if that pin is shorted.";
    return false;
  }
  if (L.vinMissing && !vinSame) {
    err = "Input resistor mode is on. Enter RIADP in ohms, or 0 if that pin is shorted.";
    return false;
  }
  if (L.batInf && L.vinInf) {
    err = "Both limits are 0 ohm. The datasheet says current then exceeds 5 A and can damage the chip.";
    return false;
  }
  if (L.batInf) {
    if (!ack) {
      err = "Battery side is unlimited. Confirm that risk in the apply dialog.";
      return false;
    }
    return true;
  }
  if (!L.batMissing && L.batMa > kMaxBatteryMa) {
    err = "Battery current would exceed 3.05 A. Lower the battery setpoint or raise RICHG.";
    return false;
  }
  return true;
}

static bool inRange(int v, int lo, int hi) {
  return v >= lo && v <= hi;
}

static void jsonAddRaw(String &j) {
  j += "\"raw\":[";
  for (int i = 0; i < 10; i++) {
    if (i) j += ',';
    char item[24];
    snprintf(item, sizeof(item), "{\"a\":%u,\"v\":%u}", kRawAddr[i], gHaveRaw ? gRaw[i] : 0);
    j += item;
  }
  j += ']';
}

static String buildState(const char *err) {
  uint8_t sys = rawAt(gSysCtl);
  uint8_t ov = rawAt(REG_VINOV);
  uint8_t ntc = rawAt(REG_NTC);
  uint8_t rset = rawAt(REG_RSET);
  uint8_t led = rawAt(REG_LED);
  uint8_t stat = rawAt(REG_NTC_STAT);
  uint8_t chg = rawAt(REG_CHG);
  uint32_t age = gHaveRaw ? (millis() - gLastOkMs) : 0;

  String j;
  j.reserve(900);
  j += "{\"ok\":";
  j += (gHaveRaw && err[0] == '\0') ? '1' : '0';
  j += ",\"seen\":";
  j += gHaveRaw ? '1' : '0';
  j += ",\"age\":";
  j += String(age);
  j += ",\"sys\":";
  j += String(gSysCtl);
  j += ",\"chg\":";
  j += String(sys & 0x01);
  j += ",\"chg00\":";
  j += String(rawAt(REG_SYS_LFP) & 0x01);
  j += ",\"chg01\":";
  j += String(rawAt(REG_SYS) & 0x01);
  j += ",\"ov_mode\":";
  j += String((ov >> 1) & 0x01);
  j += ",\"ov_lvl\":";
  j += String((ov >> 3) & 0x03);
  j += ",\"vin_ov\":";
  j += String(stat & 0x01);
  j += ",\"ntc_en\":";
  j += String(ntc & 0x01);
  j += ",\"ntc_hi\":";
  j += String((ntc >> 5) & 0x03);
  j += ",\"ntc_mid\":";
  j += String((ntc >> 3) & 0x03);
  j += ",\"ntc_lo\":";
  j += String((ntc >> 1) & 0x03);
  j += ",\"ntc\":";
  j += String((stat >> 4) & 0x07);
  j += ",\"ibat_r\":";
  j += String((rset >> 3) & 0x01);
  j += ",\"ivin_r\":";
  j += String((rset >> 2) & 0x01);
  j += ",\"ibat\":";
  j += String(rawAt(REG_BAT_I) & 0x3F);
  j += ",\"ivin\":";
  j += String(rawAt(REG_VIN_I) & 0x3F);
  j += ",\"led_c\":";
  j += String((led >> 4) & 0x03);
  j += ",\"led_f\":";
  j += String((led >> 1) & 0x01);
  j += ",\"full\":";
  j += String((chg >> 5) & 0x01);
  j += ",\"phase\":";
  j += String(chg & 0x07);
  j += ',';
  jsonAddRaw(j);
  j += ",\"err\":\"";
  j += err;
  j += "\"}";
  return j;
}

static void sendState(const char *err, int code) {
  String body = buildState(err);
  server.sendHeader("Cache-Control", "no-store");
  server.send(code, "application/json", body);
}

static int qInt(const char *name, bool &ok) {
  if (!server.hasArg(name)) {
    ok = false;
    return 0;
  }
  return server.arg(name).toInt();
}

static void handleState() {
  refreshRaw();
  sendState("", gHaveRaw ? 200 : 200);
}

static void handleApply() {
  bool ok = true;
  int sys = qInt("sys", ok);
  int chg = qInt("chg", ok);
  int ovMode = qInt("ov_mode", ok);
  int ovLvl = qInt("ov_lvl", ok);
  int ntcEn = qInt("ntc_en", ok);
  int ntcHi = qInt("ntc_hi", ok);
  int ntcMid = qInt("ntc_mid", ok);
  int ntcLo = qInt("ntc_lo", ok);
  int ibatR = qInt("ibat_r", ok);
  int ivinR = qInt("ivin_r", ok);
  int ibat = qInt("ibat", ok);
  int ivin = qInt("ivin", ok);
  int ledC = qInt("led_c", ok);
  int ledF = qInt("led_f", ok);
  int rBat = qInt("r_bat", ok);
  int rVin = qInt("r_vin", ok);
  int ack = server.hasArg("ack") ? server.arg("ack").toInt() : 0;
  if (!ok) {
    sendState("Incomplete settings.", 400);
    return;
  }
  if (!((sys == 0x00) || (sys == 0x01))) {
    sendState("Charger-enable register must be 0x00 or 0x01.", 400);
    return;
  }
  if (!inRange(chg, 0, 1) || !inRange(ovMode, 0, 1) || !inRange(ovLvl, 0, 3) ||
      !inRange(ntcEn, 0, 1) || !inRange(ntcHi, 0, 3) || !inRange(ntcMid, 0, 3) ||
      !inRange(ntcLo, 0, 3) || !inRange(ibatR, 0, 1) || !inRange(ivinR, 0, 1) ||
      !inRange(ibat, 0, 63) || !inRange(ivin, 0, 63) || !inRange(ledC, 0, 3) ||
      !inRange(ledF, 0, 1)) {
    sendState("A setting is outside the register field.", 400);
    return;
  }

  if (!refreshRaw()) {
    sendState("IP2365 is not answering on I2C.", 503);
    return;
  }
  bool batSame = ibatR == ((rawAt(REG_RSET) >> 3) & 1) && ibat == (rawAt(REG_BAT_I) & 0x3F);
  bool vinSame = ivinR == ((rawAt(REG_RSET) >> 2) & 1) && ivin == (rawAt(REG_VIN_I) & 0x3F);
  Limits L = computeLimits(ibat, ibatR, rBat, ivin, ivinR, rVin);
  const char *why = "";
  if (!currentIsSafe(L, ack, batSame, vinSame, why)) {
    sendState(why, 400);
    return;
  }

  gSysCtl = static_cast<uint8_t>(sys);

  struct Step {
    uint8_t reg;
    uint8_t mask;
    uint8_t value;
    const char *name;
  };
  uint8_t ntcVal = static_cast<uint8_t>((ntcHi << 5) | (ntcMid << 3) | (ntcLo << 1) | ntcEn);
  uint8_t ovVal = static_cast<uint8_t>((ovLvl << 3) | (ovMode << 1));
  uint8_t rVal = static_cast<uint8_t>((ibatR << 3) | (ivinR << 2));
  uint8_t ledVal = static_cast<uint8_t>(((ledC & 3) << 4) | ((ledF & 1) << 1));

  // Currents and modes first, charger enable last.
  Step steps[7] = {
    {REG_BAT_I, MASK_ISET, static_cast<uint8_t>(ibat), "BAT_ISET"},
    {REG_VIN_I, MASK_ISET, static_cast<uint8_t>(ivin), "VIN_ISET"},
    {REG_RSET, MASK_RSET, rVal, "R_ISET"},
    {REG_NTC, MASK_NTC, ntcVal, "NTC_CTL"},
    {REG_VINOV, MASK_VINOV, ovVal, "VINOV_SET"},
    {REG_LED, MASK_LED, ledVal, "LED_REG"},
    {gSysCtl, MASK_SYS, static_cast<uint8_t>(chg), "SYS_CTL1"},
  };

  for (int i = 0; i < 7; i++) {
    if (!updateMask(steps[i].reg, steps[i].mask, steps[i].value)) {
      refreshRaw();
      char msg[64];
      snprintf(msg, sizeof(msg), "I2C write failed at %s.", steps[i].name);
      sendState(msg, 503);
      return;
    }
  }
  refreshRaw();
  Serial.printf("Applied chg=%d bat_code=%d vin_code=%d bat_mA=%d\n",
                chg, ibat, ivin, L.actualBatMa);
  sendState("", 200);
}

// Writes only SYS_CTL1 bit 0. Current limits stay as they are.
static void handleCharge() {
  bool ok = true;
  int chg = qInt("chg", ok);
  int sys = server.hasArg("sys") ? server.arg("sys").toInt() : gSysCtl;
  if (!ok || !inRange(chg, 0, 1) || !((sys == 0x00) || (sys == 0x01))) {
    sendState("Charger enable must be 0 or 1.", 400);
    return;
  }
  if (!refreshRaw()) {
    sendState("IP2365 is not answering on I2C.", 503);
    return;
  }
  gSysCtl = static_cast<uint8_t>(sys);
  if (!updateMask(gSysCtl, MASK_SYS, static_cast<uint8_t>(chg))) {
    refreshRaw();
    sendState("I2C write failed at SYS_CTL1.", 503);
    return;
  }
  refreshRaw();
  Serial.printf("Charge %s\n", chg ? "enabled" : "stopped");
  sendState("", 200);
}

// Puts the writable fields back to the power-up values. There is no reset opcode.
static void handleDefaults() {
  int rBat = server.hasArg("r_bat") ? server.arg("r_bat").toInt() : -1;
  int rVin = server.hasArg("r_vin") ? server.arg("r_vin").toInt() : -1;
  Limits L = computeLimits(kDefIset, 1, rBat, kDefIset, 1, rVin);
  if (L.batInf) {
    sendState("RICHG is 0 ohm. Factory mode would not limit battery current.", 400);
    return;
  }
  if (!L.batMissing && L.batMa > kMaxBatteryMa) {
    sendState("Factory battery current would exceed 3.05 A with that RICHG.", 400);
    return;
  }
  if (!refreshRaw()) {
    sendState("IP2365 is not answering on I2C.", 503);
    return;
  }

  gSysCtl = kSysCtlDefault;
  struct Step {
    uint8_t reg;
    uint8_t mask;
    uint8_t value;
    const char *name;
  };
  Step steps[7] = {
    {REG_BAT_I, MASK_ISET, kDefIset, "BAT_ISET"},
    {REG_VIN_I, MASK_ISET, kDefIset, "VIN_ISET"},
    {REG_RSET, MASK_RSET, kDefRset, "R_ISET"},
    {REG_NTC, MASK_NTC, kDefNtc, "NTC_CTL"},
    {REG_VINOV, MASK_VINOV, kDefOv, "VINOV_SET"},
    {REG_LED, MASK_LED, kDefLed, "LED_REG"},
    {gSysCtl, MASK_SYS, 1, "SYS_CTL1"},
  };
  for (int i = 0; i < 7; i++) {
    if (!updateMask(steps[i].reg, steps[i].mask, steps[i].value)) {
      refreshRaw();
      char msg[64];
      snprintf(msg, sizeof(msg), "I2C write failed at %s.", steps[i].name);
      sendState(msg, 503);
      return;
    }
  }
  refreshRaw();
  Serial.printf("Factory fields restored. ISET code %u, resistor mode on, charge enabled.\n", kDefIset);
  sendState("", 200);
}

static const char PAGE[] PROGMEM = R"page(<!DOCTYPE html>
<html lang="en">
<head>
<meta charset="utf-8">
<meta name="viewport" content="width=device-width, initial-scale=1, viewport-fit=cover">
<meta name="theme-color" content="#07101c">
<title>IP2365 Console</title>
<style>
:root {
  --bg: #07101c;
  --card: #10192b;
  --card2: #162238;
  --line: rgba(232, 220, 188, .12);
  --text: #f4efe4;
  --muted: #9aa6b8;
  --amber: #f0b429;
  --amber-dim: rgba(240, 180, 41, .14);
  --green: #3ddc97;
  --green-dim: rgba(61, 220, 151, .14);
  --red: #ff5d73;
  --red-dim: rgba(255, 93, 115, .14);
  --cyan: #7fd3ff;
  --cyan-dim: rgba(127, 211, 255, .12);
  --shadow: 0 18px 50px rgba(0, 0, 0, .35);
  --r: 18px;
}
* { box-sizing: border-box; }
html, body { margin: 0; padding: 0; }
body {
  font-family: "Segoe UI", system-ui, sans-serif;
  color: var(--text);
  background:
    radial-gradient(1000px 500px at 90% -10%, rgba(240, 180, 41, .16), transparent 55%),
    radial-gradient(800px 420px at -10% 10%, rgba(127, 211, 255, .12), transparent 50%),
    var(--bg);
  min-height: 100vh;
  padding: 20px 16px 130px;
}
button, input, select { font: inherit; color: inherit; }
code { font-family: ui-monospace, Consolas, monospace; }
.app { max-width: 1080px; margin: 0 auto; }
header {
  display: flex; justify-content: space-between; gap: 16px; align-items: flex-end;
  margin-bottom: 18px;
}
.brand { display: flex; gap: 14px; align-items: center; }
.mark {
  width: 46px; height: 46px; border-radius: 14px;
  background: linear-gradient(160deg, #ffd36a, #e09416);
  display: grid; place-items: center; color: #2a1b04; font-weight: 800;
  box-shadow: 0 8px 24px rgba(240, 180, 41, .28);
}
h1 { font-size: 22px; margin: 0; letter-spacing: -.03em; }
.sub { color: var(--muted); font-size: 13px; margin-top: 3px; }
.pill {
  border: 1px solid var(--line); background: rgba(255,255,255,.03);
  border-radius: 999px; padding: 8px 12px; font-size: 13px; color: var(--muted);
}
.pill b { color: var(--text); font-weight: 650; }
.pill.on { color: var(--green); border-color: rgba(61, 220, 151, .35); background: var(--green-dim); }
.pill.off { color: var(--red); border-color: rgba(255, 93, 115, .35); background: var(--red-dim); }
.banner {
  display: none; margin-bottom: 14px; padding: 12px 14px; border-radius: 14px;
  background: var(--red-dim); border: 1px solid rgba(255, 93, 115, .35); color: #ffd0d7;
  line-height: 1.45;
}
.banner.show { display: block; }
.banner.warn { background: var(--amber-dim); border-color: rgba(240, 180, 41, .4); color: #ffe7b5; }
.banner.info { background: var(--cyan-dim); border-color: rgba(127, 211, 255, .3); color: #d7f3ff; }
.grid { display: grid; grid-template-columns: 1.15fr .85fr; gap: 14px; }
.card {
  background: linear-gradient(180deg, rgba(255,255,255,.025), transparent 28%), var(--card);
  border: 1px solid var(--line); border-radius: var(--r); padding: 16px;
  box-shadow: var(--shadow);
}
.card h2 { margin: 0 0 4px; font-size: 15px; letter-spacing: .04em; text-transform: uppercase; color: var(--amber); }
.hint { color: var(--muted); font-size: 13px; line-height: 1.45; margin: 0 0 14px; }
.hero { display: grid; grid-template-columns: 150px 1fr; gap: 16px; align-items: center; }
.ring {
  width: 132px; height: 132px; border-radius: 50%;
  display: grid; place-items: center; text-align: center;
  background:
    radial-gradient(circle at 50% 50%, #10192b 0 54%, transparent 55%),
    conic-gradient(from 210deg, var(--amber), #fff1cc, var(--amber));
  box-shadow: inset 0 0 0 1px rgba(255,255,255,.06);
}
.ring.off { background: radial-gradient(circle at 50% 50%, #10192b 0 54%, transparent 55%), conic-gradient(#3a4458, #3a4458); }
.ring.full { background: radial-gradient(circle at 50% 50%, #10192b 0 54%, transparent 55%), conic-gradient(var(--green), #d8ffe9, var(--green)); }
.ring.cc, .ring.cv { animation: glow 1.6s ease-in-out infinite; }
.ring.trickle { animation: glow 2.8s ease-in-out infinite; }
.ring b { display: block; font-size: 18px; }
.ring span { color: var(--muted); font-size: 11px; letter-spacing: .08em; text-transform: uppercase; }
@keyframes glow { 50% { box-shadow: 0 0 0 8px rgba(240, 180, 41, .18); } }
.stats { display: grid; grid-template-columns: 1fr 1fr; gap: 8px; }
.stat {
  background: var(--card2); border-radius: 12px; padding: 10px 12px; border: 1px solid var(--line);
}
.stat em { display: block; font-style: normal; color: var(--muted); font-size: 11px; letter-spacing: .08em; text-transform: uppercase; }
.stat strong { display: block; margin-top: 3px; font-size: 16px; }
.row { display: flex; justify-content: space-between; gap: 12px; align-items: center; margin: 10px 0; }
.row label.title { font-weight: 650; }
.split { display: grid; grid-template-columns: 1fr 1fr; gap: 10px; }
.field { background: var(--card2); border: 1px solid var(--line); border-radius: 14px; padding: 12px; }
.field .top { display: flex; justify-content: space-between; gap: 8px; align-items: baseline; }
.field .top b { font-variant-numeric: tabular-nums; font-size: 20px; }
.amps { color: var(--amber); }
.amps.bad { color: var(--red); }
input[type=range] { width: 100%; margin: 12px 0 4px; accent-color: var(--amber); }
select, input[type=number] {
  width: 100%; background: #0c1424; border: 1px solid var(--line); border-radius: 10px;
  padding: 8px 10px; outline: none;
}
input[type=number] { width: 120px; }
.presets { display: flex; flex-wrap: wrap; gap: 6px; margin-top: 8px; }
.presets button, .seg button, .ghost, .go, .stop {
  border-radius: 999px; border: 1px solid var(--line); background: transparent;
  padding: 7px 11px; cursor: pointer;
}
.actions { display: flex; flex-wrap: wrap; gap: 8px; margin-top: 4px; }
.stop {
  background: var(--red-dim); border-color: rgba(255, 93, 115, .45); color: #ffd0d7;
}
.presets button.on, .seg button.on { background: var(--amber-dim); border-color: rgba(240,180,41,.5); color: var(--amber); }
.seg { display: flex; gap: 6px; flex-wrap: wrap; }
.switch { position: relative; width: 52px; height: 30px; flex: 0 0 auto; }
.switch input { opacity: 0; width: 0; height: 0; }
.switch i {
  position: absolute; inset: 0; background: #2a354b; border-radius: 999px; transition: .2s;
}
.switch i:before {
  content: ""; position: absolute; width: 22px; height: 22px; left: 4px; top: 4px;
  background: white; border-radius: 50%; transition: .2s;
}
.switch input:checked + i { background: #d89a16; }
.switch input:checked + i:before { transform: translateX(22px); }
.mini { font-size: 12px; color: var(--muted); line-height: 1.4; }
table { width: 100%; border-collapse: collapse; font-variant-numeric: tabular-nums; font-size: 13px; }
th, td { text-align: left; padding: 7px 6px; border-bottom: 1px solid var(--line); }
th { color: var(--muted); font-weight: 600; font-size: 11px; letter-spacing: .06em; text-transform: uppercase; }
.wide { grid-column: 1 / -1; }
.dock {
  position: fixed; left: 0; right: 0; bottom: 0; padding: 12px 16px calc(12px + env(safe-area-inset-bottom));
  background: rgba(7, 16, 28, .9); backdrop-filter: blur(10px); border-top: 1px solid var(--line);
}
.dock .inner { max-width: 1080px; margin: 0 auto; display: flex; gap: 12px; align-items: center; }
.dock p { margin: 0; flex: 1; color: var(--muted); font-size: 13px; line-height: 1.35; }
.go {
  background: linear-gradient(180deg, #ffd36a, #e09416); color: #2a1b04; border: 0;
  font-weight: 750; padding: 12px 18px;
}
.go:disabled, .ghost:disabled, .stop:disabled { opacity: .45; cursor: not-allowed; }
.wire {
  font-family: ui-monospace, Consolas, monospace; font-size: 12px; line-height: 1.55;
  white-space: pre-wrap; color: #d5deee; background: #0c1424; padding: 12px; border-radius: 12px;
}
@media (max-width: 800px) {
  .grid, .hero, .split, .stats { grid-template-columns: 1fr; }
  header { flex-direction: column; align-items: flex-start; }
  .ring { margin: 0 auto; }
}
</style>
</head>
<body>
<div class="app">
  <header>
    <div class="brand">
      <div class="mark">IP</div>
      <div>
        <h1>IP2365 Console</h1>
        <div class="sub">Read, monitor, and set every register in the V1.0 datasheet</div>
      </div>
    </div>
    <div id="link" class="pill">Looking for the charger</div>
  </header>

  <div id="alert" class="banner"></div>

  <div class="grid">
    <section class="card">
      <h2>Live</h2>
      <p class="hint">The chip reports phase, full, NTC, and input overvoltage. It has no voltage or current ADC.</p>
      <div class="hero">
        <div id="ring" class="ring off"><div class="in"><span>Phase</span><b id="phase">--</b></div></div>
        <div class="stats">
          <div class="stat"><em>Charge</em><strong id="s-chg">--</strong></div>
          <div class="stat"><em>Full flag</em><strong id="s-full">--</strong></div>
          <div class="stat"><em>NTC</em><strong id="s-ntc">--</strong></div>
          <div class="stat"><em>Input OV</em><strong id="s-ov">--</strong></div>
        </div>
      </div>
    </section>

    <section class="card">
      <h2>Charger enable</h2>
      <p class="hint">SYS_CTL1 bit 0 stops the charge current. 0 stops charging. 1 allows it. The pack stays connected. Stop and Allow write that bit immediately. The switch below is included the next time you press Apply. This datasheet uses address 0x01. Some IP2365_LFP boards use 0x00.</p>
      <div class="actions">
        <button type="button" class="stop" id="stop">Stop charging</button>
        <button type="button" class="ghost" id="start">Allow charging</button>
      </div>
      <div class="row">
        <label class="title" for="chg">Charging allowed</label>
        <label class="switch"><input id="chg" type="checkbox"><i></i></label>
      </div>
      <div class="seg" id="sysseg">
        <button type="button" class="on" data-sys="1">Enable register 0x01</button>
        <button type="button" data-sys="0">Enable register 0x00</button>
      </div>
      <p class="mini" id="sysbits" style="margin-top:10px"></p>
      <h2 style="margin-top:18px">Factory settings</h2>
      <p class="hint">There is no reset command. This writes the power-up fields: charging on, both onboard current resistors in use, ISET code 9 (0.95 A before the resistor), NTC on, stop when VIN is above 27 V, LED blinks while charging and stays on when full. Removing VIN power reloads the same defaults, including reserved bits this button leaves alone.</p>
      <div class="actions">
        <button type="button" class="ghost" id="factory">Restore factory settings</button>
      </div>
    </section>

    <section class="card wide">
      <h2>Current limits</h2>
      <p class="hint">ISET = code × 0.1 A + 0.05 A. With the resistor bit on, actual = ISET × 75k / R. The chip uses the battery limit and the input limit together: battery amps stay at the battery setting until input power would exceed the input setting. Battery current above 3.05 A is rejected. Both sides at 0 ohm is rejected.</p>
      <div class="split">
        <div class="field" id="box-bat">
          <div class="top"><span>Battery BAT_ISET</span><b class="amps" id="bat-a">--</b></div>
          <input id="ibat" type="range" min="0" max="63" step="1">
          <div class="mini" id="bat-d"></div>
          <div class="row">
            <span class="mini">Use RICHG resistor</span>
            <label class="switch"><input id="ibat_r" type="checkbox"><i></i></label>
          </div>
          <div class="row">
            <span class="mini">RICHG ohms</span>
            <input id="r_bat" type="number" min="0" max="1000000" step="100" placeholder="ohms">
          </div>
          <div class="presets" data-for="r_bat">
            <button type="button" data-r="25000">25k</button>
            <button type="button" data-r="37500">37.5k</button>
            <button type="button" data-r="50000">50k</button>
            <button type="button" data-r="75000">75k</button>
            <button type="button" data-r="0">0 ohm</button>
          </div>
        </div>
        <div class="field" id="box-vin">
          <div class="top"><span>Input VIN_ISET</span><b class="amps" id="vin-a">--</b></div>
          <input id="ivin" type="range" min="0" max="63" step="1">
          <div class="mini" id="vin-d"></div>
          <div class="row">
            <span class="mini">Use RIADP resistor</span>
            <label class="switch"><input id="ivin_r" type="checkbox"><i></i></label>
          </div>
          <div class="row">
            <span class="mini">RIADP ohms</span>
            <input id="r_vin" type="number" min="0" max="1000000" step="100" placeholder="ohms">
          </div>
          <div class="presets" data-for="r_vin">
            <button type="button" data-r="37500">37.5k</button>
            <button type="button" data-r="50000">50k</button>
            <button type="button" data-r="62500">62.5k</button>
            <button type="button" data-r="75000">75k</button>
            <button type="button" data-r="0">0 ohm</button>
          </div>
        </div>
      </div>
    </section>

    <section class="card">
      <h2>NTC</h2>
      <p class="hint">Thresholds are voltages at the NTC pin with its 20 µA source. Hot stops charge. Warm is the mid threshold, where the datasheet halves the current. Cold stops charge. Tie NTC to ground with 51k if you turn this off. Do not leave the pin open.</p>
      <div class="row">
        <span>NTC protection</span>
        <label class="switch"><input id="ntc_en" type="checkbox"><i></i></label>
      </div>
      <div class="row"><span class="mini">Hot</span><select id="ntc_hi">
        <option value="0">0.56 V</option><option value="1">0.49 V</option>
        <option value="2">0.43 V</option><option value="3">0.38 V</option>
      </select></div>
      <div class="row"><span class="mini">Warm</span><select id="ntc_mid">
        <option value="0">0.60 V</option><option value="1">0.58 V</option>
        <option value="2">0.56 V</option><option value="3">0.54 V</option>
      </select></div>
      <div class="row"><span class="mini">Cold</span><select id="ntc_lo">
        <option value="0">1.52 V</option><option value="1">1.49 V</option>
        <option value="2">1.44 V</option><option value="3">1.32 V</option>
      </select></div>
    </section>

    <section class="card">
      <h2>Input overvoltage</h2>
      <p class="hint">Mode 1 is the standard part: stop above 27 V on VIN, restart below 25 V. Mode 0 compares the VINSEN pin with the threshold below. VINSEN overvoltage is a custom option in the datasheet.</p>
      <div class="seg" id="ovseg">
        <button type="button" class="on" data-mode="1">VIN 27 V</button>
        <button type="button" data-mode="0">VINSEN pin</button>
      </div>
      <div class="row" style="margin-top:12px"><span class="mini">VINSEN threshold</span><select id="ov_lvl">
        <option value="0">3.0 V</option><option value="1">2.8 V</option>
        <option value="2">2.6 V</option><option value="3">2.2 V</option>
      </select></div>
      <h2 style="margin-top:18px">Charge LED</h2>
      <p class="hint">Factory behavior is blink while charging and solid when full.</p>
      <div class="row"><span class="mini">While charging</span><select id="led_c">
        <option value="0">Off</option><option value="2">Blink</option><option value="3">On</option>
      </select></div>
      <div class="row"><span class="mini">When full</span><select id="led_f">
        <option value="0">Off</option><option value="1">On</option>
      </select></div>
    </section>

    <section class="card wide">
      <h2>Set by resistors, not by I2C</h2>
      <p class="hint">These are real charger parameters. This datasheet does not give them registers. The pack picker is a label on this phone only.</p>
      <div class="row">
        <span>Cells on this board</span>
        <div class="seg" id="cellseg">
          <button type="button" data-n="1">1S 4.2 V</button>
          <button type="button" class="on" data-n="2">2S 8.4 V</button>
          <button type="button" data-n="3">3S 12.6 V</button>
          <button type="button" data-n="4">4S 16.8 V</button>
        </div>
      </div>
      <p class="mini" id="cellnote"></p>
      <p class="mini">FB target is 2.1 V. Vfull = 2.1 × (1 + RFB2 / RFB1) with 0.1% resistors: 100k/100k, 100k/300k, 100k/500k, 100k/700k. Trickle while FB is below 1.5 V at about 100 mA. Constant voltage above 2.075 V. Recharge below 2.05 V. Input undervoltage is the VINSEN divider: the pin regulates near 1.5 V and standby starts below 1.3 V. Thermal stop is 140 °C, restart at 100 °C. Switch frequency is 250 kHz. VIN must stay at least 0.8 V above the full pack voltage, and at or below 24 V in normal use.</p>
    </section>

    <section class="card wide">
      <h2>Registers</h2>
      <p class="hint">Raw bytes from the last good read. Reserved bits are left untouched on write.</p>
      <table>
        <thead><tr><th>Register</th><th>Addr</th><th>Hex</th><th>Binary</th><th>Meaning</th></tr></thead>
        <tbody id="regs"></tbody>
      </table>
    </section>

    <section class="card wide">
      <h2>Wiring</h2>
      <div class="wire">ESP32 GPIO21 SDA  -- level shifter --  IP2365 pin 9 SDA
ESP32 GPIO22 SCL  -- level shifter --  IP2365 pin 7 SCL
ESP32 GND  ------------------------  IP2365 GND
Pull-ups: 2.2k from SDA and SCL to 5 V on the IP2365 side

I2C high is 5 V. Do not wire the pins straight into the ESP32.

Power order for this module:
  1. Power the ESP32 and wait until this page is up.
  2. Then turn charger VIN on.
If VIN was already on, I2C stays dead. Turn VIN off for 2 seconds,
then turn it on again. Resetting the ESP32 does not start I2C mode.

VINSEN below 1.3 V is standby: I2C stops and registers reset.
Address 0x75 at 100 kHz. Wi-Fi AP: IP2365-Monitor / smart-charge
Page: http://192.168.4.1</div>
    </section>
  </div>
</div>

<div class="dock">
  <div class="inner">
    <p id="dock">Waiting for a reading.</p>
    <button class="ghost" id="revert" type="button">Revert</button>
    <button class="go" id="apply" type="button">Apply</button>
  </div>
</div>

<script>
var live = null;
var form = null;
var dirty = false;
var painting = false;
var sticky = "";
var cells = 2;

var NTC = {0: "Hot, charge stopped", 4: "Warm, current reduced", 6: "Normal", 7: "Cold, charge stopped"};
var PHASE = {0: "Trickle", 1: "Constant current", 3: "Constant voltage"};
var REGNAME = {
  0: "undocumented / LFP enable", 1: "SYS_CTL1 enable", 4: "VINOV_SET",
  5: "NTC_CTL", 15: "R_ISET", 25: "VIN_ISET", 26: "LED_REG",
  31: "BAT_ISET", 34: "NTC_STAT", 43: "CHG_FULL"
};

function $(id) { return document.getElementById(id); }
function loadStore() {
  try {
    var s = JSON.parse(localStorage.getItem("ip2365") || "{}");
    if (s.cells) cells = s.cells;
    return s;
  } catch (e) { return {}; }
}
function saveStore() {
  try {
    localStorage.setItem("ip2365", JSON.stringify({
      cells: cells, r_bat: $("r_bat").value, r_vin: $("r_vin").value
    }));
  } catch (e) {}
}
function isetMa(code) { return code * 100 + 50; }
function fmtMa(ma) { return (ma / 1000).toFixed(2) + " A"; }
function limitOf(code, useR, rStr) {
  var iset = isetMa(code);
  if (!useR) return {text: fmtMa(iset) + " from the register", ma: iset, inf: false, missing: false};
  if (rStr === "") return {text: "enter the resistor", ma: 0, inf: false, missing: true};
  var r = parseInt(rStr, 10);
  if (isNaN(r) || r < 0) return {text: "enter the resistor", ma: 0, inf: false, missing: true};
  if (r === 0) return {text: "unlimited (0 ohm)", ma: 0, inf: true, missing: false};
  var ma = Math.round(iset * 75000 / r);
  return {text: fmtMa(ma) + " after " + (r / 1000) + "k", ma: ma, inf: false, missing: false};
}
function mark() { if (!painting) dirty = true; paintDock(); }
function readForm() {
  return {
    sys: document.querySelector("#sysseg button.on").getAttribute("data-sys") === "0" ? 0 : 1,
    chg: $("chg").checked ? 1 : 0,
    ov_mode: document.querySelector("#ovseg button.on").getAttribute("data-mode") === "0" ? 0 : 1,
    ov_lvl: parseInt($("ov_lvl").value, 10),
    ntc_en: $("ntc_en").checked ? 1 : 0,
    ntc_hi: parseInt($("ntc_hi").value, 10),
    ntc_mid: parseInt($("ntc_mid").value, 10),
    ntc_lo: parseInt($("ntc_lo").value, 10),
    ibat_r: $("ibat_r").checked ? 1 : 0,
    ivin_r: $("ivin_r").checked ? 1 : 0,
    ibat: parseInt($("ibat").value, 10),
    ivin: parseInt($("ivin").value, 10),
    led_c: parseInt($("led_c").value, 10),
    led_f: parseInt($("led_f").value, 10),
    r_bat: $("r_bat").value,
    r_vin: $("r_vin").value
  };
}
function rSend(useR, text) {
  if (!useR) return -1;
  if (text === "") return -1;
  var r = parseInt(text, 10);
  if (isNaN(r)) return -1;
  return r;
}
function paintSeg(id, attr, value) {
  var nodes = document.querySelectorAll("#" + id + " button");
  for (var i = 0; i < nodes.length; i++) {
    nodes[i].className = nodes[i].getAttribute(attr) === String(value) ? "on" : "";
  }
}
function paintForm(f) {
  painting = true;
  $("chg").checked = !!f.chg;
  paintSeg("sysseg", "data-sys", f.sys);
  paintSeg("ovseg", "data-mode", f.ov_mode);
  $("ov_lvl").value = String(f.ov_lvl);
  $("ntc_en").checked = !!f.ntc_en;
  $("ntc_hi").value = String(f.ntc_hi);
  $("ntc_mid").value = String(f.ntc_mid);
  $("ntc_lo").value = String(f.ntc_lo);
  $("ibat_r").checked = !!f.ibat_r;
  $("ivin_r").checked = !!f.ivin_r;
  $("ibat").value = String(f.ibat);
  $("ivin").value = String(f.ivin);
  $("led_c").value = (f.led_c === 1) ? "0" : String(f.led_c);
  $("led_f").value = String(f.led_f);
  if (f.r_bat !== undefined) $("r_bat").value = f.r_bat;
  if (f.r_vin !== undefined) $("r_vin").value = f.r_vin;
  paintSeg("cellseg", "data-n", cells);
  painting = false;
  paintCurrents();
}
function formFromLive(s, keepR) {
  var prev = keepR ? readForm() : null;
  var store = loadStore();
  return {
    sys: s.sys, chg: s.chg, ov_mode: s.ov_mode, ov_lvl: s.ov_lvl,
    ntc_en: s.ntc_en, ntc_hi: s.ntc_hi, ntc_mid: s.ntc_mid, ntc_lo: s.ntc_lo,
    ibat_r: s.ibat_r, ivin_r: s.ivin_r, ibat: s.ibat, ivin: s.ivin,
    led_c: s.led_c, led_f: s.led_f,
    r_bat: prev ? prev.r_bat : (store.r_bat || ""),
    r_vin: prev ? prev.r_vin : (store.r_vin || "")
  };
}
function paintCurrents() {
  var f = readForm();
  var b = limitOf(f.ibat, f.ibat_r, f.r_bat);
  var v = limitOf(f.ivin, f.ivin_r, f.r_vin);
  $("bat-a").textContent = b.text;
  $("vin-a").textContent = v.text;
  $("bat-a").className = "amps" + ((!b.inf && !b.missing && b.ma > 3050) || b.inf ? " bad" : "");
  $("vin-a").className = "amps" + (v.inf ? " bad" : "");
  $("bat-d").textContent = "Register code " + f.ibat + "  ·  ISET " + fmtMa(isetMa(f.ibat));
  $("vin-d").textContent = "Register code " + f.ivin + "  ·  ISET " + fmtMa(isetMa(f.ivin));
  var note = "Display only. Full voltage for this label is " + (cells * 4.2).toFixed(1) + " V. VIN must be at least " + (cells * 4.2 + 0.8).toFixed(1) + " V.";
  $("cellnote").textContent = note;
  return {f: f, b: b, v: v};
}
function currentsSame(f) {
  if (!live || !live.seen) return false;
  return f.ibat === live.ibat && f.ibat_r === live.ibat_r && f.ivin === live.ivin && f.ivin_r === live.ivin_r;
}
function gate(cv) {
  var b = cv.b, v = cv.v;
  var same = currentsSame(cv.f);
  if (!live || !live.seen) return "The charger is not answering on I2C.";
  if (b.missing && !same) return "Enter RICHG, or turn battery resistor mode off.";
  if (v.missing && !same) return "Enter RIADP, or turn input resistor mode off.";
  if (b.inf && v.inf) return "Both sides are 0 ohm. That can push the chip past 5 A.";
  if (!b.inf && !b.missing && b.ma > 3050) return "Battery current is " + fmtMa(b.ma) + ". The limit is 3.05 A.";
  if (b.inf) return "Battery side is unlimited. Apply will ask you to confirm. Input limit is " + (v.inf ? "unlimited" : v.text) + ".";
  if (b.missing) return "Current registers are unchanged. Enter RICHG and RIADP when you want the amp readout.";
  var extra = "";
  if (v.inf) extra = " Input side is unlimited, so the battery setting is the cap.";
  return "Battery limit " + b.text + "." + extra + (dirty ? " Unsaved changes." : " Matches the last read.");
}
function paintDock() {
  var cv = paintCurrents();
  var same = currentsSame(cv.f);
  $("dock").textContent = gate(cv);
  var blocked = (!live || !live.seen) || (cv.b.missing && !same) || (cv.v.missing && !same) ||
    (cv.b.inf && cv.v.inf) || (!cv.b.inf && !cv.b.missing && cv.b.ma > 3050);
  $("apply").disabled = blocked;
}
function bits(n) {
  var s = "";
  for (var i = 7; i >= 0; i--) s += (n >> i) & 1;
  return s;
}
function hex(n) { return "0x" + ("0" + n.toString(16)).slice(-2).toUpperCase(); }
function paintStatus(s) {
  var link = $("link");
  if (!s.seen) {
    link.className = "pill off";
    link.innerHTML = "<b>I2C offline</b>";
  } else {
    link.className = "pill on";
    link.innerHTML = "<b>I2C online</b> · " + (s.age / 1000).toFixed(1) + "s";
  }
  var phase = s.full ? "Full" : (PHASE[s.phase] || ("Code " + s.phase));
  $("phase").textContent = s.seen ? phase : "--";
  var ring = $("ring");
  ring.className = "ring " + (!s.seen ? "off" : s.full ? "full" : s.phase === 1 ? "cc" : s.phase === 0 ? "trickle" : s.phase === 3 ? "cv" : "off");
  $("s-chg").textContent = s.seen ? (s.chg ? "Enabled" : "Stopped") : "--";
  $("stop").disabled = !s.seen;
  $("start").disabled = !s.seen;
  $("factory").disabled = !s.seen;
  $("s-full").textContent = s.seen ? (s.full ? "Full" : "Not full") : "--";
  $("s-ntc").textContent = s.seen ? (NTC[s.ntc] || ("Code " + s.ntc)) : "--";
  $("s-ov").textContent = s.seen ? (s.vin_ov ? "Overvoltage" : "Normal") : "--";
  $("sysbits").textContent = s.seen
    ? ("Bit 0 at 0x01 is " + s.chg01 + ". Bit 0 at 0x00 is " + s.chg00 + ". Writes go to 0x" + (s.sys ? "01." : "00."))
    : "No register read yet.";

  if (s.err) sticky = s.err;
  var alert = $("alert");
  alert.className = "banner";
  if (!s.seen) {
    alert.className = "banner show";
    alert.textContent = "No answer from address 0x75. Power the ESP32 first, then turn charger VIN off for 2 seconds and back on. Resetting the ESP32 does not start I2C mode. VINSEN below 1.3 V also turns I2C off.";
  } else if (sticky) {
    alert.className = "banner show";
    alert.textContent = sticky;
  } else if (s.vin_ov) {
    alert.className = "banner show";
    alert.textContent = "VIN overvoltage is set. Charging stays off until the input falls back into range.";
  } else if (s.ntc === 0) {
    alert.className = "banner show";
    alert.textContent = "NTC reports hot. The chip stops charging.";
  } else if (s.ntc === 7) {
    alert.className = "banner show";
    alert.textContent = "NTC reports cold. The chip stops charging.";
  } else if (s.ntc === 4) {
    alert.className = "banner show warn";
    alert.textContent = "NTC reports warm. The datasheet cuts the charge current to about half.";
  }

  var rows = "";
  for (var i = 0; i < s.raw.length; i++) {
    var r = s.raw[i];
    rows += "<tr><td>" + (REGNAME[r.a] || "") + "</td><td>" + hex(r.a) + "</td><td>" + (s.seen ? hex(r.v) : "--") +
      "</td><td>" + (s.seen ? bits(r.v) : "--") + "</td><td class='mini'>" + meaning(r.a, r.v, s.seen) + "</td></tr>";
  }
  $("regs").innerHTML = rows;
}
function meaning(a, v, seen) {
  if (!seen) return "";
  if (a === 0) return "bit0 is " + (v & 1) + ". Used as charger enable on the LFP manual.";
  if (a === 1) return (v & 1) ? "charger enabled" : "charger stopped";
  if (a === 4) return ((v >> 1) & 1) ? "VIN 27 V mode" : "VINSEN mode";
  if (a === 5) return (v & 1) ? "NTC on" : "NTC off";
  if (a === 15) return "ICHG resistor " + (((v >> 3) & 1) ? "on" : "off") + ", IADP resistor " + (((v >> 2) & 1) ? "on" : "off");
  if (a === 25 || a === 31) return "ISET " + fmtMa(isetMa(v & 63));
  if (a === 26) return "charge LED code " + ((v >> 4) & 3) + ", full LED " + ((v >> 1) & 1);
  if (a === 34) return (NTC[ (v >> 4) & 7 ] || "NTC code") + ((v & 1) ? ", VIN OV" : "");
  if (a === 43) return ((v >> 5) & 1 ? "full, " : "") + (PHASE[v & 7] || ("phase " + (v & 7)));
  return "";
}
function applyLive(s) {
  live = s;
  paintStatus(s);
  if (!form) {
    form = formFromLive(s, false);
    dirty = false;
    paintForm(form);
  } else if (!dirty && s.seen) {
    var keep = readForm();
    form = formFromLive(s, false);
    form.r_bat = keep.r_bat;
    form.r_vin = keep.r_vin;
    paintForm(form);
  } else {
    paintDock();
  }
}
function poll() {
  fetch("/api/state", {cache: "no-store"}).then(function (r) { return r.json(); }).then(applyLive).catch(function () {
    var alert = $("alert");
    alert.className = "banner show";
    alert.textContent = "The ESP32 page is open, but the status request failed.";
  });
}
function postSettings(url, body) {
  $("apply").disabled = true;
  $("stop").disabled = true;
  $("start").disabled = true;
  $("factory").disabled = true;
  fetch(url, {
    method: "POST",
    headers: {"Content-Type": "application/x-www-form-urlencoded"},
    body: body.toString()
  }).then(function (r) { return r.json(); }).then(function (s) {
    saveStore();
    if (s.err) {
      applyLive(s);
      return;
    }
    sticky = "";
    dirty = false;
    form = null;
    applyLive(s);
  }).catch(function () {
    sticky = "The request failed.";
    if (live) paintStatus(live);
    paintDock();
  });
}
function setCharge(on) {
  if (!live || !live.seen) return;
  var ask = on
    ? "Allow charging now?"
    : "Stop charging now? The battery stays connected. Only the charge current stops.";
  if (!window.confirm(ask)) return;
  var body = new URLSearchParams();
  body.set("sys", String(readForm().sys));
  body.set("chg", on ? "1" : "0");
  postSettings("/api/charge", body);
}
function restoreFactory() {
  if (!live || !live.seen) return;
  var f = readForm();
  var b = limitOf(9, 1, f.r_bat);
  var v = limitOf(9, 1, f.r_vin);
  if (b.inf) {
    window.alert("RICHG is 0 ohm. Factory mode would not limit battery current.");
    return;
  }
  if (!b.missing && b.ma > 3050) {
    window.alert("That RICHG with code 9 is " + fmtMa(b.ma) + ". The limit is 3.05 A.");
    return;
  }
  var lines = [
    "Restore the power-up register fields?",
    "",
    "Charging: on",
    "Battery and input: onboard resistors, ISET code 9 (0.95 A before the resistor)",
    "NTC: on, hot 0.56 V, warm 0.58 V, cold 1.49 V",
    "Input overvoltage: stop above 27 V",
    "LED: blink while charging, on when full"
  ];
  if (b.missing) lines.push("", "RICHG was left blank, so the resistor on the board stays in control.");
  else lines.push("", "Battery current with the ohm value on this page: " + b.text + ".");
  if (v.inf) lines.push("RIADP is 0 ohm, so the input side will not limit current.");
  if (!window.confirm(lines.join("\n"))) return;
  var body = new URLSearchParams();
  body.set("r_bat", String(rSend(1, f.r_bat)));
  body.set("r_vin", String(rSend(1, f.r_vin)));
  postSettings("/api/defaults", body);
}
function apply() {
  var cv = paintCurrents();
  var f = cv.f;
  var lines = [
    "Write these settings to the IP2365?",
    "",
    "Charging: " + (f.chg ? "ON" : "OFF"),
    "Enable register: 0x0" + f.sys,
    "Battery: " + cv.b.text,
    "Input: " + cv.v.text,
    "NTC: " + (f.ntc_en ? "ON" : "OFF"),
    "Overvoltage mode: " + (f.ov_mode ? "VIN 27 V" : "VINSEN pin")
  ];
  if (cv.b.inf || cv.v.inf) {
    lines.push("");
    lines.push("One side is a 0 ohm short, so that side does not limit current.");
  }
  if (!window.confirm(lines.join("\n"))) return;
  var body = new URLSearchParams();
  var keys = ["sys","chg","ov_mode","ov_lvl","ntc_en","ntc_hi","ntc_mid","ntc_lo","ibat_r","ivin_r","ibat","ivin","led_c","led_f"];
  for (var i = 0; i < keys.length; i++) body.set(keys[i], String(f[keys[i]]));
  body.set("r_bat", String(rSend(f.ibat_r, f.r_bat)));
  body.set("r_vin", String(rSend(f.ivin_r, f.r_vin)));
  body.set("ack", "1");
  postSettings("/api/apply", body);
}

document.querySelectorAll("input, select").forEach(function (el) {
  el.addEventListener("input", mark);
  el.addEventListener("change", mark);
});
document.querySelectorAll(".seg button").forEach(function (b) {
  b.addEventListener("click", function () {
    var parent = b.parentNode;
    var kids = parent.querySelectorAll("button");
    for (var i = 0; i < kids.length; i++) kids[i].className = "";
    b.className = "on";
    if (parent.id === "cellseg") {
      cells = parseInt(b.getAttribute("data-n"), 10);
      saveStore();
      paintCurrents();
      return;
    }
    mark();
  });
});
document.querySelectorAll(".presets button").forEach(function (b) {
  b.addEventListener("click", function () {
    var id = b.parentNode.getAttribute("data-for");
    $(id).value = b.getAttribute("data-r");
    if (id === "r_bat") $("ibat_r").checked = true;
    if (id === "r_vin") $("ivin_r").checked = true;
    saveStore();
    mark();
  });
});
$("apply").addEventListener("click", apply);
$("stop").addEventListener("click", function () { setCharge(false); });
$("start").addEventListener("click", function () { setCharge(true); });
$("factory").addEventListener("click", restoreFactory);
$("revert").addEventListener("click", function () {
  if (!live) return;
  sticky = "";
  dirty = false;
  form = formFromLive(live, true);
  paintForm(form);
  paintStatus(live);
});

loadStore();
paintSeg("cellseg", "data-n", cells);
poll();
setInterval(poll, 1000);
</script>
</body>
</html>
)page";

static void handleRoot() {
  server.sendHeader("Cache-Control", "no-store");
  server.send_P(200, "text/html; charset=utf-8", PAGE);
}

static void explainNoAck() {
  Serial.println("The IP2365 is not answering. Check these, in order:");
  Serial.println("  1. The ESP32 must already be running. Then cycle charger VIN.");
  Serial.println("     Turn VIN off, wait 2 seconds, then turn VIN back on.");
  Serial.println("     SDA and SCL must already be high when VIN rises, or I2C stays off.");
  Serial.println("     Powering VIN first, or resetting only the ESP32, leaves I2C off.");
  Serial.println("  2. VINSEN must be above 1.5 V. Below 1.3 V the chip is in standby and I2C is off.");
  Serial.println("  3. Chip pin 9 is SDA, chip pin 7 is SCL, and GND is common.");
  Serial.println("     I2C high on this chip is 5 V. Use a level shifter. ESP32 pins are not 5 V tolerant.");
  Serial.println("     Put 2.2k pull-ups to 5 V on the charger side of the shifter.");
  Serial.println("     Power the shifter's high side from 5 V. An unpowered shifter clamps SDA and SCL low.");
  Serial.println("  4. If the wires are on other pins, type:  pins 18 19");
  Serial.println("     Commands: search, scan, pins <sda> <scl>");
}

static int countDevices() {
  int found = 0;
  for (uint8_t addr = 1; addr < 127; addr++) {
    if (pingAddr(addr) == 0) {
      Serial.printf("  device at 0x%02X%s\n", addr, addr == kI2cAddr ? "  <- IP2365" : "");
      found++;
    }
    yield();
  }
  return found;
}

static bool tryPair(int sda, int scl, bool quiet) {
  if (!pinAllowed(sda) || !pinAllowed(scl) || sda == scl) return false;
  pinMode(sda, INPUT_PULLUP);
  pinMode(scl, INPUT_PULLUP);
  delay(2);
  int sdaLvl = digitalRead(sda);
  int sclLvl = digitalRead(scl);
  uint8_t err = 5;
  if (sdaLvl && sclLvl) {
    i2cBegin(sda, scl);
    err = pingAddr(kI2cAddr);
  }
  if (!quiet) {
    Serial.printf("  SDA %2d %s  SCL %2d %s  %s\n",
                  sda, sdaLvl ? "HIGH" : "LOW ",
                  scl, sclLvl ? "HIGH" : "LOW ",
                  (!sdaLvl || !sclLvl) ? "line idle is low" : i2cErrText(err));
  }
  return sdaLvl && sclLvl && err == 0;
}

static bool searchPairs() {
  static const int pairs[][2] = {
      {21, 22}, {22, 21}, {18, 19}, {19, 18}, {25, 26}, {26, 25},
      {32, 33}, {33, 32}, {16, 17}, {17, 16}, {4, 5},   {5, 4},
      {13, 14}, {14, 13}, {23, 27}, {27, 23},
  };
  Serial.println("Searching pin pairs for I2C address 0x75...");
  for (unsigned i = 0; i < sizeof(pairs) / sizeof(pairs[0]); i++) {
    if (tryPair(pairs[i][0], pairs[i][1], false)) {
      Serial.printf("Charger answered. SDA GPIO%d, SCL GPIO%d.\n", kSdaPin, kSclPin);
      return true;
    }
  }
  i2cBegin(21, 22);
  Serial.println("No pair answered at 0x75.");
  explainNoAck();
  return false;
}

static void scanCurrent() {
  Serial.printf("Bus scan on SDA GPIO%d, SCL GPIO%d\n", kSdaPin, kSclPin);
  pinMode(kSdaPin, INPUT_PULLUP);
  pinMode(kSclPin, INPUT_PULLUP);
  delay(2);
  int sdaLvl = digitalRead(kSdaPin);
  int sclLvl = digitalRead(kSclPin);
  Serial.printf("  idle SDA %s, SCL %s\n", sdaLvl ? "HIGH" : "LOW", sclLvl ? "HIGH" : "LOW");
  if (!sdaLvl || !sclLvl) {
    Serial.println("  A low idle line will not ACK. Check the wire and the pull-up.");
    i2cBegin(kSdaPin, kSclPin);
    return;
  }
  i2cBegin(kSdaPin, kSclPin);
  int found = countDevices();
  if (!found) {
    Serial.println("  nothing ACK'd on this pair.");
    explainNoAck();
  }
}

static void handleCommand(char *cmd) {
  while (*cmd == ' ') cmd++;
  if (strcmp(cmd, "help") == 0) {
    Serial.println("search");
    Serial.println("scan");
    Serial.println("pins <sda> <scl>     example: pins 21 22");
    return;
  }
  if (strcmp(cmd, "search") == 0) {
    if (searchPairs() && refreshRaw()) printStatus();
    return;
  }
  if (strcmp(cmd, "scan") == 0) {
    scanCurrent();
    return;
  }
  if (strncmp(cmd, "pins ", 5) == 0) {
    int sda = -1;
    int scl = -1;
    if (sscanf(cmd + 5, "%d %d", &sda, &scl) == 2 && pinAllowed(sda) && pinAllowed(scl) && sda != scl) {
      if (tryPair(sda, scl, false)) {
        Serial.printf("Charger answered. SDA GPIO%d, SCL GPIO%d.\n", sda, scl);
        if (refreshRaw()) printStatus();
      } else {
        Serial.println("No ACK on that pair.");
      }
      return;
    }
    Serial.println("Example: pins 21 22");
    Serial.println("Do not use GPIO 6 through 11. Those pins are tied to the module flash.");
    return;
  }
  Serial.println("Type help");
}

static char gCmd[48];
static uint8_t gCmdLen = 0;

static void serviceSerial() {
  while (Serial.available()) {
    char c = static_cast<char>(Serial.read());
    if (c == '\r' || c == '\n') {
      if (gCmdLen > 0) {
        gCmd[gCmdLen] = '\0';
        handleCommand(gCmd);
        gCmdLen = 0;
      }
    } else if (gCmdLen < sizeof(gCmd) - 1) {
      gCmd[gCmdLen++] = c;
    }
  }
}

static void printStatus() {
  if (!gHaveRaw) {
    Serial.printf("I2C: no answer from 0x75 on SDA %d SCL %d (%s)\n",
                  kSdaPin, kSclPin, i2cErrText(gLastErr));
    return;
  }
  static const char *phaseName[] = {"trickle", "CC", "?", "CV"};
  uint8_t phase = rawAt(REG_CHG);
  uint8_t ntc = rawAt(REG_NTC_STAT);
  unsigned p = phase & 0x07;
  Serial.printf(
      "I2C ok  chg=%u phase=%s full=%u ntc=%u vin_ov=%u Ibat=%u Ivin=%u\n",
      rawAt(gSysCtl) & 0x01,
      p < 4 ? phaseName[p] : "?",
      (phase >> 5) & 0x01,
      (ntc >> 4) & 0x07,
      ntc & 0x01,
      rawAt(REG_BAT_I) & 0x3F,
      rawAt(REG_VIN_I) & 0x3F);
}

void setup() {
  Serial.begin(115200);
  delay(200);
  Serial.println();
  Serial.println("IP2365 console");
  Serial.println("Address 0x75, 100 kHz. Default SDA GPIO21, SCL GPIO22.");
  Serial.println("Power the ESP32 first, then apply charger VIN.");
  Serial.println("If VIN was already on, turn it off for 2 seconds and back on.");
  gSysCtl = kSysCtlDefault;
  if (!tryPair(21, 22, false) && !tryPair(22, 21, false)) {
    Serial.println("Default pins did not ACK. Scanning SDA 21 / SCL 22 for any device...");
    pinMode(21, INPUT_PULLUP);
    pinMode(22, INPUT_PULLUP);
    delay(2);
    bool idleHigh = digitalRead(21) && digitalRead(22);
    i2cBegin(21, 22);
    if (idleHigh) {
      if (countDevices() == 0) Serial.println("  nothing else on this pair either.");
    } else {
      Serial.println("  SDA or SCL is low with the pull-up on, so the wire is held down.");
    }
    explainNoAck();
  } else if (!refreshRaw()) {
    Serial.println("Address 0x75 ACK'd, but the register read failed.");
  } else {
    printStatus();
  }

  WiFi.persistent(false);
  WiFi.setSleep(false);
  WiFi.setHostname("ip2365");
  IPAddress ip(192, 168, 4, 1);
  IPAddress gw(192, 168, 4, 1);
  IPAddress mask(255, 255, 255, 0);
  if (kStaSsid[0] != '\0') {
    WiFi.mode(WIFI_AP_STA);
    WiFi.begin(kStaSsid, kStaPass);
    Serial.print("Joining router");
    uint32_t start = millis();
    while (WiFi.status() != WL_CONNECTED && millis() - start < 8000) {
      delay(250);
      Serial.print('.');
    }
    Serial.println();
    if (WiFi.status() == WL_CONNECTED) {
      Serial.print("Router IP ");
      Serial.println(WiFi.localIP());
    } else {
      Serial.println("Router join failed. The access point is still up.");
    }
  } else {
    WiFi.mode(WIFI_AP);
  }
  WiFi.softAPConfig(ip, gw, mask);
  WiFi.softAP(kApSsid, kApPass);
  Serial.print("AP ");
  Serial.print(kApSsid);
  Serial.print("  password ");
  Serial.println(kApPass);
  Serial.println("Open http://192.168.4.1");

  server.on("/", HTTP_GET, handleRoot);
  server.on("/api/state", HTTP_GET, handleState);
  server.on("/api/apply", HTTP_POST, handleApply);
  server.on("/api/charge", HTTP_POST, handleCharge);
  server.on("/api/defaults", HTTP_POST, handleDefaults);
  server.on("/favicon.ico", HTTP_GET, []() { server.send(204); });
  server.onNotFound([]() { server.send(404, "text/plain", "Not found"); });
  server.begin();
}

void loop() {
  server.handleClient();
  serviceSerial();
  static uint32_t lastTry = 0;
  static uint32_t lastLog = 0;
  uint32_t now = millis();
  if (now - lastTry > 2000) {
    lastTry = now;
    refreshRaw();
    if (gHaveRaw) {
      printStatus();
    } else if (now - lastLog > 10000) {
      lastLog = now;
      printStatus();
    }
  }
}
