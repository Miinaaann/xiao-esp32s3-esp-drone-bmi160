/*
 * Test Wiring XIAO ESP32-S3 + GY-BMI160 (Mode I2C)
 * Sesuai skematik ESP-Drone:
 *   XIAO ESP32-S3         GY-BMI160
 *   -------------         ---------
 *   3V3           ------> 3V3 / VCC & CS (CS = 3V3 untuk mode I2C)
 *   GND           ------> GND & SA0/SDO (SA0 = GND -> alamat I2C 0x68)
 *   D4 / GPIO5    ------> SDA
 *   D5 / GPIO6    ------> SCL
 *   D9 / GPIO8    ------> INT1 (opsional, ikut dites oleh kode ini)
 *
 * Pengaturan Arduino IDE:
 *   - Board          : XIAO_ESP32S3
 *   - USB CDC On Boot: Enabled (default)
 *   - Serial Monitor : 115200 baud
 *   - Library        : Tidak perlu install library tambahan (hanya Wire.h bawaan)
 */

#include <Arduino.h>
#include <Wire.h>
#include <math.h>

// Pin sesuai skematik XIAO ESP32-S3
static const uint8_t PIN_I2C_SDA  = 5;  // D4 / GPIO5
static const uint8_t PIN_I2C_SCL  = 6;  // D5 / GPIO6
static const uint8_t PIN_BMI_INT1 = 8;  // D9 / GPIO8

// Gunakan 100 kHz agar aman untuk kabel jumper test; bisa dinaikkan ke 400000 setelah lolos tes
static const uint32_t I2C_FREQ_HZ = 100000;

// Alamat I2C BMI160
static const uint8_t BMI160_ADDR_LOW  = 0x68;  // SA0/SDO -> GND (sesuai skematik)
static const uint8_t BMI160_ADDR_HIGH = 0x69;  // SA0/SDO -> 3V3

// Register BMI160 (Bosch Sensortec Datasheet)
static const uint8_t REG_CHIP_ID      = 0x00;  // Nilai diharapkan: 0xD1
static const uint8_t REG_ERR_REG      = 0x02;
static const uint8_t REG_PMU_STATUS   = 0x03;
static const uint8_t REG_DATA_START   = 0x0C;  // 0x0C..0x11 Gyro, 0x12..0x17 Accel (12 byte)
static const uint8_t REG_STATUS       = 0x1B;
static const uint8_t REG_ACC_CONF     = 0x40;
static const uint8_t REG_ACC_RANGE    = 0x41;
static const uint8_t REG_GYRO_CONF    = 0x42;
static const uint8_t REG_GYRO_RANGE   = 0x43;
static const uint8_t REG_INT_EN_1     = 0x51;
static const uint8_t REG_INT_OUT_CTRL = 0x53;
static const uint8_t REG_INT_MAP_1    = 0x56;
static const uint8_t REG_CMD          = 0x7E;

static const uint8_t BMI160_CHIP_ID   = 0xD1;

// Skala konversi sesuai ACC_RANGE = 0x05 (+/-4g) dan GYRO_RANGE = 0x00 (+/-2000 deg/s)
static const float ACC_LSB_PER_G      = 8192.0f;
static const float GYRO_LSB_PER_DPS   = 16.4f;

uint8_t bmiAddr = BMI160_ADDR_LOW;
bool bmiReady = false;

volatile bool int1Flag = false;
volatile uint32_t int1Counter = 0;

uint32_t lastPrintMs = 0;
uint32_t lastStatMs = 0;
uint32_t lastPollMs = 0;
uint32_t lastRetryMs = 0;
uint32_t int1RateHz = 0;
uint32_t lastInt1Snapshot = 0;
uint8_t consecutiveI2CErr = 0;

struct ImuSample {
  int16_t gxRaw, gyRaw, gzRaw;
  int16_t axRaw, ayRaw, azRaw;
  float gxDps, gyDps, gzDps;
  float axG, ayG, azG;
};

ImuSample latestSample = {};
bool hasSample = false;

void IRAM_ATTR onBmiInt1Rise() {
  int1Flag = true;
  int1Counter = int1Counter + 1;
}

bool writeReg(uint8_t reg, uint8_t val) {
  Wire.beginTransmission(bmiAddr);
  Wire.write(reg);
  Wire.write(val);
  return (Wire.endTransmission(true) == 0);
}

bool readRegs(uint8_t reg, uint8_t *buf, size_t len) {
  Wire.beginTransmission(bmiAddr);
  Wire.write(reg);
  if (Wire.endTransmission(false) != 0) {
    return false;
  }
  size_t received = Wire.requestFrom((uint8_t)bmiAddr, (uint8_t)len, (uint8_t)true);
  if (received != len) {
    while (Wire.available()) {
      (void)Wire.read();
    }
    return false;
  }
  for (size_t i = 0; i < len; i++) {
    buf[i] = Wire.read();
  }
  return true;
}

bool readReg(uint8_t reg, uint8_t &val) {
  return readRegs(reg, &val, 1);
}

const char *pmuModeName(uint8_t mode) {
  switch (mode & 0x03) {
    case 0: return "Suspend";
    case 1: return "Normal";
    case 2: return "LowPower";
    case 3: return "FastStartup";
    default: return "Unknown";
  }
}

bool scanI2CAndFindBMI(uint8_t &foundAddr) {
  Serial.println(F("\n[1/4] Scanning I2C bus (SDA=GPIO5/D4, SCL=GPIO6/D5)..."));
  int deviceCount = 0;
  bool found68 = false;
  bool found69 = false;

  for (uint8_t addr = 0x08; addr <= 0x77; addr++) {
    Wire.beginTransmission(addr);
    uint8_t err = Wire.endTransmission(true);
    if (err == 0) {
      deviceCount++;
      Serial.print(F("  -> Perangkat I2C ditemukan di alamat 0x"));
      if (addr < 0x10) Serial.print('0');
      Serial.println(addr, HEX);

      if (addr == BMI160_ADDR_LOW) found68 = true;
      if (addr == BMI160_ADDR_HIGH) found69 = true;
    }
  }

  if (deviceCount == 0) {
    Serial.println(F("  [GAGAL] Tidak ada perangkat I2C terdeteksi!"));
    Serial.println(F("  Cek wiring:"));
    Serial.println(F("    - SDA GY-BMI160 -> D4 (GPIO5)"));
    Serial.println(F("    - SCL GY-BMI160 -> D5 (GPIO6)"));
    Serial.println(F("    - CS  GY-BMI160 -> 3V3 (wajib HIGH untuk mode I2C)"));
    Serial.println(F("    - 3V3/VIN & GND -> 3V3 & GND XIAO"));
    return false;
  }

  if (found68) {
    foundAddr = BMI160_ADDR_LOW;
    Serial.println(F("  [OK] Alamat target 0x68 ditemukan (SA0 -> GND sesuai skematik)."));
    return true;
  }
  if (found69) {
    foundAddr = BMI160_ADDR_HIGH;
    Serial.println(F("  [INFO] BMI160 ditemukan di 0x69 (SA0 terhubung ke 3V3, bukan GND)."));
    return true;
  }

  Serial.println(F("  [GAGAL] Perangkat ditemukan, tapi bukan di alamat BMI160 (0x68/0x69)."));
  return false;
}

bool readImuBurst(ImuSample &out) {
  uint8_t buf[12];
  if (!readRegs(REG_DATA_START, buf, sizeof(buf))) {
    return false;
  }

  out.gxRaw = (int16_t)((uint16_t)buf[1]  << 8 | buf[0]);
  out.gyRaw = (int16_t)((uint16_t)buf[3]  << 8 | buf[2]);
  out.gzRaw = (int16_t)((uint16_t)buf[5]  << 8 | buf[4]);
  out.axRaw = (int16_t)((uint16_t)buf[7]  << 8 | buf[6]);
  out.ayRaw = (int16_t)((uint16_t)buf[9]  << 8 | buf[8]);
  out.azRaw = (int16_t)((uint16_t)buf[11] << 8 | buf[10]);

  out.gxDps = out.gxRaw / GYRO_LSB_PER_DPS;
  out.gyDps = out.gyRaw / GYRO_LSB_PER_DPS;
  out.gzDps = out.gzRaw / GYRO_LSB_PER_DPS;

  out.axG = out.axRaw / ACC_LSB_PER_G;
  out.ayG = out.ayRaw / ACC_LSB_PER_G;
  out.azG = out.azRaw / ACC_LSB_PER_G;
  return true;
}

bool initBMI160() {
  if (!scanI2CAndFindBMI(bmiAddr)) {
    return false;
  }

  Serial.println(F("\n[2/4] Membaca CHIP_ID (register 0x00)..."));
  uint8_t chipId = 0;
  if (!readReg(REG_CHIP_ID, chipId)) {
    Serial.println(F("  [GAGAL] Tidak bisa membaca register CHIP_ID."));
    return false;
  }
  Serial.print(F("  CHIP_ID terbaca = 0x"));
  if (chipId < 0x10) Serial.print('0');
  Serial.println(chipId, HEX);

  if (chipId != BMI160_CHIP_ID) {
    Serial.println(F("  [GAGAL] CHIP_ID bukan 0xD1 (bukan BMI160 atau komunikasi bermasalah)."));
    return false;
  }
  Serial.println(F("  [OK] Bosch BMI160 terverifikasi (CHIP_ID = 0xD1)."));

  Serial.println(F("\n[3/4] Soft reset & aktifkan Accelerometer + Gyroscope..."));
  if (!writeReg(REG_CMD, 0xB6)) {
    Serial.println(F("  [GAGAL] Gagal mengirim perintah soft reset."));
    return false;
  }
  delay(50);

  if (!readReg(REG_CHIP_ID, chipId) || chipId != BMI160_CHIP_ID) {
    Serial.println(F("  [GAGAL] CHIP_ID tidak valid setelah soft reset."));
    return false;
  }

  // Aktifkan Accelerometer ke Normal mode (min ~3.8 ms)
  if (!writeReg(REG_CMD, 0x11)) {
    Serial.println(F("  [GAGAL] Gagal menyalakan Accelerometer."));
    return false;
  }
  delay(10);

  // Aktifkan Gyroscope ke Normal mode (max 80 ms)
  if (!writeReg(REG_CMD, 0x15)) {
    Serial.println(F("  [GAGAL] Gagal menyalakan Gyroscope."));
    return false;
  }
  delay(90);

  uint8_t pmuStatus = 0;
  uint8_t errReg = 0;
  readReg(REG_PMU_STATUS, pmuStatus);
  readReg(REG_ERR_REG, errReg);

  uint8_t accPmu = (pmuStatus >> 4) & 0x03;
  uint8_t gyrPmu = (pmuStatus >> 2) & 0x03;
  Serial.printf("  PMU_STATUS = 0x%02X (Accel: %s, Gyro: %s) | ERR_REG = 0x%02X\n",
                pmuStatus, pmuModeName(accPmu), pmuModeName(gyrPmu), errReg);

  if (accPmu != 1 || gyrPmu != 1) {
    Serial.println(F("  [PERINGATAN] Accel/Gyro belum masuk mode Normal!"));
  }

  // Konfigurasi ODR 100 Hz & range: Accel +/-4g, Gyro +/-2000 deg/s
  bool cfgOk = true;
  cfgOk &= writeReg(REG_ACC_CONF, 0x28);   // Normal BWP, ODR = 100 Hz
  cfgOk &= writeReg(REG_ACC_RANGE, 0x05);  // +/- 4g (8192 LSB/g)
  cfgOk &= writeReg(REG_GYRO_CONF, 0x28);  // Normal BWP, ODR = 100 Hz
  cfgOk &= writeReg(REG_GYRO_RANGE, 0x00); // +/- 2000 deg/s (16.4 LSB/(deg/s))
  if (!cfgOk) {
    Serial.println(F("  [GAGAL] Gagal menulis konfigurasi Accel/Gyro."));
    return false;
  }

  Serial.println(F("\n[4/4] Mengaktifkan test pin INT1 (D9 / GPIO8)..."));
  // INT_OUT_CTRL: bit3=int1_output_en(1), bit2=push-pull(0), bit1=active-high(1), bit0=level(0) -> 0x0A
  cfgOk &= writeReg(REG_INT_OUT_CTRL, 0x0A);
  // INT_MAP_1: bit7=int1_drdy(1) -> map Data Ready ke pin INT1
  cfgOk &= writeReg(REG_INT_MAP_1, 0x80);
  // INT_EN_1: bit4=int_drdy_en(1) -> aktifkan Data Ready interrupt
  cfgOk &= writeReg(REG_INT_EN_1, 0x10);
  if (!cfgOk) {
    Serial.println(F("  [PERINGATAN] Gagal mengkonfigurasi register interrupt INT1."));
  }

  // Bersihkan status DRDY awal sebelum attachInterrupt agar rising edge terdeteksi bersih
  ImuSample dummy;
  readImuBurst(dummy);

  int1Flag = false;
  int1Counter = 0;
  lastInt1Snapshot = 0;
  attachInterrupt(digitalPinToInterrupt(PIN_BMI_INT1), onBmiInt1Rise, RISING);

  uint32_t now = millis();
  lastPrintMs = now;
  lastStatMs = now;
  lastPollMs = now;
  consecutiveI2CErr = 0;
  hasSample = false;

  Serial.println(F("  [OK] Inisialisasi selesai! Membaca data sensor...\n"));
  Serial.println(F("Tip: Taruh board diam di meja -> |a| ~ 1.00 g dan Gyro ~ 0 deg/s."));
  return true;
}

void setup() {
  Serial.begin(115200);
  uint32_t t0 = millis();
  while (!Serial && (millis() - t0) < 3000) {
    delay(10);
  }
  delay(200);

  Serial.println(F("\n================================================="));
  Serial.println(F("  ESP-DRONE: TEST WIRING XIAO ESP32-S3 + BMI160"));
  Serial.println(F("================================================="));

  pinMode(PIN_BMI_INT1, INPUT_PULLDOWN);
  Wire.begin(PIN_I2C_SDA, PIN_I2C_SCL, I2C_FREQ_HZ);

  bmiReady = initBMI160();
  lastRetryMs = millis();
}

void loop() {
  uint32_t now = millis();

  if (!bmiReady) {
    if (now - lastRetryMs >= 2500) {
      lastRetryMs = now;
      Serial.println(F("\n--- Mencoba deteksi ulang BMI160 ---"));
      bmiReady = initBMI160();
    }
    return;
  }

  // Prioritas baca via interrupt INT1; fallback polling jika INT1 belum tersambung
  bool shouldRead = false;
  if (int1Flag || digitalRead(PIN_BMI_INT1) == HIGH) {
    int1Flag = false;
    shouldRead = true;
  } else if (now - lastPollMs >= 15) {
    lastPollMs = now;
    uint8_t status = 0;
    if (readReg(REG_STATUS, status) && (status & 0xC0)) {
      shouldRead = true;
    }
  }

  if (shouldRead) {
    if (readImuBurst(latestSample)) {
      hasSample = true;
      consecutiveI2CErr = 0;
    } else {
      consecutiveI2CErr++;
      if (consecutiveI2CErr >= 10) {
        Serial.println(F("\n[ERR] Komunikasi I2C terputus! Mencoba init ulang..."));
        detachInterrupt(digitalPinToInterrupt(PIN_BMI_INT1));
        bmiReady = false;
        lastRetryMs = now;
        return;
      }
    }
  }

  // Hitung frekuensi pulsa INT1 per detik
  if (now - lastStatMs >= 1000) {
    uint32_t cnt = int1Counter;
    int1RateHz = cnt - lastInt1Snapshot;
    lastInt1Snapshot = cnt;
    lastStatMs = now;
  }

  // Cetak hasil di Serial Monitor tiap 100 ms (~10 Hz agar mudah dibaca)
  if (hasSample && (now - lastPrintMs >= 100)) {
    lastPrintMs = now;

    float accelMag = sqrtf(latestSample.axG * latestSample.axG +
                           latestSample.ayG * latestSample.ayG +
                           latestSample.azG * latestSample.azG);
    float rollDeg  = atan2f(latestSample.ayG, latestSample.azG) * 57.2957795f;
    float pitchDeg = atan2f(-latestSample.axG,
                            sqrtf(latestSample.ayG * latestSample.ayG +
                                  latestSample.azG * latestSample.azG)) * 57.2957795f;

    if (int1RateHz > 0) {
      Serial.printf("[OK] INT1:%3luHz | ", (unsigned long)int1RateHz);
    } else {
      Serial.print(F("[POLL] INT1:0Hz | "));
    }

    Serial.printf("Acc(g) X:%+6.2f Y:%+6.2f Z:%+6.2f |a|:%4.2f | ",
                  latestSample.axG, latestSample.ayG, latestSample.azG, accelMag);
    Serial.printf("Gyr(dps) X:%+7.1f Y:%+7.1f Z:%+7.1f | ",
                  latestSample.gxDps, latestSample.gyDps, latestSample.gzDps);
    Serial.printf("R:%+6.1f P:%+6.1f\n", rollDeg, pitchDeg);
  }
}
