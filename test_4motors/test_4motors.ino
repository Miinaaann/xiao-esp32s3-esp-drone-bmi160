/*
 * Test Wiring 4 Motor Sekaligus - XIAO ESP32-S3 + 4x MOSFET AO3404 (Brushed 8520)
 * Sesuai skematik hardware/Schematic_esp-drone_2026-10-31.svg:
 *
 *   Motor | XIAO Pin   | Gate R (100R) | Pull-down (10k) | MOSFET | Flyback | Cap 100nF
 *   ------|------------|---------------|-----------------|--------|---------|----------
 *   M1    | D0 / GPIO1 | R1            | R2              | Q1     | D1      | C1
 *   M2    | D1 / GPIO2 | R3            | R4              | Q2     | D2      | C2
 *   M3    | D3 / GPIO4 | R5            | R6              | Q3     | D3      | C3
 *   M4    | D8 / GPIO7 | R7            | R8              | Q4     | D4      | C4
 *
 * Rangkaian tiap kanal (low-side N-MOSFET AO3404):
 *   - Pin PWM XIAO ---> R seri 100 ohm ---> Gate (G) AO3404
 *   - Gate (G)     ---> R pull-down 10k --> GND
 *   - Source (S)   ---> GND (disatukan dengan '-' baterai & GND XIAO)
 *   - Drain (D)    ---> Motor '-' & Anoda 1N5819
 *   - VBAT (+BAT)  ---> Motor '+' & Katoda 1N5819 (sisi strip)
 *   - Kapasitor 100nF paralel di terminal tiap motor, C5 (220uF) di rel VBAT-GND
 *   - Sumber daya: 1S LiHV (3.8V nominal / 4.35V max) langsung copot-pasang ke BAT+/BAT-
 *
 * PERINGATAN KESELAMATAN:
 *   1. LEPAS SEMUA 4 PROPELLER (baling-baling) sebelum melakukan tes!
 *   2. Pastikan polaritas konektor baterai (+ / -) dan arah dioda D1..D4 (1N5819)
 *      tidak terbalik sebelum mencolokkan baterai LiHV.
 *   3. Menyalakan 4 motor sekaligus menarik arus total ~4x lipat lebih besar dari
 *      1 motor; mulai tes dari urutan satu-per-satu ('q') lalu duty kecil ('t'/'p').
 *
 * Pengaturan Arduino IDE:
 *   - Board          : XIAO_ESP32S3
 *   - USB CDC On Boot: Enabled (default)
 *   - Serial Monitor : 115200 baud
 *   - Library        : Tidak perlu install library tambahan (LEDC bawaan ESP32)
 */

#include <Arduino.h>

struct MotorChannel {
  const char *name;
  const char *xiaoPinLabel;
  uint8_t     gpio;
  uint8_t     fallbackCh;
};

static const uint8_t NUM_MOTORS = 4;
static const MotorChannel MOTORS[NUM_MOTORS] = {
  { "M1", "D0", 1, 0 },
  { "M2", "D1", 2, 1 },
  { "M3", "D3", 4, 2 },
  { "M4", "D8", 7, 3 }
};

// Konfigurasi PWM LEDC (>= 20 kHz agar senyap & sesuai skematik)
static const uint32_t PWM_FREQ_HZ                  = 25000;  // 25 kHz
static const uint8_t  PWM_RES_BITS                 = 10;     // 10-bit (0..1023)
static const uint32_t PWM_MAX_DUTY                 = (1UL << PWM_RES_BITS) - 1UL;

// Parameter keselamatan & gerak halus
static const uint32_t SAFETY_TIMEOUT_MS            = 15000;  // Auto-stop manual 15 detik
static const uint32_t RAMP_STEP_MS                 = 20;     // Soft-ramp ~1% per 20 ms
static const uint32_t DIGIT_IDLE_COMMIT_MS         = 80;     // Timeout input angka tanpa Newline
static const uint32_t MOTOR_CMD_TIMEOUT_MS         = 1000;   // Timeout setelah mengetik 'm'
static const uint32_t STATUS_PRINT_MS              = 500;    // Interval cetak status saat aktif

// Parameter tes otomatis
static const uint8_t  TICK_DUTY_PCT                = 25;     // Kick test: 25%
static const uint32_t TICK_DURATION_MS             = 250;    // 250 ms
static const uint8_t  PULSE_DUTY_PCT               = 20;     // Pulse test: 20%
static const uint32_t PULSE_DURATION_MS            = 1500;   // 1.5 detik
static const uint8_t  RAMP_PEAK_PCT                = 45;     // Ramp aman 4 motor dibatasi 45%
static const uint32_t RAMP_HOLD_MS                 = 500;    // Tahan 500 ms di puncak
static const uint8_t  SEQ_DUTY_PCT                 = 20;     // Sequence test M1..M4: 20%
static const uint32_t SEQ_RUN_MS                   = 1000;   // 1 detik per motor
static const uint32_t SEQ_PAUSE_MS                 = 400;    // Jeda 400 ms antar motor
static const uint8_t  MANUAL_STEP_PCT              = 5;      // Langkah '+' / '-'
static const uint8_t  HIGH_THROTTLE_WARN_ALL_PCT   = 50;
static const uint8_t  HIGH_THROTTLE_WARN_SINGLE_PCT = 60;

// LED onboard XIAO ESP32-S3 (GPIO21) aktif LOW
static const bool     LED_ACTIVE_LOW               = true;

enum TestMode : uint8_t {
  MODE_IDLE = 0,
  MODE_MANUAL,
  MODE_TICK,
  MODE_PULSE,
  MODE_RAMP,
  MODE_SEQ
};

enum RampPhase : uint8_t {
  RAMP_UP = 0,
  RAMP_HOLD,
  RAMP_DOWN
};

enum SeqPhase : uint8_t {
  SEQ_RUN = 0,
  SEQ_PAUSE
};

bool      motorPwmOk[NUM_MOTORS] = {false, false, false, false};
bool      allPwmReady            = false;

// -1 = Semua motor (M1..M4 sekaligus); 0..3 = Motor tunggal M1..M4
int8_t    selectedMotor          = -1;

TestMode  mode                   = MODE_IDLE;
RampPhase rampPhase              = RAMP_UP;
SeqPhase  seqPhase               = SEQ_RUN;
uint8_t   seqMotorIdx            = 0;

uint8_t   currentPct             = 0;
uint8_t   targetPct              = 0;
uint8_t   motorPct[NUM_MOTORS]   = {0, 0, 0, 0};
uint32_t  motorDuty[NUM_MOTORS]  = {0, 0, 0, 0};

uint32_t  modeStartMs            = 0;
uint32_t  testDurationMs         = 0;
uint32_t  manualActiveStartMs    = 0;
uint32_t  lastRampStepMs         = 0;
uint32_t  lastStatusPrintMs      = 0;

bool      awaitingMotorIdx       = false;
uint32_t  motorCmdStartMs        = 0;

char      digitBuf[4]            = {0};
uint8_t   digitLen               = 0;
uint32_t  lastDigitMs            = 0;

void setStatusLed(bool on) {
#ifdef LED_BUILTIN
  uint8_t level = LED_ACTIVE_LOW ? (on ? LOW : HIGH) : (on ? HIGH : LOW);
  digitalWrite(LED_BUILTIN, level);
#else
  (void)on;
#endif
}

void refreshStatusLed() {
  bool anyActive = false;
  for (uint8_t i = 0; i < NUM_MOTORS; i++) {
    if (motorDuty[i] > 0) {
      anyActive = true;
      break;
    }
  }
  setStatusLed(anyActive);
}

const char *modeName(TestMode m) {
  switch (m) {
    case MODE_IDLE:   return "IDLE";
    case MODE_MANUAL: return "MANUAL";
    case MODE_TICK:   return "KICK";
    case MODE_PULSE:  return "PULSE";
    case MODE_RAMP:   return "RAMP";
    case MODE_SEQ:    return "SEQ";
    default:          return "UNKNOWN";
  }
}

uint32_t pctToDuty(uint8_t pct) {
  if (pct == 0) {
    return 0;
  }
  if (pct >= 100) {
    return PWM_MAX_DUTY;
  }
  return ((uint32_t)pct * PWM_MAX_DUTY + 50UL) / 100UL;
}

bool initSingleMotorPwm(uint8_t idx) {
  if (idx >= NUM_MOTORS) {
    return false;
  }
#if defined(ESP_ARDUINO_VERSION_MAJOR) && (ESP_ARDUINO_VERSION_MAJOR >= 3)
  if (!ledcAttach(MOTORS[idx].gpio, PWM_FREQ_HZ, PWM_RES_BITS)) {
    return false;
  }
  return ledcWrite(MOTORS[idx].gpio, 0);
#else
  if (ledcSetup(MOTORS[idx].fallbackCh, PWM_FREQ_HZ, PWM_RES_BITS) == 0) {
    return false;
  }
  ledcAttachPin(MOTORS[idx].gpio, MOTORS[idx].fallbackCh);
  ledcWrite(MOTORS[idx].fallbackCh, 0);
  return true;
#endif
}

void writeSingleMotorRawDuty(uint8_t idx, uint32_t duty) {
  if (idx >= NUM_MOTORS) {
    return;
  }
  if (duty > PWM_MAX_DUTY) {
    duty = PWM_MAX_DUTY;
  }
  motorDuty[idx] = duty;

  if (motorPwmOk[idx]) {
#if defined(ESP_ARDUINO_VERSION_MAJOR) && (ESP_ARDUINO_VERSION_MAJOR >= 3)
    ledcWrite(MOTORS[idx].gpio, duty);
#else
    ledcWrite(MOTORS[idx].fallbackCh, duty);
#endif
  } else {
    digitalWrite(MOTORS[idx].gpio, LOW);
  }
}

void applySingleMotorPct(uint8_t idx, uint8_t pct) {
  if (idx >= NUM_MOTORS) {
    return;
  }
  if (pct > 100) {
    pct = 100;
  }
  motorPct[idx] = pct;
  writeSingleMotorRawDuty(idx, pctToDuty(pct));
}

void applyAllMotorsOff() {
  for (uint8_t i = 0; i < NUM_MOTORS; i++) {
    applySingleMotorPct(i, 0);
  }
  currentPct = 0;
  refreshStatusLed();
}

void applyTargetPct(uint8_t pct) {
  if (pct > 100) {
    pct = 100;
  }
  currentPct = pct;
  for (uint8_t i = 0; i < NUM_MOTORS; i++) {
    bool active = (selectedMotor < 0) || (selectedMotor == (int8_t)i);
    applySingleMotorPct(i, active ? pct : 0);
  }
  refreshStatusLed();
}

void applyExclusiveMotorPct(uint8_t activeIdx, uint8_t pct) {
  if (pct > 100) {
    pct = 100;
  }
  currentPct = pct;
  for (uint8_t i = 0; i < NUM_MOTORS; i++) {
    applySingleMotorPct(i, (i == activeIdx) ? pct : 0);
  }
  refreshStatusLed();
}

bool anyMotorSpinning() {
  for (uint8_t i = 0; i < NUM_MOTORS; i++) {
    if (motorDuty[i] > 0 || motorPct[i] > 0) {
      return true;
    }
  }
  return false;
}

uint32_t activeDisplayDuty() {
  if (selectedMotor >= 0 && selectedMotor < (int8_t)NUM_MOTORS) {
    return motorDuty[(uint8_t)selectedMotor];
  }
  return motorDuty[0];
}

void printTargetTag() {
  if (selectedMotor < 0) {
    Serial.print(F("ALL (M1..M4)"));
  } else {
    uint8_t idx = (uint8_t)selectedMotor;
    Serial.printf("%s (%s/GPIO%u)",
                  MOTORS[idx].name,
                  MOTORS[idx].xiaoPinLabel,
                  (unsigned int)MOTORS[idx].gpio);
  }
}

void printStatusLine() {
  Serial.print(F("Status: target="));
  printTargetTag();
  Serial.printf(" | mode=%s | throttle=%u%% (target=%u%%)\n",
                modeName(mode),
                (unsigned int)currentPct,
                (unsigned int)targetPct);
  Serial.printf("        M1:%3u%%(%4lu) | M2:%3u%%(%4lu) | M3:%3u%%(%4lu) | M4:%3u%%(%4lu)\n",
                (unsigned int)motorPct[0], (unsigned long)motorDuty[0],
                (unsigned int)motorPct[1], (unsigned long)motorDuty[1],
                (unsigned int)motorPct[2], (unsigned long)motorDuty[2],
                (unsigned int)motorPct[3], (unsigned long)motorDuty[3]);
}

void printHelpMenu() {
  Serial.println(F("\n--- MENU PERINTAH TEST 4 MOTOR (25 kHz LEDC) ---"));
  Serial.println(F("  q        : Tes urutan M1 -> M2 -> M3 -> M4 (20%, 1 detik/motor) [CEK WIRING]"));
  Serial.println(F("  t        : Kick/Tick test (25% selama 250 ms) pada target aktif"));
  Serial.println(F("  p        : Pulse test (20% selama 1.5 detik) pada target aktif"));
  Serial.println(F("  r        : Auto ramp test (0% -> 45% -> 0%) pada target aktif"));
  Serial.println(F("  0 - 100  : Set throttle manual % (contoh: 15 lalu Enter)"));
  Serial.println(F("  + / -    : Naikkan / turunkan throttle manual sebesar 5%"));
  Serial.println(F("  a / ma   : Pilih target SEMUA 4 motor sekaligus (default)"));
  Serial.println(F("  m1 .. m4 : Pilih target satu motor saja (m1, m2, m3, atau m4)"));
  Serial.println(F("  s / Spasi: EMERGENCY STOP semua 4 motor seketika"));
  Serial.println(F("  h / ?    : Tampilkan menu & status saat ini"));
  Serial.println(F("Catatan: Mode manual otomatis berhenti setelah 15 detik tanpa perintah baru."));
  printStatusLine();
}

void emergencyStop(const char *reason) {
  applyAllMotorsOff();
  targetPct = 0;
  mode = MODE_IDLE;
  digitLen = 0;
  awaitingMotorIdx = false;

  if (reason != nullptr && reason[0] != '\0') {
    Serial.printf("\n[STOP] %s -> Semua motor OFF (0%% | duty=0/%lu)\n",
                  reason, (unsigned long)PWM_MAX_DUTY);
  } else {
    Serial.printf("\n[STOP] Semua motor OFF (0%% | duty=0/%lu)\n",
                  (unsigned long)PWM_MAX_DUTY);
  }
}

bool ensurePwmReady(bool needAllChannels) {
  if (needAllChannels || selectedMotor < 0) {
    if (allPwmReady) {
      return true;
    }
    Serial.println(F("[GAGAL] Belum semua kanal LEDC PWM (M1..M4) aktif."));
    return false;
  }

  uint8_t idx = (uint8_t)selectedMotor;
  if (motorPwmOk[idx]) {
    return true;
  }
  Serial.printf("[GAGAL] LEDC PWM untuk %s (%s/GPIO%u) belum aktif.\n",
                MOTORS[idx].name,
                MOTORS[idx].xiaoPinLabel,
                (unsigned int)MOTORS[idx].gpio);
  return false;
}

void selectMotorTarget(int8_t newTarget) {
  if (mode != MODE_IDLE || anyMotorSpinning()) {
    emergencyStop("Ganti target motor");
  }
  selectedMotor = newTarget;

  Serial.print(F("\n[TARGET] Target aktif sekarang: "));
  if (selectedMotor < 0) {
    Serial.println(F("SEMUA MOTOR (M1, M2, M3, M4 sekaligus)"));
  } else {
    uint8_t idx = (uint8_t)selectedMotor;
    Serial.printf("%s saja (%s / GPIO%u)\n",
                  MOTORS[idx].name,
                  MOTORS[idx].xiaoPinLabel,
                  (unsigned int)MOTORS[idx].gpio);
  }
}

void startTimedTest(TestMode newMode, uint8_t dutyPct, uint32_t durationMs, const char *label) {
  if (!ensurePwmReady(false)) {
    return;
  }
  uint32_t now = millis();
  mode = newMode;
  targetPct = dutyPct;
  modeStartMs = now;
  testDurationMs = durationMs;
  lastStatusPrintMs = now;
  applyTargetPct(dutyPct);

  Serial.printf("\n[%s] %s pada ", modeName(newMode), label);
  printTargetTag();
  Serial.printf(" (%u%% | duty=%lu/%lu selama %lu ms)...\n",
                (unsigned int)currentPct,
                (unsigned long)activeDisplayDuty(),
                (unsigned long)PWM_MAX_DUTY,
                (unsigned long)durationMs);
}

void startRampTest() {
  if (!ensurePwmReady(false)) {
    return;
  }
  uint32_t now = millis();
  mode = MODE_RAMP;
  rampPhase = RAMP_UP;
  targetPct = RAMP_PEAK_PCT;
  lastRampStepMs = now;
  lastStatusPrintMs = now;
  applyTargetPct(0);

  Serial.print(F("\n[RAMP] Memulai auto-ramp pada "));
  printTargetTag();
  Serial.printf(" (0%% -> %u%% -> 0%%; tekan 's' / tombol lain untuk batal)...\n",
                (unsigned int)RAMP_PEAK_PCT);
}

void startSequenceTest() {
  if (!ensurePwmReady(true)) {
    return;
  }
  uint32_t now = millis();
  mode = MODE_SEQ;
  seqPhase = SEQ_RUN;
  seqMotorIdx = 0;
  targetPct = SEQ_DUTY_PCT;
  modeStartMs = now;
  lastStatusPrintMs = now;

  applyExclusiveMotorPct(seqMotorIdx, SEQ_DUTY_PCT);

  Serial.printf("\n[SEQ] Tes urutan M1 -> M2 -> M3 -> M4 (%u%% selama %lu ms/motor, jeda %lu ms)...\n",
                (unsigned int)SEQ_DUTY_PCT,
                (unsigned long)SEQ_RUN_MS,
                (unsigned long)SEQ_PAUSE_MS);
  Serial.println(F("      Tekan tombol apa saja (selain Enter) untuk membatalkan seketika."));
  Serial.printf("  [SEQ 1/%u] Menyalakan %s (%s / GPIO%u) @ %u%% | duty=%lu/%lu\n",
                (unsigned int)NUM_MOTORS,
                MOTORS[0].name,
                MOTORS[0].xiaoPinLabel,
                (unsigned int)MOTORS[0].gpio,
                (unsigned int)motorPct[0],
                (unsigned long)motorDuty[0],
                (unsigned long)PWM_MAX_DUTY);
}

void setManualThrottle(uint16_t requestedPct, bool warnHigh) {
  if (!ensurePwmReady(false)) {
    return;
  }
  if (requestedPct == 0) {
    emergencyStop("Perintah manual 0%");
    return;
  }
  if (requestedPct > 100) {
    requestedPct = 100;
    Serial.println(F("[INFO] Nilai dibatasi ke maksimum 100%."));
  }

  uint32_t now = millis();
  uint8_t prevTarget = targetPct;
  mode = MODE_MANUAL;
  targetPct = (uint8_t)requestedPct;
  manualActiveStartMs = now;
  lastRampStepMs = now;
  lastStatusPrintMs = now;

  Serial.print(F("\n[MANUAL] Target "));
  printTargetTag();
  Serial.printf(" diset ke %u%% (duty target=%lu/%lu, timeout 15s).\n",
                (unsigned int)targetPct,
                (unsigned long)pctToDuty(targetPct),
                (unsigned long)PWM_MAX_DUTY);

  uint8_t warnLimit = (selectedMotor < 0) ? HIGH_THROTTLE_WARN_ALL_PCT : HIGH_THROTTLE_WARN_SINGLE_PCT;
  if (warnHigh && targetPct > warnLimit && prevTarget <= warnLimit) {
    Serial.printf("[PERINGATAN] Throttle > %u%%! Pastikan propeller dilepas & baterai LiHV mampu menyuplai arus.\n",
                  (unsigned int)warnLimit);
  }
}

void flushDigitBuffer() {
  if (digitLen == 0) {
    return;
  }
  digitBuf[digitLen] = '\0';
  uint16_t val = (uint16_t)strtoul(digitBuf, nullptr, 10);
  digitLen = 0;
  setManualThrottle(val, true);
}

void handleSerialInput() {
  uint32_t now = millis();

  while (Serial.available() > 0) {
    char c = (char)Serial.read();

    // Emergency stop selalu prioritas tertinggi
    if (c == 's' || c == 'S' || c == ' ') {
      emergencyStop("Emergency stop oleh user");
      continue;
    }

    // Karakter baris baru hanya menyelesaikan input angka; tidak membatalkan ramp/seq
    if (c == '\r' || c == '\n') {
      flushDigitBuffer();
      continue;
    }

    // Auto-ramp atau sequence test dapat dibatalkan seketika oleh tombol apa pun
    if (mode == MODE_RAMP || mode == MODE_SEQ) {
      const char *msg = (mode == MODE_RAMP)
                        ? "Auto-ramp dibatalkan oleh input user"
                        : "Sequence test dibatalkan oleh input user";
      emergencyStop(msg);
      continue;
    }

    // Menunggu pilihan kanal setelah karakter 'm' (m1..m4 atau ma)
    if (awaitingMotorIdx) {
      awaitingMotorIdx = false;
      if (c >= '1' && c <= '4') {
        selectMotorTarget((int8_t)(c - '1'));
      } else if (c == 'a' || c == 'A') {
        selectMotorTarget(-1);
      } else {
        Serial.printf("[INFO] Pilihan 'm%c' tidak valid. Gunakan m1, m2, m3, m4, atau ma/a.\n", c);
      }
      continue;
    }

    if (c >= '0' && c <= '9') {
      if (digitLen < sizeof(digitBuf) - 1) {
        digitBuf[digitLen++] = c;
      }
      lastDigitMs = now;
      continue;
    }

    flushDigitBuffer();

    switch (c) {
      case 'q':
      case 'Q':
        startSequenceTest();
        break;

      case 't':
      case 'T':
        startTimedTest(MODE_TICK, TICK_DUTY_PCT, TICK_DURATION_MS, "Kick test singkat");
        break;

      case 'p':
      case 'P':
        startTimedTest(MODE_PULSE, PULSE_DUTY_PCT, PULSE_DURATION_MS, "Pulse test");
        break;

      case 'r':
      case 'R':
        startRampTest();
        break;

      case 'a':
      case 'A':
        selectMotorTarget(-1);
        break;

      case 'm':
      case 'M':
        awaitingMotorIdx = true;
        motorCmdStartMs = now;
        break;

      case '+': {
        uint16_t base = (mode == MODE_MANUAL) ? targetPct : currentPct;
        uint16_t nextPct = base + MANUAL_STEP_PCT;
        if (nextPct > 100) {
          nextPct = 100;
        }
        setManualThrottle(nextPct, true);
        break;
      }

      case '-': {
        uint16_t base = (mode == MODE_MANUAL) ? targetPct : currentPct;
        uint16_t nextPct = (base > MANUAL_STEP_PCT) ? (base - MANUAL_STEP_PCT) : 0;
        setManualThrottle(nextPct, false);
        break;
      }

      case 'h':
      case 'H':
      case '?':
        printHelpMenu();
        break;

      default:
        if (mode == MODE_TICK || mode == MODE_PULSE) {
          emergencyStop("Tes dibatalkan oleh input user");
        } else {
          Serial.printf("[INFO] Perintah '%c' tidak dikenal. Ketik 'h' untuk menu atau 's' untuk STOP.\n", c);
        }
        break;
    }
  }

  if (awaitingMotorIdx && (now - motorCmdStartMs >= MOTOR_CMD_TIMEOUT_MS)) {
    awaitingMotorIdx = false;
    Serial.println(F("[INFO] Input pilihan motor timeout. Ketik m1..m4 atau a."));
  }

  // Dukungan Serial Monitor dengan mode "No line ending"
  if (digitLen > 0 && (now - lastDigitMs >= DIGIT_IDLE_COMMIT_MS)) {
    flushDigitBuffer();
  }
}

void updateTimedMode(uint32_t now) {
  if (now - modeStartMs >= testDurationMs) {
    const char *label = (mode == MODE_TICK) ? "Kick test selesai" : "Pulse test selesai";
    applyAllMotorsOff();
    targetPct = 0;
    mode = MODE_IDLE;
    Serial.printf("[%s] %s -> Semua motor OFF (0%%).\n", modeName(MODE_IDLE), label);
  }
}

void updateRampMode(uint32_t now) {
  switch (rampPhase) {
    case RAMP_UP:
      if (now - lastRampStepMs >= RAMP_STEP_MS) {
        lastRampStepMs = now;
        if (currentPct < RAMP_PEAK_PCT) {
          applyTargetPct(currentPct + 1);
          if ((currentPct % 10 == 0) || (currentPct == RAMP_PEAK_PCT)) {
            Serial.printf("  [RAMP NAIK ] %2u%% | duty=%4lu/%lu\n",
                          (unsigned int)currentPct,
                          (unsigned long)activeDisplayDuty(),
                          (unsigned long)PWM_MAX_DUTY);
          }
        }
        if (currentPct >= RAMP_PEAK_PCT) {
          rampPhase = RAMP_HOLD;
          modeStartMs = now;
          Serial.printf("  [RAMP TAHAN] %2u%% selama %lu ms\n",
                        (unsigned int)currentPct,
                        (unsigned long)RAMP_HOLD_MS);
        }
      }
      break;

    case RAMP_HOLD:
      if (now - modeStartMs >= RAMP_HOLD_MS) {
        rampPhase = RAMP_DOWN;
        lastRampStepMs = now;
      }
      break;

    case RAMP_DOWN:
      if (now - lastRampStepMs >= RAMP_STEP_MS) {
        lastRampStepMs = now;
        if (currentPct > 0) {
          applyTargetPct(currentPct - 1);
          if (currentPct > 0 && (currentPct % 10 == 0)) {
            Serial.printf("  [RAMP TURUN] %2u%% | duty=%4lu/%lu\n",
                          (unsigned int)currentPct,
                          (unsigned long)activeDisplayDuty(),
                          (unsigned long)PWM_MAX_DUTY);
          }
        }
        if (currentPct == 0) {
          applyAllMotorsOff();
          targetPct = 0;
          mode = MODE_IDLE;
          Serial.println(F("[RAMP] Auto-ramp selesai -> Semua motor OFF (0%)."));
        }
      }
      break;
  }
}

void updateSequenceMode(uint32_t now) {
  switch (seqPhase) {
    case SEQ_RUN:
      if (now - modeStartMs >= SEQ_RUN_MS) {
        applyAllMotorsOff();
        if (seqMotorIdx + 1 >= NUM_MOTORS) {
          targetPct = 0;
          mode = MODE_IDLE;
          Serial.println(F("[SEQ] Tes urutan M1..M4 selesai -> Semua motor OFF (0%)."));
        } else {
          seqPhase = SEQ_PAUSE;
          modeStartMs = now;
          Serial.printf("  [SEQ] %s selesai -> jeda %lu ms...\n",
                        MOTORS[seqMotorIdx].name,
                        (unsigned long)SEQ_PAUSE_MS);
        }
      }
      break;

    case SEQ_PAUSE:
      if (now - modeStartMs >= SEQ_PAUSE_MS) {
        seqMotorIdx++;
        seqPhase = SEQ_RUN;
        modeStartMs = now;
        applyExclusiveMotorPct(seqMotorIdx, SEQ_DUTY_PCT);

        Serial.printf("  [SEQ %u/%u] Menyalakan %s (%s / GPIO%u) @ %u%% | duty=%lu/%lu\n",
                      (unsigned int)(seqMotorIdx + 1),
                      (unsigned int)NUM_MOTORS,
                      MOTORS[seqMotorIdx].name,
                      MOTORS[seqMotorIdx].xiaoPinLabel,
                      (unsigned int)MOTORS[seqMotorIdx].gpio,
                      (unsigned int)motorPct[seqMotorIdx],
                      (unsigned long)motorDuty[seqMotorIdx],
                      (unsigned long)PWM_MAX_DUTY);
      }
      break;
  }
}

void updateManualMode(uint32_t now) {
  if (now - manualActiveStartMs >= SAFETY_TIMEOUT_MS) {
    emergencyStop("Safety timeout 15 detik tercapai (tidak ada perintah baru)");
    return;
  }

  if (currentPct != targetPct && (now - lastRampStepMs >= RAMP_STEP_MS)) {
    lastRampStepMs = now;
    if (currentPct < targetPct) {
      applyTargetPct(currentPct + 1);
    } else {
      applyTargetPct(currentPct - 1);
    }
  }

  if ((currentPct > 0 || targetPct > 0) && (now - lastStatusPrintMs >= STATUS_PRINT_MS)) {
    lastStatusPrintMs = now;
    uint32_t elapsedMs = now - manualActiveStartMs;
    uint32_t remMs = (elapsedMs < SAFETY_TIMEOUT_MS) ? (SAFETY_TIMEOUT_MS - elapsedMs) : 0;

    Serial.print(F("[MANUAL "));
    printTargetTag();
    Serial.printf("] Saat ini: %3u%% | Target: %3u%% | Duty: %4lu/%lu | Sisa timeout: %.1fs\n",
                  (unsigned int)currentPct,
                  (unsigned int)targetPct,
                  (unsigned long)activeDisplayDuty(),
                  (unsigned long)PWM_MAX_DUTY,
                  remMs / 1000.0f);
  }
}

void setup() {
  // Amankan seluruh pin Gate MOSFET secepat mungkin saat boot agar tidak ada motor menyentak
  for (uint8_t i = 0; i < NUM_MOTORS; i++) {
    digitalWrite(MOTORS[i].gpio, LOW);
    pinMode(MOTORS[i].gpio, OUTPUT);
  }

#ifdef LED_BUILTIN
  pinMode(LED_BUILTIN, OUTPUT);
  setStatusLed(false);
#endif

  Serial.begin(115200);
  uint32_t t0 = millis();
  while (!Serial && (millis() - t0) < 3000) {
    delay(10);
  }
  delay(200);

  Serial.println(F("\n================================================="));
  Serial.println(F("  ESP-DRONE: TEST 4 MOTOR SEKALIGUS (XIAO S3)"));
  Serial.println(F("================================================="));
  Serial.println(F("Mapping pin sesuai Schematic_esp-drone_2026-10-31:"));
  Serial.println(F("  - M1 (Q1/D1/C1) : D0 / GPIO1"));
  Serial.println(F("  - M2 (Q2/D2/C2) : D1 / GPIO2"));
  Serial.println(F("  - M3 (Q3/D3/C3) : D3 / GPIO4"));
  Serial.println(F("  - M4 (Q4/D4/C4) : D8 / GPIO7"));
  Serial.println(F("PENTING: Lepas semua 4 propeller sebelum tes & pastikan polaritas LiHV benar!\n"));

  allPwmReady = true;
  for (uint8_t i = 0; i < NUM_MOTORS; i++) {
    motorPwmOk[i] = initSingleMotorPwm(i);
    if (motorPwmOk[i]) {
      Serial.printf("[OK]    %s (%s / GPIO%u) : %lu Hz | %u-bit (0..%lu)\n",
                    MOTORS[i].name,
                    MOTORS[i].xiaoPinLabel,
                    (unsigned int)MOTORS[i].gpio,
                    (unsigned long)PWM_FREQ_HZ,
                    (unsigned int)PWM_RES_BITS,
                    (unsigned long)PWM_MAX_DUTY);
    } else {
      allPwmReady = false;
      Serial.printf("[GAGAL] %s (%s / GPIO%u) gagal inisialisasi LEDC PWM!\n",
                    MOTORS[i].name,
                    MOTORS[i].xiaoPinLabel,
                    (unsigned int)MOTORS[i].gpio);
    }
  }

  applyAllMotorsOff();
  printHelpMenu();
}

void loop() {
  handleSerialInput();

  uint32_t now = millis();
  switch (mode) {
    case MODE_TICK:
    case MODE_PULSE:
      updateTimedMode(now);
      break;

    case MODE_RAMP:
      updateRampMode(now);
      break;

    case MODE_SEQ:
      updateSequenceMode(now);
      break;

    case MODE_MANUAL:
      updateManualMode(now);
      break;

    case MODE_IDLE:
    default:
      break;
  }
}
