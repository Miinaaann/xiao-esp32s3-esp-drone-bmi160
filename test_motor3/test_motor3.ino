/*
 * Test Wiring Motor 3 - XIAO ESP32-S3 + MOSFET AO3404 (Brushed Coreless)
 * Sesuai skematik ESP-Drone:
 *   XIAO ESP32-S3         Rangkaian Driver Motor 3 (Q3 / M3)
 *   -------------         ----------------------------------
 *   D3 / GPIO4    ------> R5 (100 ohm) ------> Gate (G) Q3 (AO3404)
 *   GND           ------> R6 (10k ohm) ------> Gate (G) Q3 (pull-down)
 *   GND           ------> Source (S) Q3 & '-' Baterai LiPo 1S
 *   VBAT (+ LiPo) ------> Motor 3 '+' & Katoda D3 (1N5819, sisi strip)
 *   Drain (D) Q3  ------> Motor 3 '-' & Anoda D3 (1N5819)
 *   C4 (100nF)    ------> Dipasang paralel di terminal Motor 3 (+ dan -)
 *
 * Referensi pin motor lain pada skematik (untuk tes tahap berikutnya):
 *   - Motor 1 (PWM1) : D0 / GPIO1
 *   - Motor 2 (PWM2) : D1 / GPIO2
 *   - Motor 3 (PWM3) : D3 / GPIO4  <-- AKTIF PADA SKETCH INI
 *   - Motor 4 (PWM4) : D8 / GPIO7
 *
 * PERINGATAN KESELAMATAN:
 *   1. LEPAS PROPELLER (baling-baling) sebelum menguji motor!
 *   2. Daya motor diambil langsung dari VBAT (LiPo 1S + C1 220uF),
 *      BUKAN dari pin 5V atau 3V3 XIAO ESP32-S3.
 *   3. Pastikan GND baterai, Source MOSFET, dan GND XIAO terhubung bersama.
 *
 * Pengaturan Arduino IDE:
 *   - Board          : XIAO_ESP32S3
 *   - USB CDC On Boot: Enabled (default)
 *   - Serial Monitor : 115200 baud
 *   - Library        : Tidak perlu install library tambahan (LEDC bawaan ESP32)
 */

#include <Arduino.h>

// Pin Motor 3 sesuai skematik XIAO ESP32-S3
static const uint8_t  PIN_MOTOR3_PWM         = 4;      // D3 / GPIO4 (PWM3)

// Konfigurasi PWM LEDC (>= 20 kHz sesuai catatan skematik agar motor senyap)
static const uint32_t PWM_FREQ_HZ            = 25000;  // 25 kHz
static const uint8_t  PWM_RES_BITS           = 10;     // 10-bit (0..1023)
static const uint32_t PWM_MAX_DUTY           = (1UL << PWM_RES_BITS) - 1UL;
static const uint8_t  LEDC_FALLBACK_CH       = 0;      // Fallback jika ESP32 Core < 3.0

// Parameter keselamatan & gerak halus
static const uint32_t SAFETY_TIMEOUT_MS      = 15000;  // Auto-stop manual setelah 15 detik
static const uint32_t RAMP_STEP_MS           = 15;     // Soft-ramp ~1% per 15 ms
static const uint32_t DIGIT_IDLE_COMMIT_MS   = 80;     // Timeout angka jika tanpa Newline
static const uint32_t STATUS_PRINT_MS        = 500;    // Interval cetak status saat berputar

// Parameter tes otomatis
static const uint8_t  TICK_DUTY_PCT          = 25;     // Kick test: 25%
static const uint32_t TICK_DURATION_MS       = 200;    // 200 ms
static const uint8_t  PULSE_DUTY_PCT         = 20;     // Pulse test: 20%
static const uint32_t PULSE_DURATION_MS      = 1500;   // 1.5 detik
static const uint8_t  RAMP_PEAK_PCT          = 50;     // Ramp aman dibatasi 50%
static const uint32_t RAMP_HOLD_MS           = 500;    // Tahan 500 ms di puncak
static const uint8_t  MANUAL_STEP_PCT        = 5;      // Langkah '+' / '-'
static const uint8_t  HIGH_THROTTLE_WARN_PCT = 60;

// LED onboard XIAO ESP32-S3 (GPIO21) aktif LOW
static const bool     LED_ACTIVE_LOW         = true;

enum TestMode : uint8_t {
  MODE_IDLE = 0,
  MODE_MANUAL,
  MODE_TICK,
  MODE_PULSE,
  MODE_RAMP
};

enum RampPhase : uint8_t {
  RAMP_UP = 0,
  RAMP_HOLD,
  RAMP_DOWN
};

bool      pwmReady          = false;
TestMode  mode              = MODE_IDLE;
RampPhase rampPhase         = RAMP_UP;

uint8_t   currentPct        = 0;
uint8_t   targetPct         = 0;
uint32_t  currentDuty       = 0;

uint32_t  modeStartMs       = 0;
uint32_t  testDurationMs    = 0;
uint32_t  manualActiveStartMs = 0;
uint32_t  lastRampStepMs    = 0;
uint32_t  lastStatusPrintMs = 0;

char      digitBuf[4]       = {0};
uint8_t   digitLen          = 0;
uint32_t  lastDigitMs       = 0;

void setStatusLed(bool on) {
#ifdef LED_BUILTIN
  uint8_t level = LED_ACTIVE_LOW ? (on ? LOW : HIGH) : (on ? HIGH : LOW);
  digitalWrite(LED_BUILTIN, level);
#else
  (void)on;
#endif
}

const char *modeName(TestMode m) {
  switch (m) {
    case MODE_IDLE:   return "IDLE";
    case MODE_MANUAL: return "MANUAL";
    case MODE_TICK:   return "KICK";
    case MODE_PULSE:  return "PULSE";
    case MODE_RAMP:   return "RAMP";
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

void writeMotorRawDuty(uint32_t duty) {
  if (duty > PWM_MAX_DUTY) {
    duty = PWM_MAX_DUTY;
  }
  currentDuty = duty;

  if (pwmReady) {
#if defined(ESP_ARDUINO_VERSION_MAJOR) && (ESP_ARDUINO_VERSION_MAJOR >= 3)
    ledcWrite(PIN_MOTOR3_PWM, duty);
#else
    ledcWrite(LEDC_FALLBACK_CH, duty);
#endif
  } else {
    digitalWrite(PIN_MOTOR3_PWM, LOW);
  }

  setStatusLed(duty > 0);
}

void applyMotorPct(uint8_t pct) {
  if (pct > 100) {
    pct = 100;
  }
  currentPct = pct;
  writeMotorRawDuty(pctToDuty(pct));
}

bool initMotorPwm() {
#if defined(ESP_ARDUINO_VERSION_MAJOR) && (ESP_ARDUINO_VERSION_MAJOR >= 3)
  if (!ledcAttach(PIN_MOTOR3_PWM, PWM_FREQ_HZ, PWM_RES_BITS)) {
    return false;
  }
  return ledcWrite(PIN_MOTOR3_PWM, 0);
#else
  if (ledcSetup(LEDC_FALLBACK_CH, PWM_FREQ_HZ, PWM_RES_BITS) == 0) {
    return false;
  }
  ledcAttachPin(PIN_MOTOR3_PWM, LEDC_FALLBACK_CH);
  ledcWrite(LEDC_FALLBACK_CH, 0);
  return true;
#endif
}

void printStatusLine() {
  Serial.printf("Status: mode=%s | throttle=%u%% (target=%u%%) | duty=%lu/%lu | pin=D3/GPIO%u @ %lu Hz\n",
                modeName(mode),
                (unsigned int)currentPct,
                (unsigned int)targetPct,
                (unsigned long)currentDuty,
                (unsigned long)PWM_MAX_DUTY,
                (unsigned int)PIN_MOTOR3_PWM,
                (unsigned long)PWM_FREQ_HZ);
}

void printHelpMenu() {
  Serial.println(F("\n--- MENU PERINTAH TEST MOTOR 3 (D3 / GPIO4) ---"));
  Serial.println(F("  t        : Kick/Tick test (25% selama 200 ms -> cek putaran & arah)"));
  Serial.println(F("  p        : Pulse test (20% selama 1.5 detik)"));
  Serial.println(F("  r        : Auto ramp test (0% -> 50% -> 0%, tekan tombol apa saja untuk batal)"));
  Serial.println(F("  0 - 100  : Set throttle manual dalam persen (contoh: 15 lalu Enter)"));
  Serial.println(F("  + / -    : Naikkan / turunkan throttle manual sebesar 5%"));
  Serial.println(F("  s / Spasi: EMERGENCY STOP (matikan motor seketika)"));
  Serial.println(F("  h / ?    : Tampilkan menu & status saat ini"));
  Serial.println(F("Catatan: Mode manual otomatis berhenti setelah 15 detik tanpa perintah baru."));
  printStatusLine();
}

void emergencyStop(const char *reason) {
  applyMotorPct(0);
  targetPct = 0;
  mode = MODE_IDLE;
  digitLen = 0;

  if (reason != nullptr && reason[0] != '\0') {
    Serial.printf("\n[STOP] %s -> Motor 3 OFF (0%% | duty=0/%lu)\n",
                  reason, (unsigned long)PWM_MAX_DUTY);
  } else {
    Serial.printf("\n[STOP] Motor 3 OFF (0%% | duty=0/%lu)\n",
                  (unsigned long)PWM_MAX_DUTY);
  }
}

bool ensurePwmReady() {
  if (pwmReady) {
    return true;
  }
  Serial.println(F("[GAGAL] LEDC PWM belum aktif. Periksa konfigurasi board XIAO_ESP32S3."));
  return false;
}

void startTimedTest(TestMode newMode, uint8_t dutyPct, uint32_t durationMs, const char *label) {
  if (!ensurePwmReady()) {
    return;
  }
  uint32_t now = millis();
  mode = newMode;
  targetPct = dutyPct;
  modeStartMs = now;
  testDurationMs = durationMs;
  lastStatusPrintMs = now;
  applyMotorPct(dutyPct);

  Serial.printf("\n[%s] %s (%u%% | duty=%lu/%lu selama %lu ms)...\n",
                modeName(newMode),
                label,
                (unsigned int)currentPct,
                (unsigned long)currentDuty,
                (unsigned long)PWM_MAX_DUTY,
                (unsigned long)durationMs);
}

void startRampTest() {
  if (!ensurePwmReady()) {
    return;
  }
  uint32_t now = millis();
  mode = MODE_RAMP;
  rampPhase = RAMP_UP;
  targetPct = RAMP_PEAK_PCT;
  lastRampStepMs = now;
  lastStatusPrintMs = now;
  applyMotorPct(0);

  Serial.printf("\n[RAMP] Memulai auto-ramp 0%% -> %u%% -> 0%% (tekan 's' / spasi / tombol lain untuk batal)...\n",
                (unsigned int)RAMP_PEAK_PCT);
}

void setManualThrottle(uint16_t requestedPct, bool warnHigh) {
  if (!ensurePwmReady()) {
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

  Serial.printf("\n[MANUAL] Target throttle diset ke %u%% (duty target=%lu/%lu, timeout 15s).\n",
                (unsigned int)targetPct,
                (unsigned long)pctToDuty(targetPct),
                (unsigned long)PWM_MAX_DUTY);

  if (warnHigh && targetPct > HIGH_THROTTLE_WARN_PCT && prevTarget <= HIGH_THROTTLE_WARN_PCT) {
    Serial.printf("[PERINGATAN] Throttle > %u%%! Pastikan propeller dilepas & baterai LiPo kuat.\n",
                  (unsigned int)HIGH_THROTTLE_WARN_PCT);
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

    // Emergency stop selalu prioritas tertinggi dan membatalkan input angka yang belum selesai
    if (c == 's' || c == 'S' || c == ' ') {
      emergencyStop("Emergency stop oleh user");
      continue;
    }

    // Abaikan karakter baris baru setelah mem-flush digit yang sedang diketik
    if (c == '\r' || c == '\n') {
      flushDigitBuffer();
      continue;
    }

    // Mode auto-ramp dapat dibatalkan seketika oleh tombol apa pun (selain CR/LF)
    if (mode == MODE_RAMP) {
      emergencyStop("Auto-ramp dibatalkan oleh input user");
      continue;
    }

    if (c >= '0' && c <= '9') {
      if (digitLen < sizeof(digitBuf) - 1) {
        digitBuf[digitLen++] = c;
      }
      lastDigitMs = now;
      continue;
    }

    // Karakter perintah non-digit: flush angka jika ada sebelum memproses perintah
    flushDigitBuffer();

    switch (c) {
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

  // Dukungan Serial Monitor dengan mode "No line ending"
  if (digitLen > 0 && (now - lastDigitMs >= DIGIT_IDLE_COMMIT_MS)) {
    flushDigitBuffer();
  }
}

void updateTimedMode(uint32_t now) {
  if (now - modeStartMs >= testDurationMs) {
    const char *label = (mode == MODE_TICK) ? "Kick test selesai" : "Pulse test selesai";
    applyMotorPct(0);
    targetPct = 0;
    mode = MODE_IDLE;
    Serial.printf("[%s] %s -> Motor 3 OFF (0%%).\n", modeName(MODE_IDLE), label);
  }
}

void updateRampMode(uint32_t now) {
  switch (rampPhase) {
    case RAMP_UP:
      if (now - lastRampStepMs >= RAMP_STEP_MS) {
        lastRampStepMs = now;
        if (currentPct < RAMP_PEAK_PCT) {
          applyMotorPct(currentPct + 1);
          if (currentPct % 10 == 0) {
            Serial.printf("  [RAMP NAIK ] %2u%% | duty=%4lu/%lu\n",
                          (unsigned int)currentPct,
                          (unsigned long)currentDuty,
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
          applyMotorPct(currentPct - 1);
          if (currentPct > 0 && (currentPct % 10 == 0)) {
            Serial.printf("  [RAMP TURUN] %2u%% | duty=%4lu/%lu\n",
                          (unsigned int)currentPct,
                          (unsigned long)currentDuty,
                          (unsigned long)PWM_MAX_DUTY);
          }
        }
        if (currentPct == 0) {
          targetPct = 0;
          mode = MODE_IDLE;
          Serial.println(F("[RAMP] Auto-ramp selesai -> Motor 3 OFF (0%)."));
        }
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
      applyMotorPct(currentPct + 1);
    } else {
      applyMotorPct(currentPct - 1);
    }
  }

  if ((currentPct > 0 || targetPct > 0) && (now - lastStatusPrintMs >= STATUS_PRINT_MS)) {
    lastStatusPrintMs = now;
    uint32_t elapsedMs = now - manualActiveStartMs;
    uint32_t remMs = (elapsedMs < SAFETY_TIMEOUT_MS) ? (SAFETY_TIMEOUT_MS - elapsedMs) : 0;
    Serial.printf("[MANUAL] Saat ini: %3u%% | Target: %3u%% | Duty: %4lu/%lu | Sisa timeout: %.1fs\n",
                  (unsigned int)currentPct,
                  (unsigned int)targetPct,
                  (unsigned long)currentDuty,
                  (unsigned long)PWM_MAX_DUTY,
                  remMs / 1000.0f);
  }
}

void setup() {
  // Amankan pin Gate MOSFET secepat mungkin saat boot agar motor tidak menyentak
  digitalWrite(PIN_MOTOR3_PWM, LOW);
  pinMode(PIN_MOTOR3_PWM, OUTPUT);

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
  Serial.println(F("  ESP-DRONE: TEST WIRING MOTOR 3 (D3 / GPIO4)"));
  Serial.println(F("================================================="));
  Serial.println(F("Checklist wiring Motor 3 (Q3 AO3404):"));
  Serial.println(F("  - D3 (GPIO4) -> R5 (100 ohm) -> Gate Q3"));
  Serial.println(F("  - Gate Q3    -> R6 (10k ohm) -> GND (pull-down)"));
  Serial.println(F("  - Source Q3  -> GND (bersama GND XIAO & '-' baterai)"));
  Serial.println(F("  - Drain Q3   -> Motor 3 '-' & Anoda D3 (1N5819)"));
  Serial.println(F("  - VBAT (+)   -> Motor 3 '+' & Katoda D3 (1N5819, sisi strip)"));
  Serial.println(F("  - C4 (100nF) -> Paralel di terminal Motor 3"));
  Serial.println(F("PENTING: Lepas propeller dan pastikan VBAT terpasang!"));

  pwmReady = initMotorPwm();
  if (pwmReady) {
    Serial.printf("\n[OK] LEDC PWM aktif di D3 (GPIO%u) | %lu Hz | %u-bit (duty 0..%lu)\n",
                  (unsigned int)PIN_MOTOR3_PWM,
                  (unsigned long)PWM_FREQ_HZ,
                  (unsigned int)PWM_RES_BITS,
                  (unsigned long)PWM_MAX_DUTY);
  } else {
    Serial.println(F("\n[GAGAL] Gagal mengaktifkan LEDC PWM di D3 (GPIO4)!"));
  }

  applyMotorPct(0);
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

    case MODE_MANUAL:
      updateManualMode(now);
      break;

    case MODE_IDLE:
    default:
      break;
  }
}
