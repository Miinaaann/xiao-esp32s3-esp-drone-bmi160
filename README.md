# XIAO ESP32-S3 ESP-Drone (BMI160)

> **Status:** Hardware & Firmware Verified — Pending Final Hover Flight Test & PID Tuning

Custom **ESP-Drone** quadcopter flight controller built around the **Seeed Studio XIAO ESP32-S3**, a **Bosch BMI160 (GY-BMI160)** 6-axis IMU over I2C, **4x AO3404** low-side N-MOSFET brushed motor drivers (8520 coreless motors), and resistive battery voltage sensing (`VBAT_SENSE`).

Built on top of [`espressif/esp-drone`](https://github.com/espressif/esp-drone) (upstream base commit `9d5a4f8`).

![XIAO ESP32-S3 ESP-Drone Hardware Prototype](docs/images/hardware-prototype.jpg)

## Hardware Specifications

- **MCU:** Seeed Studio XIAO ESP32-S3 (240 MHz dual-core Xtensa LX7, native USB Serial/JTAG, Wi-Fi SoftAP telemetry)
- **IMU:** Bosch GY-BMI160 6-axis accelerometer/gyroscope over I2C (`0x68`) with hardware `INT1` Data Ready interrupt
- **Propulsion & Motor Drivers:** 4x 8520 brushed coreless motors driven by AO3404 low-side N-MOSFETs at 25 kHz LEDC PWM (`100R` gate series, `10k` gate pull-down, `1N5819` Schottky flyback diodes, and `100nF` snubber capacitors)
- **Power & Voltage Monitoring:** 1S LiHV battery rail with `220uF` bulk decoupling capacitor and `100k / 100k` resistive divider (`VBAT/2`) into `ADC1_CH8`
- **Build:** Custom soldered perfboard carrier mounted on a 3D-printed micro quadcopter frame

## Schematic

![ESP-Drone BMI160 Schematic](hardware/schematic-esp-drone-bmi160.svg)

- SVG Schematic: [`hardware/schematic-esp-drone-bmi160.svg`](hardware/schematic-esp-drone-bmi160.svg)
- EasyEDA Source JSON: [`hardware/schematic-esp-drone-bmi160.json`](hardware/schematic-esp-drone-bmi160.json)

## Repository Structure

```text
.
├── docs/images/
│   └── hardware-prototype.jpg          # Physical prototype build photo
├── esp-drone/                          # ESP-IDF firmware with BMI160 driver & XIAO ESP32-S3 profile
├── hardware/
│   ├── schematic-esp-drone-bmi160.svg  # Latest rendered schematic
│   └── schematic-esp-drone-bmi160.json # Latest EasyEDA schematic JSON
├── testing/
│   ├── test_4motors/                   # Arduino sketch to verify all 4 MOSFET motor channels (25 kHz)
│   └── test_bmi160/                    # Arduino sketch to verify GY-BMI160 I2C wiring & INT1
└── run_cfclient.ps1                    # Helper script to launch local Crazyflie Client (.venv-cfclient)
```

## Hardware Pinout (`sdkconfig.defaults.esp32s3`)

| Function | XIAO ESP32-S3 Pin | GPIO | Notes |
| :--- | :--- | :--- | :--- |
| Motor 1 (M1 PWM) | D0 | `GPIO1` | AO3404 low-side MOSFET, 25 kHz LEDC PWM |
| Motor 2 (M2 PWM) | D1 | `GPIO2` | AO3404 low-side MOSFET, 25 kHz LEDC PWM |
| Motor 3 (M3 PWM) | D3 | `GPIO4` | AO3404 low-side MOSFET, 25 kHz LEDC PWM |
| Motor 4 (M4 PWM) | D8 | `GPIO7` | AO3404 low-side MOSFET, 25 kHz LEDC PWM |
| BMI160 SDA | D4 | `GPIO5` | I2C `0x68` (`SA0/SDO` -> `GND`, `CS` -> `3V3`) |
| BMI160 SCL | D5 | `GPIO6` | I2C bus 0 |
| BMI160 INT1 | D9 | `GPIO8` | Configured as `CONFIG_MPU_PIN_INT` |
| VBAT_SENSE | D10 | `GPIO9` | ADC1_CH8 via 100k / 100k resistor divider |
| Status LED (Blue) | Onboard LED | `GPIO21` | Active-low (`CONFIG_LED_BLUE_ACTIVE_LOW=y`) |

## Key Firmware Engineering Changes (vs Upstream `espressif/esp-drone`)

- **BMI160 Driver & HAL Integration:** Added Bosch BMI160 I2C driver (`esp-drone/components/drivers/i2c_devices/bmi160/`), Crazyflie sensor HAL (`esp-drone/components/core/crazyflie/hal/src/sensors_bmi160.c` & `sensors_bmi160.h`), and Kconfig selection (`CONFIG_IMU_BMI160`, `CONFIG_BMI160_I2C_ADDR`).
- **Live IMU Level Calibration & Alignment Fix:** Added runtime `imu_calib.pitch` / `imu_calib.roll` Crazyflie parameters in `sensors_bmi160.c`, fixed pitch gravity-alignment rotation in `sensorsAccAlignToGravity()`, expanded `CONFIG_PITCH_CALIB` / `CONFIG_ROLL_CALIB` Kconfig range to `-1500..1500` (±15°), and set board-calibrated defaults (`CONFIG_PITCH_CALIB=718`, `CONFIG_ROLL_CALIB=90`).
- **Safe Arming & Watchdog Disarm Flow:** Implemented auto-arming on zero-thrust CRTP setpoints in `crtp_commander_rpyt.c` and automatic disarming on commander shutdown watchdog timeout in `commander.c`.
- **Board-Specific Peripherals (`sdkconfig.defaults.esp32s3`):** Added dynamic GPIO-to-ADC1 channel lookup in `adc_esp32.c` (`CONFIG_ADC1_PIN`), configurable brushed motor PWM frequency (`CONFIG_MOTOR_PWM_FREQ_HZ=25000`), and active-low blue status LED support (`CONFIG_LED_BLUE_ACTIVE_LOW=y`).
- **SoftAP & USB Console Tuning:** Configured `wifi_esp32.c` and `sdkconfig.defaults.esp32s3` for XIAO ESP32-S3 SoftAP stability (`WIFI_STORAGE_RAM`, channel 11, 15 dBm max TX power, full RF calibration on boot, and native USB Serial/JTAG console).

## Verification Status

- [x] BMI160 I2C (`0x68`), `CHIP_ID=0xD1`, and `INT1` Data Ready interrupt verification ([`testing/test_bmi160`](testing/test_bmi160/test_bmi160.ino))
- [x] 4-channel 25 kHz LEDC PWM + AO3404 MOSFET motor drive sequence and throttle ramp verification ([`testing/test_4motors`](testing/test_4motors/test_4motors.ino))
- [x] ESP-IDF firmware build & flash on XIAO ESP32-S3 with `VBAT_SENSE` ADC telemetry and Wi-Fi SoftAP link
- [x] Crazyflie Client (`cfclient`) connection, live attitude & `imu_calib` parameter tuning, and zero-thrust arm / WDT disarm safety flow
- [ ] Free-hover flight test confirmation & final PID tuning

## Building & Flashing (ESP-IDF)

```powershell
cd esp-drone
idf.py set-target esp32s3
idf.py build
idf.py -p COMx flash monitor
```

After flashing, connect to the drone's Wi-Fi SoftAP and launch the local Crazyflie Client (if configured in `.venv-cfclient`):

```powershell
.\run_cfclient.ps1
```

## Hardware Bring-Up Sketches (`testing/`)

Standalone Arduino IDE sketches (board `XIAO_ESP32S3`, Serial Monitor `115200` baud) used to validate hardware before flying the full ESP-IDF firmware:

- [`testing/test_bmi160/test_bmi160.ino`](testing/test_bmi160/test_bmi160.ino): Scans I2C bus (`0x68`), verifies `CHIP_ID=0xD1`, enables accel/gyro normal mode, and checks `INT1` Data Ready pulse frequency alongside live roll/pitch readings.
- [`testing/test_4motors/test_4motors.ino`](testing/test_4motors/test_4motors.ino): Provides sequential M1–M4 wiring checks, kick/pulse/ramp tests, individual motor targeting (`m1`–`m4`), 15 s manual safety timeout, and emergency stop (`s` / Space).

> **Safety Note:** Always remove all 4 propellers before running motor tests, flashing firmware, or checking throttle response on the bench.

## License & Credits

- Firmware base: [`espressif/esp-drone`](https://github.com/espressif/esp-drone)
- License: GNU General Public License v3.0 — see [`esp-drone/LICENSE`](esp-drone/LICENSE).
