# XIAO ESP32-S3 ESP-Drone (BMI160) — WIP

> **Status:** Work in Progress (not final / belum final). Firmware, schematics, and hardware test sketches are still under active testing and tuning.

Custom **ESP-Drone** workspace targeting **Seeed Studio XIAO ESP32-S3** with a **Bosch BMI160 (GY-BMI160)** IMU over I2C, **4x AO3404** N-MOSFET brushed motor drivers (8520 coreless), and battery voltage sensing.

Built on top of [`espressif/esp-drone`](https://github.com/espressif/esp-drone) (upstream base commit `9d5a4f8`).

## Repository Structure

```text
.
├── esp-drone/          # ESP-IDF firmware with BMI160 driver & XIAO ESP32-S3 profile
├── hardware/           # Schematics (SVG/PNG), EasyEDA JSON, and Python schematic scripts
├── test_bmi160/        # Arduino sketch to verify GY-BMI160 I2C wiring & INT1
├── test_motor3/        # Arduino sketch to verify single MOSFET motor channel (M3)
├── test_4motors/       # Arduino sketch to verify all 4 brushed motor channels
└── run_cfclient.ps1    # Helper script to launch local Crazyflie Client (.venv-cfclient)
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

## Key Firmware Changes (vs Upstream `espressif/esp-drone`)

- Added Bosch BMI160 I2C driver component (`esp-drone/components/drivers/i2c_devices/bmi160/`).
- Added BMI160 Crazyflie sensor HAL (`esp-drone/components/core/crazyflie/hal/src/sensors_bmi160.c` & `sensors_bmi160.h`) and Kconfig selection (`CONFIG_IMU_BMI160`, `CONFIG_BMI160_I2C_ADDR`).
- Added dynamic GPIO-to-ADC1 channel lookup in `adc_esp32.c` using `CONFIG_ADC1_PIN`.
- Added configurable brushed motor PWM frequency (`CONFIG_MOTOR_PWM_FREQ_HZ`, set to `25000` Hz in `sdkconfig.defaults.esp32s3`) and active-low blue LED support (`CONFIG_LED_BLUE_ACTIVE_LOW`).
- Adjusted `wifi_esp32.c` and `sdkconfig.defaults.esp32s3` for XIAO ESP32-S3 SoftAP stability (`WIFI_STORAGE_RAM`, channel 11, 15 dBm max TX power, USB Serial/JTAG console).

## Building Firmware (ESP-IDF)

```powershell
cd esp-drone
idf.py set-target esp32s3
idf.py build
idf.py -p COMx flash monitor
```

> **Safety Note:** Always remove propellers before testing motors or running hardware test sketches.
