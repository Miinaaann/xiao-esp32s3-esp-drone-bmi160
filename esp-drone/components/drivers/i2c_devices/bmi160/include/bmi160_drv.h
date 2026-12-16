/**
 * ESP-Drone Firmware
 *
 * Minimal Bosch BMI160 I2C driver for ESP-Drone flight controller.
 */
#ifndef __BMI160_DRV_H__
#define __BMI160_DRV_H__

#include <stdbool.h>
#include <stdint.h>

#include "i2cdev.h"

#define BMI160_ADDR_LOW              0x68
#define BMI160_ADDR_HIGH             0x69
#define BMI160_CHIP_ID               0xD1

/* BMI160 register map */
#define BMI160_REG_CHIP_ID           0x00
#define BMI160_REG_ERR_REG           0x02
#define BMI160_REG_PMU_STATUS        0x03
#define BMI160_REG_DATA_START        0x0C
#define BMI160_REG_STATUS            0x1B
#define BMI160_REG_ACC_CONF          0x40
#define BMI160_REG_ACC_RANGE         0x41
#define BMI160_REG_GYR_CONF          0x42
#define BMI160_REG_GYR_RANGE         0x43
#define BMI160_REG_INT_EN_1          0x51
#define BMI160_REG_INT_OUT_CTRL      0x53
#define BMI160_REG_INT_MAP_1         0x56
#define BMI160_REG_CMD               0x7E

/* Commands */
#define BMI160_CMD_SOFT_RESET        0xB6
#define BMI160_CMD_ACC_NORMAL        0x11
#define BMI160_CMD_GYR_NORMAL        0x15

/* Full-scale ranges and sensitivities */
#define BMI160_ACC_RANGE_16G         0x0C
#define BMI160_G_PER_LSB_16G         (16.0f / 32768.0f)
#define BMI160_GYR_RANGE_2000DPS     0x00
#define BMI160_DEG_PER_LSB_2000DPS   (2000.0f / 32768.0f)

/* ODR and filter bandwidth presets */
#define BMI160_ACC_CONF_1600HZ_OSR4  0x0C
#define BMI160_ACC_CONF_1600HZ_NORM  0x2C
#define BMI160_GYR_CONF_1600HZ_OSR4  0x0C

/**
 * Bind the BMI160 driver to an initialized I2C bus and 7-bit address.
 */
void bmi160Init(I2C_Dev *i2cPort, uint8_t devAddr);

/**
 * Verify BMI160 presence on the I2C bus by reading CHIP_ID (0xD1).
 */
bool bmi160TestConnection(void);

/**
 * Soft-reset BMI160, wake accel/gyro to Normal mode, and configure 1600 Hz ODR
 * with OSR4 filtering (+/-16g accel, +/-2000 deg/s gyro).
 */
bool bmi160ConfigureDefault(void);

/**
 * Update the ACC_CONF register (used to switch bandwidth for prop testing).
 */
bool bmi160SetAccConf(uint8_t accConf);

/**
 * Burst-read raw 16-bit signed accelerometer and gyroscope samples.
 */
bool bmi160ReadMotion6(int16_t *ax, int16_t *ay, int16_t *az,
                       int16_t *gx, int16_t *gy, int16_t *gz);

/**
 * Verify chip ID, power mode, error register, and plausible gravity readings.
 */
bool bmi160SelfTest(void);

#endif /* __BMI160_DRV_H__ */
