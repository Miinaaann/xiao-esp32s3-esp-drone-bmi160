/**
 * ESP-Drone Firmware
 *
 * Minimal Bosch BMI160 I2C driver for ESP-Drone flight controller.
 */
#include <math.h>
#include <stddef.h>

#include "freertos/FreeRTOS.h"
#include "freertos/task.h"

#include "bmi160_drv.h"
#include "stm32_legacy.h"
#define DEBUG_MODULE "BMI160"
#include "debug_cf.h"

#define BMI160_PMU_NORMAL         0x01
#define BMI160_MOTION_DATA_LEN    12
#define BMI160_SELFTEST_SAMPLES   5

static I2C_Dev *i2cBus;
static uint8_t bmiAddr = BMI160_ADDR_LOW;
static bool isInit;

static int16_t parseLittleEndian16(const uint8_t *bytes)
{
    return (int16_t)(((uint16_t)bytes[1] << 8) | (uint16_t)bytes[0]);
}

void bmi160Init(I2C_Dev *i2cPort, uint8_t devAddr)
{
    i2cBus = i2cPort;
    bmiAddr = devAddr;
    isInit = (i2cPort != NULL);
}

bool bmi160TestConnection(void)
{
    if (!isInit) {
        return false;
    }

    uint8_t chipId = 0;
    for (int attempt = 0; attempt < 2; attempt++) {
        if (i2cdevReadByte(i2cBus, bmiAddr, BMI160_REG_CHIP_ID, &chipId) &&
            chipId == BMI160_CHIP_ID) {
            return true;
        }
        vTaskDelay(M2T(2));
    }

    DEBUG_PRINTE("BMI160 CHIP_ID check failed at 0x%02X (got 0x%02X)", bmiAddr, chipId);
    return false;
}

bool bmi160ConfigureDefault(void)
{
    if (!isInit) {
        return false;
    }

    if (!i2cdevWriteByte(i2cBus, bmiAddr, BMI160_REG_CMD, BMI160_CMD_SOFT_RESET)) {
        DEBUG_PRINTE("BMI160 soft reset failed");
        return false;
    }
    vTaskDelay(M2T(50));

    if (!bmi160TestConnection()) {
        return false;
    }

    if (!i2cdevWriteByte(i2cBus, bmiAddr, BMI160_REG_CMD, BMI160_CMD_ACC_NORMAL)) {
        DEBUG_PRINTE("BMI160 accel normal mode cmd failed");
        return false;
    }
    vTaskDelay(M2T(10));

    if (!i2cdevWriteByte(i2cBus, bmiAddr, BMI160_REG_CMD, BMI160_CMD_GYR_NORMAL)) {
        DEBUG_PRINTE("BMI160 gyro normal mode cmd failed");
        return false;
    }
    vTaskDelay(M2T(90));

    bool ok = true;
    ok &= i2cdevWriteByte(i2cBus, bmiAddr, BMI160_REG_ACC_CONF, BMI160_ACC_CONF_1600HZ_OSR4);
    ok &= i2cdevWriteByte(i2cBus, bmiAddr, BMI160_REG_ACC_RANGE, BMI160_ACC_RANGE_16G);
    ok &= i2cdevWriteByte(i2cBus, bmiAddr, BMI160_REG_GYR_CONF, BMI160_GYR_CONF_1600HZ_OSR4);
    ok &= i2cdevWriteByte(i2cBus, bmiAddr, BMI160_REG_GYR_RANGE, BMI160_GYR_RANGE_2000DPS);
    ok &= i2cdevWriteByte(i2cBus, bmiAddr, BMI160_REG_INT_EN_1, 0x00);
    if (!ok) {
        DEBUG_PRINTE("BMI160 configuration register write failed");
        return false;
    }

    vTaskDelay(M2T(5));

    uint8_t pmuStatus = 0;
    uint8_t errReg = 0;
    if (!i2cdevReadByte(i2cBus, bmiAddr, BMI160_REG_PMU_STATUS, &pmuStatus) ||
        !i2cdevReadByte(i2cBus, bmiAddr, BMI160_REG_ERR_REG, &errReg)) {
        DEBUG_PRINTE("BMI160 status read failed");
        return false;
    }

    uint8_t accPmu = (pmuStatus >> 4) & 0x03;
    uint8_t gyrPmu = (pmuStatus >> 2) & 0x03;
    DEBUG_PRINTI("BMI160 ready: addr=0x%02X PMU=0x%02X (acc=%u gyr=%u) ERR=0x%02X",
                 bmiAddr, pmuStatus, accPmu, gyrPmu, errReg);

    if (accPmu != BMI160_PMU_NORMAL || gyrPmu != BMI160_PMU_NORMAL || errReg != 0x00) {
        DEBUG_PRINTE("BMI160 invalid post-init status (PMU=0x%02X, ERR=0x%02X)", pmuStatus, errReg);
        return false;
    }

    return true;
}

bool bmi160SetAccConf(uint8_t accConf)
{
    if (!isInit) {
        return false;
    }
    return i2cdevWriteByte(i2cBus, bmiAddr, BMI160_REG_ACC_CONF, accConf);
}

bool bmi160ReadMotion6(int16_t *ax, int16_t *ay, int16_t *az,
                       int16_t *gx, int16_t *gy, int16_t *gz)
{
    if (!isInit || !ax || !ay || !az || !gx || !gy || !gz) {
        return false;
    }

    uint8_t buf[BMI160_MOTION_DATA_LEN] = {0};
    if (!i2cdevReadReg8(i2cBus, bmiAddr, BMI160_REG_DATA_START, sizeof(buf), buf)) {
        return false;
    }

    *gx = parseLittleEndian16(&buf[0]);
    *gy = parseLittleEndian16(&buf[2]);
    *gz = parseLittleEndian16(&buf[4]);
    *ax = parseLittleEndian16(&buf[6]);
    *ay = parseLittleEndian16(&buf[8]);
    *az = parseLittleEndian16(&buf[10]);
    return true;
}

bool bmi160SelfTest(void)
{
    if (!bmi160TestConnection()) {
        return false;
    }

    uint8_t pmuStatus = 0;
    uint8_t errReg = 0;
    if (!i2cdevReadByte(i2cBus, bmiAddr, BMI160_REG_PMU_STATUS, &pmuStatus) ||
        !i2cdevReadByte(i2cBus, bmiAddr, BMI160_REG_ERR_REG, &errReg)) {
        DEBUG_PRINTE("BMI160 self-test failed to read status registers");
        return false;
    }

    uint8_t accPmu = (pmuStatus >> 4) & 0x03;
    uint8_t gyrPmu = (pmuStatus >> 2) & 0x03;
    if (accPmu != BMI160_PMU_NORMAL || gyrPmu != BMI160_PMU_NORMAL || errReg != 0x00) {
        DEBUG_PRINTE("BMI160 self-test status error (PMU=0x%02X, ERR=0x%02X)", pmuStatus, errReg);
        return false;
    }

    for (int i = 0; i < BMI160_SELFTEST_SAMPLES; i++) {
        int16_t ax, ay, az, gx, gy, gz;
        if (!bmi160ReadMotion6(&ax, &ay, &az, &gx, &gy, &gz)) {
            DEBUG_PRINTE("BMI160 self-test burst read failed on sample %d", i);
            return false;
        }

        float axG = (float)ax * BMI160_G_PER_LSB_16G;
        float ayG = (float)ay * BMI160_G_PER_LSB_16G;
        float azG = (float)az * BMI160_G_PER_LSB_16G;
        float magG = sqrtf(axG * axG + ayG * ayG + azG * azG);
        if (magG < 0.3f || magG > 2.0f) {
            DEBUG_PRINTE("BMI160 self-test accel magnitude out of range: %.2f g", (double)magG);
            return false;
        }
        vTaskDelay(M2T(2));
    }

    DEBUG_PRINTI("BMI160 self-test [OK]");
    return true;
}
