/**
 * ESP-Drone Firmware
 *
 * Sensors HAL implementation for Bosch BMI160 IMU (I2C).
 */
#include <inttypes.h>
#include <math.h>
#include <stdbool.h>
#include <stdint.h>

#include "FreeRTOS.h"
#include "queue.h"
#include "semphr.h"
#include "task.h"

#include "driver/gpio.h"
#include "esp_err.h"
#include "esp_timer.h"

#include "bmi160_drv.h"
#include "config.h"
#include "filter.h"
#include "i2cdev.h"
#include "ledseq.h"
#include "param.h"
#include "sensors_bmi160.h"
#include "sound.h"
#include "static_mem.h"
#include "stm32_legacy.h"
#include "system.h"
#define DEBUG_MODULE "SENSORS"
#include "debug_cf.h"

/*
 * Board-relative BMI160 axis alignment.
 * Adjust these macros if the GY-BMI160 breakout is rotated/flipped on the frame:
 *   - Roll right wing down  => gyro.x > 0, acc.y < 0 (depends on Crazyflie convention)
 *   - Nose up (pitch up)    => gyro.y > 0 (or check cfclient horizon)
 *   - Yaw clockwise         => gyro.z < 0 (right-hand rule: +Z up)
 *   - Level flat on table   => acc.z ~ +1.0 g
 */
#ifndef BMI160_SWAP_XY
#define BMI160_SWAP_XY 1
#endif
#ifndef BMI160_SIGN_X
#define BMI160_SIGN_X -1
#endif
#ifndef BMI160_SIGN_Y
#define BMI160_SIGN_Y  1
#endif
#ifndef BMI160_SIGN_Z
#define BMI160_SIGN_Z  1
#endif

#define SENSORS_DEG_PER_LSB_CFG             BMI160_DEG_PER_LSB_2000DPS
#define SENSORS_G_PER_LSB_CFG               BMI160_G_PER_LSB_16G

#define SENSORS_SAMPLE_PERIOD_US            1000
#define SENSORS_VARIANCE_MAN_TEST_TIMEOUT   M2T(2000)
#define SENSORS_MAN_TEST_LEVEL_MAX          5.0f

#define SENSORS_ACC_SCALE_SAMPLES           200
#define GYRO_NBR_OF_AXES                    3
#define GYRO_MIN_BIAS_TIMEOUT_MS            M2T(1 * 1000)
#define SENSORS_NBR_OF_BIAS_SAMPLES         1024
#define GYRO_VARIANCE_BASE                  5000

#define GYRO_LPF_CUTOFF_FREQ                80
#define ACCEL_LPF_CUTOFF_FREQ               30

#define PITCH_CALIB (CONFIG_PITCH_CALIB * 1.0f / 100.0f)
#define ROLL_CALIB  (CONFIG_ROLL_CALIB * 1.0f / 100.0f)

typedef struct {
    Axis3f bias;
    Axis3f variance;
    Axis3f mean;
    bool isBiasValueFound;
    bool isBufferFilled;
    Axis3i16 *bufHead;
    Axis3i16 buffer[SENSORS_NBR_OF_BIAS_SAMPLES];
} BiasObj;

static xQueueHandle accelerometerDataQueue;
STATIC_MEM_QUEUE_ALLOC(accelerometerDataQueue, 1, sizeof(Axis3f));
static xQueueHandle gyroDataQueue;
STATIC_MEM_QUEUE_ALLOC(gyroDataQueue, 1, sizeof(Axis3f));

static xSemaphoreHandle sensorsDataReady;
static xSemaphoreHandle dataReady;
static esp_timer_handle_t imuSampleTimer;

static bool isInit = false;
static sensorData_t sensorData;
static volatile uint64_t imuIntTimestamp;

static Axis3i16 gyroRaw;
static Axis3i16 accelRaw;
static BiasObj gyroBiasRunning;
static Axis3f gyroBias;
static bool gyroBiasFound = false;
static float accScaleSum = 0.0f;
static float accScale = 1.0f;

static lpf2pData accLpf[3];
static lpf2pData gyroLpf[3];

static bool isBmi160TestPassed = false;
static bool isMagnetometerPresent = false;
static bool isBarometerPresent = false;
static bool isPmw3901Present = false;

static float cosPitch;
static float sinPitch;
static float cosRoll;
static float sinRoll;
static float pitchCalibDeg = PITCH_CALIB;
static float rollCalibDeg = ROLL_CALIB;
static float appliedPitchCalibDeg = 0.0f;
static float appliedRollCalibDeg = 0.0f;
static bool calibTrigInit = false;

STATIC_MEM_TASK_ALLOC(sensorsTask, SENSORS_TASK_STACKSIZE);

static int16_t scaleSignedAxis(int16_t value, int8_t sign)
{
    if (sign < 0) {
        return (value == INT16_MIN) ? INT16_MAX : (int16_t)(-value);
    }
    return value;
}

static void mapRawAxes(int16_t rawX, int16_t rawY, int16_t rawZ, Axis3i16 *mapped)
{
#if BMI160_SWAP_XY
    mapped->x = scaleSignedAxis(rawY, BMI160_SIGN_X);
    mapped->y = scaleSignedAxis(rawX, BMI160_SIGN_Y);
#else
    mapped->x = scaleSignedAxis(rawX, BMI160_SIGN_X);
    mapped->y = scaleSignedAxis(rawY, BMI160_SIGN_Y);
#endif
    mapped->z = scaleSignedAxis(rawZ, BMI160_SIGN_Z);
}

static void applyAxis3fLpf(lpf2pData *data, Axis3f *in)
{
    for (uint8_t i = 0; i < 3; i++) {
        in->axis[i] = lpf2pApply(&data[i], in->axis[i]);
    }
}

static void sensorsBiasObjInit(BiasObj *bias)
{
    bias->isBufferFilled = false;
    bias->isBiasValueFound = false;
    bias->bufHead = bias->buffer;
}

static void sensorsAddBiasValue(BiasObj *bias, int16_t x, int16_t y, int16_t z)
{
    bias->bufHead->x = x;
    bias->bufHead->y = y;
    bias->bufHead->z = z;
    bias->bufHead++;

    if (bias->bufHead >= &bias->buffer[SENSORS_NBR_OF_BIAS_SAMPLES]) {
        bias->bufHead = bias->buffer;
        bias->isBufferFilled = true;
    }
}

static void sensorsCalculateVarianceAndMean(BiasObj *bias, Axis3f *varOut, Axis3f *meanOut)
{
    int64_t sum[GYRO_NBR_OF_AXES] = {0};
    int64_t sumSq[GYRO_NBR_OF_AXES] = {0};

    for (uint32_t i = 0; i < SENSORS_NBR_OF_BIAS_SAMPLES; i++) {
        sum[0] += bias->buffer[i].x;
        sum[1] += bias->buffer[i].y;
        sum[2] += bias->buffer[i].z;
        sumSq[0] += (int64_t)bias->buffer[i].x * bias->buffer[i].x;
        sumSq[1] += (int64_t)bias->buffer[i].y * bias->buffer[i].y;
        sumSq[2] += (int64_t)bias->buffer[i].z * bias->buffer[i].z;
    }

    varOut->x = (float)(sumSq[0] - ((sum[0] * sum[0]) / SENSORS_NBR_OF_BIAS_SAMPLES));
    varOut->y = (float)(sumSq[1] - ((sum[1] * sum[1]) / SENSORS_NBR_OF_BIAS_SAMPLES));
    varOut->z = (float)(sumSq[2] - ((sum[2] * sum[2]) / SENSORS_NBR_OF_BIAS_SAMPLES));

    meanOut->x = (float)sum[0] / SENSORS_NBR_OF_BIAS_SAMPLES;
    meanOut->y = (float)sum[1] / SENSORS_NBR_OF_BIAS_SAMPLES;
    meanOut->z = (float)sum[2] / SENSORS_NBR_OF_BIAS_SAMPLES;
}

static bool sensorsFindBiasValue(BiasObj *bias)
{
    static int32_t varianceSampleTime = 0;
    bool foundBias = false;

    if (bias->isBufferFilled) {
        sensorsCalculateVarianceAndMean(bias, &bias->variance, &bias->mean);

        if (bias->variance.x < GYRO_VARIANCE_BASE &&
            bias->variance.y < GYRO_VARIANCE_BASE &&
            bias->variance.z < GYRO_VARIANCE_BASE &&
            (varianceSampleTime + (int32_t)GYRO_MIN_BIAS_TIMEOUT_MS < (int32_t)xTaskGetTickCount())) {
            varianceSampleTime = (int32_t)xTaskGetTickCount();
            bias->bias.x = bias->mean.x;
            bias->bias.y = bias->mean.y;
            bias->bias.z = bias->mean.z;
            foundBias = true;
            bias->isBiasValueFound = true;
        }
    }

    return foundBias;
}

static bool processGyroBias(int16_t gx, int16_t gy, int16_t gz, Axis3f *gyroBiasOut)
{
    sensorsAddBiasValue(&gyroBiasRunning, gx, gy, gz);

    if (!gyroBiasRunning.isBiasValueFound) {
        sensorsFindBiasValue(&gyroBiasRunning);

        if (gyroBiasRunning.isBiasValueFound) {
            soundSetEffect(SND_CALIB);
            ledseqRun(&seq_calibrated);
            DEBUG_PRINTI("BMI160 gyro bias calibrated (var=%.0f, %.0f, %.0f)",
                         (double)gyroBiasRunning.variance.x,
                         (double)gyroBiasRunning.variance.y,
                         (double)gyroBiasRunning.variance.z);
        }
    }

    gyroBiasOut->x = gyroBiasRunning.bias.x;
    gyroBiasOut->y = gyroBiasRunning.bias.y;
    gyroBiasOut->z = gyroBiasRunning.bias.z;

    return gyroBiasRunning.isBiasValueFound;
}

static bool processAccScale(int16_t ax, int16_t ay, int16_t az)
{
    static bool accBiasFound = false;
    static uint32_t accScaleSumCount = 0;

    if (!accBiasFound) {
        float fx = (float)ax * SENSORS_G_PER_LSB_CFG;
        float fy = (float)ay * SENSORS_G_PER_LSB_CFG;
        float fz = (float)az * SENSORS_G_PER_LSB_CFG;
        accScaleSum += sqrtf(fx * fx + fy * fy + fz * fz);
        accScaleSumCount++;

        if (accScaleSumCount == SENSORS_ACC_SCALE_SAMPLES) {
            float meanScale = accScaleSum / SENSORS_ACC_SCALE_SAMPLES;
            accScale = (meanScale > 0.5f) ? meanScale : 1.0f;
            accBiasFound = true;
        }
    }

    return accBiasFound;
}

static void sensorsUpdateCalibTrig(void)
{
    if (!calibTrigInit ||
        pitchCalibDeg != appliedPitchCalibDeg ||
        rollCalibDeg != appliedRollCalibDeg) {
        appliedPitchCalibDeg = pitchCalibDeg;
        appliedRollCalibDeg = rollCalibDeg;
        cosPitch = cosf(appliedPitchCalibDeg * (float)M_PI / 180.0f);
        sinPitch = sinf(appliedPitchCalibDeg * (float)M_PI / 180.0f);
        cosRoll = cosf(appliedRollCalibDeg * (float)M_PI / 180.0f);
        sinRoll = sinf(appliedRollCalibDeg * (float)M_PI / 180.0f);
        calibTrigInit = true;
    }
}

static void sensorsAccAlignToGravity(Axis3f *in, Axis3f *out)
{
    sensorsUpdateCalibTrig();

    Axis3f rx;
    Axis3f ry;

    rx.x = in->x;
    rx.y = in->y * cosRoll - in->z * sinRoll;
    rx.z = in->y * sinRoll + in->z * cosRoll;

    ry.x = rx.x * cosPitch - rx.z * sinPitch;
    ry.y = rx.y;
    ry.z = rx.x * sinPitch + rx.z * cosPitch;

    out->x = ry.x;
    out->y = ry.y;
    out->z = ry.z;
}

static void processAccGyroMeasurements(int16_t rawAx, int16_t rawAy, int16_t rawAz,
                                       int16_t rawGx, int16_t rawGy, int16_t rawGz)
{
    Axis3f accScaled;

    mapRawAxes(rawAx, rawAy, rawAz, &accelRaw);
    mapRawAxes(rawGx, rawGy, rawGz, &gyroRaw);

    gyroBiasFound = processGyroBias(gyroRaw.x, gyroRaw.y, gyroRaw.z, &gyroBias);
    if (gyroBiasFound) {
        processAccScale(accelRaw.x, accelRaw.y, accelRaw.z);
    }

    sensorData.gyro.x = (gyroRaw.x - gyroBias.x) * SENSORS_DEG_PER_LSB_CFG;
    sensorData.gyro.y = (gyroRaw.y - gyroBias.y) * SENSORS_DEG_PER_LSB_CFG;
    sensorData.gyro.z = (gyroRaw.z - gyroBias.z) * SENSORS_DEG_PER_LSB_CFG;
    applyAxis3fLpf(gyroLpf, &sensorData.gyro);

    accScaled.x = ((float)accelRaw.x * SENSORS_G_PER_LSB_CFG) / accScale;
    accScaled.y = ((float)accelRaw.y * SENSORS_G_PER_LSB_CFG) / accScale;
    accScaled.z = ((float)accelRaw.z * SENSORS_G_PER_LSB_CFG) / accScale;

    sensorsAccAlignToGravity(&accScaled, &sensorData.acc);
    applyAxis3fLpf(accLpf, &sensorData.acc);
}

static void imuTimerCallback(void *arg)
{
    (void)arg;
    imuIntTimestamp = usecTimestamp();
    xSemaphoreGive(sensorsDataReady);
}

static void sensorsTask(void *param)
{
    (void)param;
    uint32_t consecutiveI2CErr = 0;

    systemWaitStart();
    vTaskDelay(M2T(50));

    esp_err_t err = esp_timer_start_periodic(imuSampleTimer, SENSORS_SAMPLE_PERIOD_US);
    if (err != ESP_OK) {
        DEBUG_PRINTE("Failed to start 1 kHz IMU sample timer: %s", esp_err_to_name(err));
        vTaskDelete(NULL);
        return;
    }

    while (1) {
        if (pdTRUE == xSemaphoreTake(sensorsDataReady, portMAX_DELAY)) {
            sensorData.interruptTimestamp = imuIntTimestamp;

            int16_t ax = 0, ay = 0, az = 0;
            int16_t gx = 0, gy = 0, gz = 0;
            if (bmi160ReadMotion6(&ax, &ay, &az, &gx, &gy, &gz)) {
                consecutiveI2CErr = 0;
                processAccGyroMeasurements(ax, ay, az, gx, gy, gz);
            } else {
                consecutiveI2CErr++;
                if (consecutiveI2CErr == 1 || (consecutiveI2CErr % 1000) == 0) {
                    DEBUG_PRINTW("BMI160 I2C read failed (count=%" PRIu32 ")", consecutiveI2CErr);
                }
            }

            xQueueOverwrite(accelerometerDataQueue, &sensorData.acc);
            xQueueOverwrite(gyroDataQueue, &sensorData.gyro);
            xSemaphoreGive(dataReady);
        }
    }
}

static bool sensorsDeviceInit(void)
{
    isMagnetometerPresent = false;
    isBarometerPresent = false;
    isPmw3901Present = false;

    vTaskDelay(M2T(50));

    if (!i2cdevInit(I2C0_DEV)) {
        DEBUG_PRINTE("Sensor I2C bus initialization [FAIL].");
        return false;
    }

    bmi160Init(I2C0_DEV, CONFIG_BMI160_I2C_ADDR);

    if (!bmi160TestConnection()) {
        DEBUG_PRINTE("BMI160 I2C connection [FAIL].");
        DEBUG_PRINTE("Critical IMU unavailable; stabilization remains disabled.");
        return false;
    }
    DEBUG_PRINTI("BMI160 I2C connection [OK].");

    if (!bmi160ConfigureDefault()) {
        DEBUG_PRINTE("BMI160 configuration [FAIL].");
        return false;
    }

    for (uint8_t i = 0; i < 3; i++) {
        lpf2pInit(&gyroLpf[i], 1000, GYRO_LPF_CUTOFF_FREQ);
        lpf2pInit(&accLpf[i], 1000, ACCEL_LPF_CUTOFF_FREQ);
    }

    sensorsUpdateCalibTrig();
    DEBUG_PRINTI("BMI160 sensors init done (pitch_calib=%.2f, roll_calib=%.2f)",
                 (double)pitchCalibDeg, (double)rollCalibDeg);
    return true;
}

static bool sensorsTimerAndGpioInit(void)
{
    /* Keep INT1 GPIO as a safe pulled-down input without attaching a 1600 Hz ISR. */
    const gpio_config_t ioConf = {
        .intr_type = GPIO_INTR_DISABLE,
        .pin_bit_mask = (1ULL << CONFIG_MPU_PIN_INT),
        .mode = GPIO_MODE_INPUT,
        .pull_down_en = 1,
        .pull_up_en = 0,
    };
    gpio_config(&ioConf);

    sensorsDataReady = xSemaphoreCreateBinary();
    dataReady = xSemaphoreCreateBinary();
    if (sensorsDataReady == NULL || dataReady == NULL) {
        DEBUG_PRINTE("Failed to allocate sensor semaphores");
        return false;
    }

    const esp_timer_create_args_t timerArgs = {
        .callback = imuTimerCallback,
        .arg = NULL,
        .dispatch_method = ESP_TIMER_TASK,
        .name = "imu_1khz",
    };
    esp_err_t err = esp_timer_create(&timerArgs, &imuSampleTimer);
    if (err != ESP_OK) {
        DEBUG_PRINTE("Failed to create IMU timer: %s", esp_err_to_name(err));
        return false;
    }

    return true;
}

void sensorsBmi160Init(void)
{
    if (isInit) {
        return;
    }

    sensorsBiasObjInit(&gyroBiasRunning);
    if (!sensorsDeviceInit()) {
        return;
    }
    if (!sensorsTimerAndGpioInit()) {
        return;
    }

    accelerometerDataQueue = STATIC_MEM_QUEUE_CREATE(accelerometerDataQueue);
    gyroDataQueue = STATIC_MEM_QUEUE_CREATE(gyroDataQueue);
    STATIC_MEM_TASK_CREATE(sensorsTask, sensorsTask, SENSORS_TASK_NAME, NULL, SENSORS_TASK_PRI);

    isInit = true;
}

bool sensorsBmi160Test(void)
{
    if (!isInit) {
        DEBUG_PRINTE("Error while initializing BMI160 sensor task");
        return false;
    }

    isBmi160TestPassed = false;
    for (int i = 0; i < 30; i++) {
        if (bmi160SelfTest()) {
            isBmi160TestPassed = true;
            break;
        }
        vTaskDelay(M2T(20));
    }

    return isBmi160TestPassed;
}

bool sensorsBmi160AreCalibrated(void)
{
    return gyroBiasFound;
}

bool sensorsBmi160ManufacturingTest(void)
{
    if (!bmi160SelfTest()) {
        return false;
    }

    sensorsBiasObjInit(&gyroBiasRunning);
    uint32_t startTick = xTaskGetTickCount();
    Axis3i16 a = {0};
    Axis3i16 g = {0};
    bool calibrated = false;

    while (xTaskGetTickCount() - startTick < SENSORS_VARIANCE_MAN_TEST_TIMEOUT) {
        int16_t rawAx, rawAy, rawAz, rawGx, rawGy, rawGz;
        if (bmi160ReadMotion6(&rawAx, &rawAy, &rawAz, &rawGx, &rawGy, &rawGz)) {
            mapRawAxes(rawAx, rawAy, rawAz, &a);
            mapRawAxes(rawGx, rawGy, rawGz, &g);
            if (processGyroBias(g.x, g.y, g.z, &gyroBias)) {
                gyroBiasFound = true;
                calibrated = true;
                break;
            }
        }
        vTaskDelay(M2T(1));
    }

    if (!calibrated) {
        DEBUG_PRINTE("BMI160 gyro variance test [FAIL]");
        return false;
    }

    Axis3f acc = {
        .x = (float)a.x * SENSORS_G_PER_LSB_CFG,
        .y = (float)a.y * SENSORS_G_PER_LSB_CFG,
        .z = (float)a.z * SENSORS_G_PER_LSB_CFG,
    };
    float pitch = atan2f(-acc.x, sqrtf(acc.y * acc.y + acc.z * acc.z)) * 180.0f / (float)M_PI;
    float roll = atan2f(acc.y, acc.z) * 180.0f / (float)M_PI;

    if (fabsf(roll) < SENSORS_MAN_TEST_LEVEL_MAX && fabsf(pitch) < SENSORS_MAN_TEST_LEVEL_MAX) {
        DEBUG_PRINTI("BMI160 acc level test [OK]");
        return true;
    }

    DEBUG_PRINTE("BMI160 acc level test Roll:%0.2f, Pitch:%0.2f [FAIL]", (double)roll, (double)pitch);
    return false;
}

void sensorsBmi160Acquire(sensorData_t *sensors, const uint32_t tick)
{
    (void)tick;
    sensorsReadGyro(&sensors->gyro);
    sensorsReadAcc(&sensors->acc);
    sensorsReadMag(&sensors->mag);
    sensorsReadBaro(&sensors->baro);
    sensors->interruptTimestamp = sensorData.interruptTimestamp;
}

void sensorsBmi160WaitDataReady(void)
{
    xSemaphoreTake(dataReady, portMAX_DELAY);
}

bool sensorsBmi160ReadGyro(Axis3f *gyro)
{
    return (gyroDataQueue != NULL) && (pdTRUE == xQueueReceive(gyroDataQueue, gyro, 0));
}

bool sensorsBmi160ReadAcc(Axis3f *acc)
{
    return (accelerometerDataQueue != NULL) && (pdTRUE == xQueueReceive(accelerometerDataQueue, acc, 0));
}

bool sensorsBmi160ReadMag(Axis3f *mag)
{
    (void)mag;
    return false;
}

bool sensorsBmi160ReadBaro(baro_t *baro)
{
    (void)baro;
    return false;
}

void sensorsBmi160SetAccMode(accModes accMode)
{
    switch (accMode) {
        case ACC_MODE_PROPTEST:
            bmi160SetAccConf(BMI160_ACC_CONF_1600HZ_NORM);
            for (uint8_t i = 0; i < 3; i++) {
                lpf2pInit(&accLpf[i], 1000, 250);
            }
            break;
        case ACC_MODE_FLIGHT:
        default:
            bmi160SetAccConf(BMI160_ACC_CONF_1600HZ_OSR4);
            for (uint8_t i = 0; i < 3; i++) {
                lpf2pInit(&accLpf[i], 1000, ACCEL_LPF_CUTOFF_FREQ);
            }
            break;
    }
}

void sensorsBmi160DataAvailableCallback(void)
{
}

PARAM_GROUP_START(imu_sensors)
PARAM_ADD(PARAM_UINT8 | PARAM_RONLY, HMC5883L, &isMagnetometerPresent)
PARAM_ADD(PARAM_UINT8 | PARAM_RONLY, MS5611, &isBarometerPresent)
PARAM_GROUP_STOP(imu_sensors)

PARAM_GROUP_START(imu_tests)
PARAM_ADD(PARAM_UINT8 | PARAM_RONLY, bmi160, &isBmi160TestPassed)
PARAM_ADD(PARAM_UINT8 | PARAM_RONLY, HMC5883L, &isMagnetometerPresent)
PARAM_ADD(PARAM_UINT8 | PARAM_RONLY, pmw3901, &isPmw3901Present)
PARAM_ADD(PARAM_UINT8 | PARAM_RONLY, MS5611, &isBarometerPresent)
PARAM_GROUP_STOP(imu_tests)

PARAM_GROUP_START(imu_calib)
PARAM_ADD(PARAM_FLOAT, pitch, &pitchCalibDeg)
PARAM_ADD(PARAM_FLOAT, roll, &rollCalibDeg)
PARAM_GROUP_STOP(imu_calib)
