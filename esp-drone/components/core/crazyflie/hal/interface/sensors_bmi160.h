/**
 * ESP-Drone Firmware
 *
 * Sensors HAL implementation for Bosch BMI160 IMU (I2C).
 */
#ifndef __SENSORS_BMI160_H__
#define __SENSORS_BMI160_H__

#include "sensors.h"

void sensorsBmi160Init(void);
bool sensorsBmi160Test(void);
bool sensorsBmi160AreCalibrated(void);
bool sensorsBmi160ManufacturingTest(void);
void sensorsBmi160Acquire(sensorData_t *sensors, const uint32_t tick);
void sensorsBmi160WaitDataReady(void);
bool sensorsBmi160ReadGyro(Axis3f *gyro);
bool sensorsBmi160ReadAcc(Axis3f *acc);
bool sensorsBmi160ReadMag(Axis3f *mag);
bool sensorsBmi160ReadBaro(baro_t *baro);
void sensorsBmi160SetAccMode(accModes accMode);
void sensorsBmi160DataAvailableCallback(void);

#endif /* __SENSORS_BMI160_H__ */
