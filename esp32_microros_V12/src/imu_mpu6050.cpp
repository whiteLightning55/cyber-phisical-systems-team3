#include <Arduino.h>
#include <Wire.h>
#include <math.h>
#include "imu_mpu6050.h"
#include "config.h"
#include "bosch/bmi270.h"

static struct bmi2_dev imu = {};
static uint8_t imuAddress = 0x68;
static bool initialized = false;

static constexpr float DEG2RAD_BMI =
    3.14159265358979f / 180.0f;

// Lectura I2C para la API Bosch
static BMI2_INTF_RETURN_TYPE bus_read(
    uint8_t reg, uint8_t *data,
    uint32_t len, void *ptr)
{
    uint8_t addr = *(uint8_t *)ptr;

    Wire.beginTransmission(addr);
    Wire.write(reg);

    if (Wire.endTransmission(false) != 0)
        return -1;

    if (Wire.requestFrom(addr, (uint8_t)len) != len)
        return -1;

    for (uint32_t i = 0; i < len; i++)
        data[i] = Wire.read();

    return 0;
}

// Escritura I2C para la API Bosch
static BMI2_INTF_RETURN_TYPE bus_write(
    uint8_t reg, const uint8_t *data,
    uint32_t len, void *ptr)
{
    uint8_t addr = *(uint8_t *)ptr;

    Wire.beginTransmission(addr);
    Wire.write(reg);

    if (Wire.write(data, len) != len) {
        Wire.endTransmission();
        return -1;
    }

    return Wire.endTransmission() == 0 ? 0 : -1;
}

// Temporizacion requerida por Bosch
static void bus_delay(uint32_t us, void *ptr)
{
    (void)ptr;

    if (us >= 1000) {
        delay(us / 1000);
        us %= 1000;
    }

    if (us)
        delayMicroseconds(us);
}

bool imu_init()
{
    initialized = false;

    Wire.begin(IMU_SDA_GPIO, IMU_SCL_GPIO, 400000);
    Wire.setTimeOut(20);

    imu = {};
    imu.intf = BMI2_I2C_INTF;
    imu.intf_ptr = &imuAddress;
    imu.read = bus_read;
    imu.write = bus_write;
    imu.delay_us = bus_delay;
    imu.read_write_len = 32;
    imu.config_file_ptr = nullptr;

    if (bmi270_init(&imu) != BMI2_OK)
        return false;

    struct bmi2_sens_config cfg = {};
    cfg.type = BMI2_GYRO;

    if (bmi2_get_sensor_config(&cfg, 1, &imu) != BMI2_OK)
        return false;

    cfg.cfg.gyr.odr = BMI2_GYR_ODR_100HZ;
    cfg.cfg.gyr.range = BMI2_GYR_RANGE_500;
    cfg.cfg.gyr.bwp = BMI2_GYR_NORMAL_MODE;
    cfg.cfg.gyr.noise_perf = BMI2_PERF_OPT_MODE;
    cfg.cfg.gyr.filter_perf = BMI2_PERF_OPT_MODE;

    if (bmi2_set_sensor_config(&cfg, 1, &imu) != BMI2_OK)
        return false;

    uint8_t sensor = BMI2_GYRO;

    if (bmi2_sensor_enable(&sensor, 1, &imu) != BMI2_OK)
        return false;

    delay(100);
    initialized = true;

    return true;
}

bool imu_read_gz(float *gz_rad_s)
{
    if (!initialized || gz_rad_s == nullptr)
        return false;

    struct bmi2_sens_data data = {};

    if (bmi2_get_sensor_data(&data, &imu) != BMI2_OK)
        return false;

    const float dps =
        (float)data.gyr.z * (500.0f / 32768.0f);

    *gz_rad_s =
        IMU_YAW_SIGN *
        IMU_YAW_SCALE *
        dps *
        DEG2RAD_BMI;

    return isfinite(*gz_rad_s);
}

float imu_calibrate_bias(int samples, int period_ms)
{
    double sum = 0.0;
    int valid = 0;

    for (int i = 0; i < samples; i++) {
        float gz;

        if (imu_read_gz(&gz)) {
            sum += gz;
            valid++;
        }

        delay(period_ms);
    }

    return valid ? (float)(sum / valid) : 0.0f;
}
