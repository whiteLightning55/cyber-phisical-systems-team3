#pragma once
#include <stdbool.h>

// Giroscopio Z de un MPU6050 (GY-521) por I2C (Wire). Pines y direccion en config.h.
bool  imu_init();                         // true si el chip respondio y quedo configurado
bool  imu_read_gz(float* gz_rad_s);       // rad/s, antihorario-positivo (signo y escala de config.h), SIN quitar bias
float imu_calibrate_bias(int samples, int period_ms);   // promedio con el robot QUIETO
