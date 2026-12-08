#pragma once
// ============================================================
//  Configuracion central del AGV  (ESP32-S3 + micro-ROS)
//  Todo lo que tienes que ajustar para TU robot esta aqui.
// ============================================================
#include <stdint.h>

// ---------- Enlace micro-ROS con la Rubik Pi ----------
// Serial = UART0 = el puerto USB-UART de la devkit (/dev/ttyUSB0 en la Rubik).
// Debe coincidir con el agente:  micro_ros_agent serial --dev /dev/ttyUSB0 -b 921600
// (115200 no alcanza para publicar /odom a 20 Hz)
#define UROS_BAUD  115200

// ---------- IMU (se asume MPU6050 / GY-521) ----------
#define IMU_SDA_GPIO    9
#define IMU_SCL_GPIO    8
#define IMU_I2C_ADDR    0x68            // AD0 a GND = 0x68, a 3V3 = 0x69
static constexpr float IMU_YAW_SIGN  = 1.0f;   // pon -1.0f si al girar a la izquierda (antihorario) el yaw baja
static constexpr float IMU_YAW_SCALE = 1.0f;   // ajuste fino: (giro real)/(giro medido). Ver README, paso de calibracion

// ---------- Geometria  (MIDE ESTO, son valores de ejemplo) ----------
static constexpr float WHEEL_RADIUS_M = 0.047f;  // radio efectivo del pinon motriz de la oruga (calibrar con cinta metrica)
static constexpr float TRACK_WIDTH_M  = 0.200f;  // separacion entre orugas (en orugas el efectivo es mayor al fisico)

// ---------- Lados y signos ----------
#define M_LEFT   0                      // motor[0] / enc[0]  (pines 15,16 / 5,4)
#define M_RIGHT  1                      // motor[1] / enc[1]  (pines 11,12 / 42,41)
// En tu codigo original avanzar = velocidad de encoder NEGATIVA (Desired_Speed = -26.5)
static constexpr float FWD_SIGN = 1.0f;

// ---------- PID por rueda (error en RPM -> salida en % de duty) ----------
static constexpr float KP_WHEEL = 0.08f;
static constexpr float KI_WHEEL = 0.08f;
static constexpr float KD_WHEEL = 0.0f;
static constexpr float KFF_WHEEL = 0.0f;         // feed-forward (% duty por RPM objetivo). 0 = solo PID, como tu codigo
static constexpr float PID_I_LIMIT = 60.0f;      // anti-windup: tope de la contribucion integral (% duty)
static constexpr float MOTOR_DEADBAND_TH = 17.0f;// el "th_m1/th_m2" de tu codigo (zona muerta del motor)
// Tu A_Speed_Scaler=1.07 en el motor 0: se conserva como compensacion base (1.0 = depender solo de la IMU)
static constexpr float LEFT_SPEED_TRIM = 1.07f;

// ---------- Lazo de control ----------
static constexpr int   CTRL_PERIOD_MS  = 10;     // 100 Hz, igual que tu dt_us = 10000
static constexpr int64_t CMD_TIMEOUT_US = 500000;// si no llega /cmd_vel en 0.5 s -> se detiene
static constexpr int64_t ENC_TIMEOUT_US = 40000; // sin flancos en 40 ms => velocidad 0
static constexpr float RPM_LPF_ALPHA   = 0.35f;  // filtro pasa-bajas de la velocidad de rueda
static constexpr float MIN_RPM_STOP    = 1.0f;   // objetivo menor a esto = motor apagado

// ---------- Limites de comando ----------
static constexpr float MAX_LIN = 0.30f;          // m/s
static constexpr float MAX_ANG = 1.50f;          // rad/s
static constexpr float ACC_LIN = 0.60f;          // m/s^2 al acelerar (evita patinar las orugas)
static constexpr float ACC_DEC = 1.50f;          // m/s^2 al frenar
static constexpr float ACC_ANG = 2.00f;          // rad/s^2

// ---------- Correccion con IMU ----------
// Recta (w_cmd ~ 0): se mantiene el rumbo con PI sobre el yaw integrado del giroscopio.
static constexpr float KP_HEADING = 2.0f;        // rad/s por rad de error
static constexpr float KI_HEADING = 0.6f;        // quita el sesgo permanente (tu desvio a la izquierda)
static constexpr float I_MAX_HEADING = 0.35f;    // rad/s maximos de correccion integral
// Giro (w_cmd != 0): PI sobre la velocidad angular medida por el giroscopio.
static constexpr float KP_RATE = 0.3f;
static constexpr float KI_RATE = 1.0f;
static constexpr float I_MAX_RATE = 0.6f;
static constexpr float W_STRAIGHT_THRESH = 0.03f;// |w| menor a esto = "quiero ir recto"
static constexpr float V_MOVING_THRESH   = 0.01f;
static constexpr float GYRO_BIAS_TAU_S   = 3.0f; // seguimiento lento del bias del giroscopio cuando el robot esta quieto

// ---------- Odometria ----------
static constexpr float ODOM_RATE_HZ  = 5.0f;
static constexpr float DEBUG_RATE_HZ = 1.0f;

#define UROS_DOMAIN_ID 3
