#include <Arduino.h>
#include <math.h>
#include <Wire.h>

#include <micro_ros_platformio.h>

#include <rcl/rcl.h>
#include <rclc/rclc.h>
#include <rclc/executor.h>
#include <rmw_microros/rmw_microros.h>

#include <std_msgs/msg/float32.h>
#include <std_msgs/msg/float32_multi_array.h>
#include <geometry_msgs/msg/twist.h>
#include <nav_msgs/msg/odometry.h>

#include "imu_mpu6050.h"      // SOLO este. NO incluir config.h (choca con KP_HEADING, etc.)

// ======================================================
// ROS 2 CONFIGURATION
// ======================================================
//
// Topicos de entrada:
//   /cmd_vel          (geometry_msgs/Twist)  v = linear.x [m/s], w = angular.z [rad/s]
//                     Un cmd_vel distinto de cero cancela cualquier trayectoria.
//                     Un cmd_vel en cero NO cancela una trayectoria en curso.
//                     Si no llega nada en CMD_TIMEOUT_MS el AGV frena.
//   /agv/square_cm    (Float32) cuadrado continuo de lado X cm (+ izq, - der, 0 cancela)
//   /agv/distance_cm  (Float32) recta de X cm (negativo = reversa, 0 cancela)
//   /agv/turn_deg     (Float32) giro sobre su eje en grados, SOLO encoders (+ izq, - der, 0 cancela)
//   /agv/test_duty    (Float32) prueba en lazo abierto con duty fijo (0 = parar)
//
// Topicos de salida:
//   /odom                      (nav_msgs/Odometry) frame "odom" -> "base_link"
//   /agv/distance_travelled_cm (Float32)
//   /agv/debug                 (Float32MultiArray, 14 columnas)
//
// IMPORTANTE: el baudrate subio a 921600 (Odometry es un mensaje grande).
// El agente debe usar:  micro_ros_agent serial --dev /dev/ttyUSB0 -b 921600
//

#define ROS_DOMAIN_ID 3
#define UROS_BAUD     921600

const uint32_t CONTROL_PERIOD_US    = 10000;  // 100 Hz
const uint32_t PUBLISH_PERIOD_MS    = 100;
const uint32_t DEBUG_PERIOD_MS      = 20;
const uint32_t ODOM_PERIOD_MS       = 50;     // 20 Hz
const uint32_t AGENT_PING_PERIOD_MS = 1000;

// ======================================================
// IMU (MPU6050)
// ======================================================

#define IMU_SDA_GPIO 9
#define IMU_SCL_GPIO 8

// ======================================================
// AGV PARAMETERS
// ======================================================

const float WHEEL_DIAMETER_CM   = 4.7f;
const float WHEEL_CIRCUMFERENCE = PI * WHEEL_DIAMETER_CM;
const float PULSES_PER_REV      = 1528.4f;
const float PULSES_PER_CM       = PULSES_PER_REV / WHEEL_CIRCUMFERENCE;

const float WHEEL_SCALE_LEFT  = 1.0f;
const float WHEEL_SCALE_RIGHT = 1.0f;

// *** MEDIR ***: distancia entre los puntos de contacto de las ruedas (cm)
const float TRACK_WIDTH_CM = 20.0f;

// Calibracion de giro para cmd_vel y trayectorias (NO afecta /agv/turn_deg):
// si al terminar el circulo quedo girado DE MENOS, subirlo (1.03, 1.05...)
// si quedo girado DE MAS, bajarlo (0.97, 0.95...)
const float TURN_SCALE = 1.0f;

const float EFFECTIVE_TRACK_CM = TRACK_WIDTH_CM * TURN_SCALE;

// ======================================================
// MOTION PROFILE (aceleracion constante) - trayectorias
// ======================================================

const float CRUISE_SPEED_RPM = 100.0f;  // velocidad en las rectas
const float CORNER_SPEED_RPM = 70.0f;   // velocidad en las esquinas (curvas)
const float START_SPEED_RPM  = 50.0f;   // velocidad de arranque
const float MIN_SPEED_RPM    = 45.0f;   // velocidad minima (llegada al final)
const float ACCEL_RPM_S      = 200.0f;  // aceleracion y frenado CONSTANTES

// Radio de las esquinas del cuadrado. Debe ser mayor que TRACK_WIDTH_CM / 2
// para que la rueda interior siga avanzando. Mas grande = mas suave.
const float CORNER_RADIUS_CM = 20.0f;

// true = el cuadrado se recorre en reversa
const bool SQUARE_REVERSE = true;

const float POSITION_TOLERANCE_CM = 0.5f;

// ======================================================
// GIRO POR ENCODERS (/agv/turn_deg)  <-- CALIBRAR AQUI
// ======================================================
// Si gira DE MENOS, subir el valor. Si gira DE MAS, bajarlo.
// nuevo = actual * 90 / grados_reales
const float TURN_TRACK_LEFT_CM  = 34.0f;   // para +90 (izquierda)
const float TURN_TRACK_RIGHT_CM = 30.0f;   // para -90 (derecha)

// Cuanto retrocede el centro del AGV durante cada giro (cm). 0 = sin retroceso
const float TURN_BACK_LEFT_CM   = 0.0f;
const float TURN_BACK_RIGHT_CM  = 0.0f;

const float TURN_RPM          = 35.0f;   // velocidad maxima de giro
const float TURN_MIN_RPM      = 18.0f;   // velocidad al arrancar y al llegar
const float TURN_ACCEL_RPM_S  = 60.0f;
const float TURN_DECEL_RPM_CM = 6.0f;    // RPM extra por cada cm que falta
const float TURN_SYNC_GAIN    = 4.0f;    // iguala el avance de las dos ruedas
const float TURN_TOL_CM       = 0.1f;

// ======================================================
// /cmd_vel (modo velocidad)
// ======================================================

const uint32_t CMD_TIMEOUT_MS   = 500;     // sin cmd_vel en este tiempo -> frena
const float CMD_MAX_LIN_CMS     = 25.0f;   // cm/s  (~100 RPM con rueda de 4.7 cm)
const float CMD_MAX_ANG_RADS    = 1.5f;    // rad/s
const float CMD_ACC_LIN         = 60.0f;   // cm/s^2 al acelerar
const float CMD_ACC_DEC         = 150.0f;  // cm/s^2 al frenar
const float CMD_ACC_ANG         = 2.0f;    // rad/s^2
const float VEL_MAX_RPM         = 130.0f;  // tope de RPM por rueda
const float MIN_RPM_STOP        = 1.0f;    // objetivo menor a esto = motor apagado

// Correccion con giroscopio en modo velocidad
// Recta: PI sobre el yaw (mantiene rumbo). La integral NO se reinicia entre tramos.
const float VEL_KP_HOLD   = 2.0f;    // rad/s por rad de error
const float VEL_KI_HOLD   = 0.6f;
const float VEL_IMAX_HOLD = 0.35f;   // rad/s maximos de correccion integral
// Giro: PI sobre la velocidad angular medida
const float VEL_KP_RATE   = 0.3f;
const float VEL_KI_RATE   = 1.0f;
const float VEL_IMAX_RATE = 0.6f;
const float W_STRAIGHT_THRESH = 0.03f;  // |w| menor a esto = "quiero ir recto" (rad/s)
const float V_MOVING_THRESH   = 1.0f;   // cm/s

// ======================================================
// PID GAINS
// ======================================================

// PID de velocidad (salida en % de duty, -100 a 100)
const float KP = 0.5f;
const float KI = 1.0f;
const float KD = 0.0f;

// PID de rumbo (trayectorias): error en cm -> correccion en RPM
const float KP_HEADING = 5.0f;
const float KI_HEADING = 3.0f;
const float KD_HEADING = 0.0f;
const float MAX_HEADING_CORRECTION_RPM = 10.0f;
const float MAX_HEADING_INTEGRAL       = 2.0f;

const float SPEED_FILTER_ALPHA = 0.3f;

// ======================================================
// ENCODER PINS
// ======================================================

#define L_ENC_A 5
#define L_ENC_B 4

#define R_ENC_A 42
#define R_ENC_B 41

// ======================================================
// BTS7960 PINS
// ======================================================

#define L_RPWM 15
#define L_LPWM 16

#define R_RPWM 11
#define R_LPWM 12

// ======================================================
// ENCODER CONFIGURATION
// ======================================================

const int ENCODER_SIGN_LEFT  = -1;
const int ENCODER_SIGN_RIGHT = -1;

const int MOTOR_SIGN_LEFT  = 1;
const int MOTOR_SIGN_RIGHT = 1;

// Los contadores crudos NUNCA se reinician (la odometria depende de ello).
// Cada movimiento usa un "cero" propio (baseLeft/baseRight).
volatile int32_t countLeft  = 0;
volatile int32_t countRight = 0;

volatile uint8_t lastStateLeft  = 0;
volatile uint8_t lastStateRight = 0;

portMUX_TYPE encoderMux = portMUX_INITIALIZER_UNLOCKED;

DRAM_ATTR static const int8_t encoderTable[16] = {
     0, -1,  1,  0,
     1,  0,  0, -1,
    -1,  0,  0,  1,
     0,  1, -1,  0
};

// ======================================================
// ENCODER INTERRUPTS
// ======================================================

void IRAM_ATTR leftEncoderISR() {
    uint8_t state = (digitalRead(L_ENC_A) << 1) | digitalRead(L_ENC_B);

    portENTER_CRITICAL_ISR(&encoderMux);
    countLeft += encoderTable[(lastStateLeft << 2) | state];
    lastStateLeft = state;
    portEXIT_CRITICAL_ISR(&encoderMux);
}

void IRAM_ATTR rightEncoderISR() {
    uint8_t state = (digitalRead(R_ENC_A) << 1) | digitalRead(R_ENC_B);

    portENTER_CRITICAL_ISR(&encoderMux);
    countRight += encoderTable[(lastStateRight << 2) | state];
    lastStateRight = state;
    portEXIT_CRITICAL_ISR(&encoderMux);
}

void readEncoders(int32_t &left, int32_t &right) {
    portENTER_CRITICAL(&encoderMux);
    left  = countLeft;
    right = countRight;
    portEXIT_CRITICAL(&encoderMux);
}

// ======================================================
// UNIT CONVERSION
// ======================================================

float rpmToCms(float rpm) { return rpm * WHEEL_CIRCUMFERENCE / 60.0f; }
float cmsToRpm(float cms) { return cms * 60.0f / WHEEL_CIRCUMFERENCE; }

float wrapPi(float a) {
    while (a >  PI) a -= TWO_PI;
    while (a < -PI) a += TWO_PI;
    return a;
}

// Limita la tasa de cambio. Acelerar y frenar pueden tener limites distintos.
float rampTo(float cur, float target, float accUp, float accDn, float dt) {
    bool speedingUp = (fabsf(target) >= fabsf(cur)) && (target * cur >= 0.0f);
    float step = (speedingUp ? accUp : accDn) * dt;
    return cur + constrain(target - cur, -step, step);
}

// ======================================================
// PID CONTROLLER
// ======================================================

class PIDController {

private:

    float integral      = 0.0f;
    float previousError = 0.0f;

public:

    float calculate(float setpoint, float measured, float dt) {

        float error = setpoint - measured;

        float proportional = KP * error;

        float newIntegral =
            integral + 0.5f * dt * (error + previousError);

        float derivative =
            (dt > 0.0f) ? KD * (error - previousError) / dt : 0.0f;

        float output = proportional + KI * newIntegral + derivative;

        float limitedOutput = constrain(output, -100.0f, 100.0f);

        if (output == limitedOutput ||
            (output > 100.0f && error < 0.0f) ||
            (output < -100.0f && error > 0.0f)) {

            integral = newIntegral;
        }

        previousError = error;

        return limitedOutput;
    }

    void reset() {
        integral      = 0.0f;
        previousError = 0.0f;
    }
};

PIDController pidLeft;
PIDController pidRight;

// ======================================================
// MOTOR CONTROL
// ======================================================

const int PWM_MAX = 255;

const float MOTOR_THRESHOLD_LEFT  = 17.0f;
const float MOTOR_THRESHOLD_RIGHT = 17.0f;

void setMotor(int rpwm, int lpwm, float command, float threshold) {

    command = constrain(command, -100.0f, 100.0f);

    if (fabsf(command) < 0.5f) {
        analogWrite(rpwm, 0);
        analogWrite(lpwm, 0);
        return;
    }

    float duty =
        (100.0f - threshold) / 100.0f * fabsf(command) + threshold;

    duty = constrain(duty, 0.0f, 100.0f);

    int pwm = (int)(duty * PWM_MAX / 100.0f);

    if (command > 0.0f) {
        analogWrite(rpwm, pwm);
        analogWrite(lpwm, 0);
    } else {
        analogWrite(rpwm, 0);
        analogWrite(lpwm, pwm);
    }
}

void setLeftMotor(float command) {
    setMotor(L_RPWM, L_LPWM, command * MOTOR_SIGN_LEFT, MOTOR_THRESHOLD_LEFT);
}

void setRightMotor(float command) {
    setMotor(R_RPWM, R_LPWM, command * MOTOR_SIGN_RIGHT, MOTOR_THRESHOLD_RIGHT);
}

void stopMotors() {
    analogWrite(L_RPWM, 0);
    analogWrite(L_LPWM, 0);
    analogWrite(R_RPWM, 0);
    analogWrite(R_LPWM, 0);
}

// ======================================================
// IMU (tarea en el nucleo 0)
// ======================================================
//
// El I2C se lee en una tarea aparte: si el bus se traba, el control y
// micro-ROS (que corren en loop(), nucleo 1) nunca se bloquean.
// La tarea detecta fallos, recupera el bus (9 pulsos de SCL) y reinicializa.

float yawStart = 0.0f;                       // yaw al empezar la trayectoria

static volatile float    g_yaw = 0.0f;       // rad, antihorario positivo, integrado
static volatile float    g_gz  = 0.0f;       // rad/s, sin bias
static volatile bool     g_imuOk = false;
static volatile uint32_t g_imuStampMs = 0;
static volatile bool     g_robotStill = false;   // lo escribe controlStep, lo lee la tarea
static volatile int      g_dbgAddr = 0;          // DIAGNOSTICO: 104 = 0x68, 105 = 0x69, 0 = nadie responde

static inline bool imuFresh() {
    return g_imuOk && ((uint32_t)(millis() - g_imuStampMs) < 100);
}

static void i2cRecover() {
    static bool busUsed = false;
    if (busUsed) Wire.end();
    busUsed = true;
    pinMode(IMU_SCL_GPIO, OUTPUT);
    for (int i = 0; i < 9; i++) {
        digitalWrite(IMU_SCL_GPIO, LOW);  delayMicroseconds(5);
        digitalWrite(IMU_SCL_GPIO, HIGH); delayMicroseconds(5);
    }
    pinMode(IMU_SDA_GPIO, INPUT_PULLUP);
}

void imuTask(void *) {
    float bias = 0.0f;
    bool have = false;
    int fails = 0;
    float stillT = 0.0f;
    uint32_t lastUs = micros();
    TickType_t t = xTaskGetTickCount();

    for (;;) {
        vTaskDelayUntil(&t, pdMS_TO_TICKS(10));

        if (!have) {                          // (re)inicializar + bias con el robot quieto
            i2cRecover();

            // DIAGNOSTICO: busca el chip en 0x68 / 0x69 (se publica en /agv/debug[14])
            Wire.begin(IMU_SDA_GPIO, IMU_SCL_GPIO, 400000);
            int found = 0;
            for (int a = 0x68; a <= 0x69; a++) {
                Wire.beginTransmission((uint8_t)a);
                if (Wire.endTransmission() == 0) found = a;
            }
            g_dbgAddr = found;

            if (imu_init()) {
                bias = imu_calibrate_bias(100, 5);
                have = true;
                fails = 0;
                stillT = 0.0f;
                lastUs = micros();
                t = xTaskGetTickCount();
            } else {
                g_imuOk = false;
                vTaskDelay(pdMS_TO_TICKS(500));
            }
            continue;
        }

        float g;
        if (imu_read_gz(&g)) {
            fails = 0;
            uint32_t now = micros();
            float dt = (now - lastUs) * 1e-6f;
            lastUs = now;

            // Seguimiento lento del bias cuando el robot esta quieto (>0.6 s)
            stillT = g_robotStill ? stillT + dt : 0.0f;
            if (stillT > 0.6f && fabsf(g - bias) < 0.05f) {
                /* V6: mantener bias inicial durante la prueba */
            }

            float gz = g - bias;
            g_gz  = gz;
            g_yaw = g_yaw + gz * dt;
            g_imuStampMs = millis();
            g_imuOk = true;
        } else if (++fails >= 5) {
            g_imuOk = false;
            have = false;                     // fuerza recuperacion + re-init
        }
    }
}

// ======================================================
// PATH (trayectoria continua: rectas y curvas)
// ======================================================
//
// Cada tramo tiene:
//   length    : largo sobre el centro del AGV (cm)
//   curvature : 1/radio (1/cm). 0 = recta, positivo = curva a la izquierda
//   vmax      : velocidad maxima en ese tramo (cm/s)
//
// El AGV recorre todos los tramos SEGUIDOS. Solo frena lo necesario
// (con aceleracion constante) para entrar a las curvas a CORNER_SPEED_RPM.
//

struct PathSegment {
    float length;
    float curvature;
    float vmax;
};

const int MAX_SEGMENTS = 8;

PathSegment path[MAX_SEGMENTS];
float segmentStart[MAX_SEGMENTS + 1];
int   pathLength     = 0;
float pathTotalCm    = 0.0f;
int   pathDir        = 1;     // +1 adelante, -1 reversa
int   currentSegment = 0;

void clearPath() {
    pathLength = 0;
}

void addSegment(float lengthCm, float curvature, float vmaxRpm) {
    if (pathLength >= MAX_SEGMENTS || lengthCm <= 0.01f) return;
    path[pathLength++] = { lengthCm, curvature, rpmToCms(vmaxRpm) };
}

// Diferencia deseada (derecha - izquierda) en cm segun lo recorrido.
// Equivale al angulo que ya deberia haber girado el AGV.
float desiredWheelDiffCm(float s) {
    float theta = 0.0f;

    if (s < 0.0f) s = 0.0f;

    for (int i = 0; i < pathLength; i++) {
        if (s >= segmentStart[i + 1]) {
            theta += path[i].length * path[i].curvature;
        } else {
            theta += (s - segmentStart[i]) * path[i].curvature;
            break;
        }
    }

    return theta * EFFECTIVE_TRACK_CM;
}

// Velocidad maxima permitida en la posicion s, considerando que
// debe poder frenar con aceleracion constante antes de cada curva y al final.
float speedLimitCms(float s) {
    const float accel = rpmToCms(ACCEL_RPM_S);
    const float vEnd  = rpmToCms(MIN_SPEED_RPM);

    float limit = path[currentSegment].vmax;

    for (int j = currentSegment + 1; j < pathLength; j++) {
        float d = fmaxf(segmentStart[j] - s, 0.0f);
        float v = sqrtf(path[j].vmax * path[j].vmax + 2.0f * accel * d);
        limit = fminf(limit, v);
    }

    float dEnd = fmaxf(pathTotalCm - s, 0.0f);
    limit = fminf(limit, sqrtf(vEnd * vEnd + 2.0f * accel * dEnd));

    return limit;
}

// ======================================================
// MOTION STATE
// ======================================================

int32_t baseLeft  = 0;     // cero de cada movimiento (cuentas crudas)
int32_t baseRight = 0;

int32_t previousLeft  = 0;
int32_t previousRight = 0;

float speedLeftRPM  = 0.0f;
float speedRightRPM = 0.0f;

float distanceLeftCm     = 0.0f;
float distanceRightCm    = 0.0f;
float traveledDistanceCm = 0.0f;

float commandedSpeedCms = 0.0f;
float headingIntegral   = 0.0f;

bool movementActive = false;

// ---------- Giro por encoders ----------
bool     turnActive  = false;
float    turnTargetL = 0.0f, turnTargetR = 0.0f;   // cm por rueda, con signo
bool     turnDoneL   = false, turnDoneR   = false;
uint32_t turnStartMs   = 0;
uint32_t turnTimeoutMs = 0;

// true si algun motor llego al 100% de duty en el paso anterior.
// En ese caso se baja la velocidad base para que el control de rumbo
// siempre tenga margen para corregir (si no, el AGV se curva sin parar).
bool motorSaturated = false;
uint32_t pathStartMs = 0;
uint32_t lastProgressMs = 0;
float lastSafeProgressCm = 0.0f;

bool  testMode = false;
float testDuty = 0.0f;

// ---------- Modo /cmd_vel ----------
bool     velocityMode = false;
float    cmdV = 0.0f;            // cm/s pedidos
float    cmdW = 0.0f;            // rad/s pedidos
uint32_t lastCmdMs = 0;
float    vRamp = 0.0f, wRamp = 0.0f;

enum HoldMode { HC_IDLE = 0, HC_HOLD = 1, HC_TURN = 2 };
int   hcMode   = HC_IDLE;
float hcYawRef = 0.0f;
float hcIh     = 0.0f;           // NO se reinicia entre tramos: aprende el sesgo del robot
float hcIr     = 0.0f;
float hcWEff   = 0.0f;

// ---------- Odometria (siempre activa) ----------
float odomX = 0.0f, odomY = 0.0f, odomYaw = 0.0f;   // cm, cm, rad
float odomV = 0.0f, odomW = 0.0f;                   // cm/s, rad/s
int32_t odomPrevL = 0, odomPrevR = 0;
bool    odomPrimed = false;
float   odomPrevImuYaw = 0.0f;
bool    odomPrevImuOk  = false;

uint32_t lastControlUs = 0;

// Depuracion
float dbgSetpointLeft  = 0.0f;
float dbgSetpointRight = 0.0f;
float dbgOutputLeft    = 0.0f;
float dbgOutputRight   = 0.0f;
float dbgSyncError     = 0.0f;
float dbgProgressCm    = 0.0f;

void clearDebugOutputs() {
    dbgSetpointLeft  = 0.0f;
    dbgSetpointRight = 0.0f;
    dbgOutputLeft    = 0.0f;
    dbgOutputRight   = 0.0f;
}

void resetMotion() {
    int32_t l, r;
    readEncoders(l, r);
    baseLeft  = l;           // en vez de borrar los contadores (rompe la odometria)
    baseRight = r;

    previousLeft  = 0;
    previousRight = 0;

    speedLeftRPM  = 0.0f;
    speedRightRPM = 0.0f;

    distanceLeftCm     = 0.0f;
    distanceRightCm    = 0.0f;
    traveledDistanceCm = 0.0f;

    commandedSpeedCms = 0.0f;
    headingIntegral   = 0.0f;

    pidLeft.reset();
    pidRight.reset();

    lastControlUs = micros();
}

void finishMovement() {
    stopMotors();
    movementActive    = false;
    turnActive        = false;
    commandedSpeedCms = 0.0f;
    headingIntegral   = 0.0f;
    motorSaturated    = false;

    velocityMode = false;
    vRamp = 0.0f;
    wRamp = 0.0f;
    hcMode = HC_IDLE;

    pidLeft.reset();
    pidRight.reset();
    clearDebugOutputs();
}

void startPath(int direction) {
    resetMotion();
    yawStart = g_yaw;
    pathStartMs = millis();
    lastProgressMs = pathStartMs;
    lastSafeProgressCm = 0.0f;

    segmentStart[0] = 0.0f;
    for (int i = 0; i < pathLength; i++) {
        segmentStart[i + 1] = segmentStart[i] + path[i].length;
    }

    pathTotalCm    = segmentStart[pathLength];
    pathDir        = (direction >= 0) ? 1 : -1;
    currentSegment = 0;

    if (pathLength == 0 || pathTotalCm <= POSITION_TOLERANCE_CM) {
        movementActive = false;
        return;
    }

    commandedSpeedCms = fminf(rpmToCms(START_SPEED_RPM), path[0].vmax);
    movementActive = true;
}

// ---------- Trayectorias ----------

void startStraight(float distanceCm) {
    clearPath();
    addSegment(fabsf(distanceCm), 0.0f, CRUISE_SPEED_RPM);
    startPath(distanceCm >= 0.0f ? 1 : -1);
}

void startCircle(float radiusCm) {
    float r = fabsf(radiusCm);
    if (r < 1.0f) return;

    float curvature = (radiusCm > 0.0f) ? 1.0f / r : -1.0f / r;

    clearPath();
    addSegment(TWO_PI * r, curvature, CORNER_SPEED_RPM);
    startPath(1);
}

void startSquare(float sideCm) {
    float side = fabsf(sideCm);

    // El radio no puede ser mayor que medio lado
    float radius = fminf(CORNER_RADIUS_CM, side / 2.0f);
    if (radius < 1.0f) return;

    float curvature = (sideCm > 0.0f) ? 1.0f / radius : -1.0f / radius;
    float straight  = side - 2.0f * radius;
    float arc       = HALF_PI * radius;

    clearPath();
    for (int i = 0; i < 4; i++) {
        addSegment(straight, 0.0f,      CRUISE_SPEED_RPM);
        addSegment(arc,      curvature, CORNER_SPEED_RPM);
    }

    startPath(SQUARE_REVERSE ? -1 : 1);
}

// ---------- Giro sobre su eje (solo encoders) ----------

// Giro relativo controlado por IMU

static float turnYawStart = 0.0f;
static float turnAngleDeg = 0.0f;
static float turnLastProgress = 0.0f;
static uint32_t turnProgressMs = 0;

const float TURN_IMU_KP = 1.2f;
const float TURN_IMU_TOL_DEG = 1.0f;
const float TURN_IMU_MIN_RPM = 12.0f;

void startTurn(float degrees) {

    resetMotion();

    if (!imuFresh() || !isfinite(degrees) ||
        fabsf(degrees) > 360.0f ||
        fabsf(degrees) < TURN_IMU_TOL_DEG) {
        finishMovement();
        return;
    }

    turnYawStart = g_yaw;
    turnAngleDeg = degrees;

    turnStartMs = millis();
    turnProgressMs = turnStartMs;
    turnLastProgress = 0.0f;

    turnTimeoutMs = 4000 +
        (uint32_t)(fabsf(degrees) * 60.0f);

    turnActive = true;
}

void turnStep(float dt) {

    uint32_t now = millis();
    uint32_t elapsedMs = now - turnStartMs;

    if (!imuFresh() || elapsedMs > turnTimeoutMs) {
        finishMovement();
        return;
    }

    float direction = turnAngleDeg > 0.0f ? 1.0f : -1.0f;

    float yawMoved =
        ((float)g_yaw - turnYawStart) * RAD_TO_DEG;

    float progress = direction * yawMoved;
    float remaining = fabsf(turnAngleDeg) - progress;

    if (!isfinite(progress) || progress < -5.0f) {
        finishMovement();
        return;
    }

    if (remaining <= TURN_IMU_TOL_DEG) {
        finishMovement();
        return;
    }

    if (progress >= turnLastProgress + 0.5f) {
        turnLastProgress = progress;
        turnProgressMs = now;
    }

    if ((uint32_t)(now - turnProgressMs) > 2000) {
        finishMovement();
        return;
    }

    float rpm = constrain(
        TURN_IMU_KP * remaining,
        TURN_IMU_MIN_RPM,
        TURN_RPM
    );

    rpm = fminf(
        rpm,
        TURN_IMU_MIN_RPM +
        TURN_ACCEL_RPM_S * elapsedMs / 1000.0f
    );

    float spL = -direction * rpm;
    float spR =  direction * rpm;

    float outL = pidLeft.calculate(
        spL, speedLeftRPM, dt
    );

    float outR = pidRight.calculate(
        spR, speedRightRPM, dt
    );

    setLeftMotor(outL);
    setRightMotor(outR);

    dbgSetpointLeft  = spL;
    dbgSetpointRight = spR;
    dbgOutputLeft    = outL;
    dbgOutputRight   = outR;
    dbgSyncError     = remaining;
}

// ======================================================
// ODOMETRIA: posicion por encoders, orientacion por giroscopio
// (si el IMU falla, la orientacion sale de los encoders)
// ======================================================

void updateOdometry(int32_t rawL, int32_t rawR, float dt) {
    if (!odomPrimed) {
        odomPrevL = rawL;
        odomPrevR = rawR;
        odomPrimed = true;
        return;
    }

    float dl = (rawL - odomPrevL) * ENCODER_SIGN_LEFT  / PULSES_PER_CM * WHEEL_SCALE_LEFT;
    float dr = (rawR - odomPrevR) * ENCODER_SIGN_RIGHT / PULSES_PER_CM * WHEEL_SCALE_RIGHT;
    odomPrevL = rawL;
    odomPrevR = rawR;

    float d = 0.5f * (dl + dr);

    bool  imuOk   = imuFresh();
    float yawNow  = g_yaw;
    float dYaw;
    if (imuOk && odomPrevImuOk) dYaw = yawNow - odomPrevImuYaw;
    else                        dYaw = (dr - dl) / EFFECTIVE_TRACK_CM;
    odomPrevImuYaw = yawNow;
    odomPrevImuOk  = imuOk;

    float yawMid = odomYaw + 0.5f * dYaw;
    odomX += d * cosf(yawMid);
    odomY += d * sinf(yawMid);
    odomYaw = wrapPi(odomYaw + dYaw);

    odomV += 0.3f * (d / dt - odomV);
    odomW += 0.3f * ((imuOk ? (float)g_gz : dYaw / dt) - odomW);
}

// ======================================================
// MODO VELOCIDAD (/cmd_vel)
// ======================================================

void velocityStep(float dt) {

    bool  fresh = (uint32_t)(millis() - lastCmdMs) < CMD_TIMEOUT_MS;
    float cv = fresh ? cmdV : 0.0f;
    float cw = fresh ? cmdW : 0.0f;

    vRamp = rampTo(vRamp, cv, CMD_ACC_LIN, CMD_ACC_DEC, dt);
    wRamp = rampTo(wRamp, cw, CMD_ACC_ANG, CMD_ACC_ANG, dt);

    // ---------- Correccion con giroscopio ----------
    float wEff = wRamp;

    if (imuFresh()) {
        float yaw = g_yaw;
        float gz  = g_gz;

        bool moving  = fabsf(vRamp) > V_MOVING_THRESH;
        bool turning = fabsf(wRamp) >= W_STRAIGHT_THRESH;

        if (!moving && !turning) {
            hcMode = HC_IDLE;
        } else if (turning) {
            // Giro: PI sobre la velocidad angular medida (compensa el patinaje)
            if (hcMode != HC_TURN) { hcIr = 0.0f; hcMode = HC_TURN; }
            float e = wRamp - gz;
            hcIr = constrain(hcIr + e * dt, -VEL_IMAX_RATE / VEL_KI_RATE, VEL_IMAX_RATE / VEL_KI_RATE);
            wEff = constrain(wRamp + VEL_KP_RATE * e + VEL_KI_RATE * hcIr,
                             -CMD_MAX_ANG_RADS, CMD_MAX_ANG_RADS);
        } else {
            // Recta: mantiene el yaw que tenia al empezar
            if (hcMode != HC_HOLD) { hcYawRef = yaw; hcMode = HC_HOLD; }
            float e = wrapPi(hcYawRef - yaw);
            hcIh = constrain(hcIh + e * dt, -VEL_IMAX_HOLD / VEL_KI_HOLD, VEL_IMAX_HOLD / VEL_KI_HOLD);
            wEff = constrain(VEL_KP_HOLD * e + VEL_KI_HOLD * hcIh,
                             -CMD_MAX_ANG_RADS, CMD_MAX_ANG_RADS);
        }
    } else {
        hcMode = HC_IDLE;        // sin IMU: lazo abierto en w
    }
    hcWEff = wEff;

    // ---------- Cinematica diferencial ----------
    float vL = vRamp - wEff * EFFECTIVE_TRACK_CM * 0.5f;   // cm/s
    float vR = vRamp + wEff * EFFECTIVE_TRACK_CM * 0.5f;

    float tgtL = constrain(cmsToRpm(vL), -VEL_MAX_RPM, VEL_MAX_RPM);
    float tgtR = constrain(cmsToRpm(vR), -VEL_MAX_RPM, VEL_MAX_RPM);

    // ---------- PID de velocidad ----------
    float outL = 0.0f, outR = 0.0f;

    if (fabsf(tgtL) < MIN_RPM_STOP) { pidLeft.reset();  tgtL = 0.0f; }
    else outL = pidLeft.calculate(tgtL, speedLeftRPM, dt);

    if (fabsf(tgtR) < MIN_RPM_STOP) { pidRight.reset(); tgtR = 0.0f; }
    else outR = pidRight.calculate(tgtR, speedRightRPM, dt);

    setLeftMotor(outL);
    setRightMotor(outR);

    dbgSetpointLeft  = tgtL;
    dbgSetpointRight = tgtR;
    dbgOutputLeft    = outL;
    dbgOutputRight   = outR;
    dbgSyncError     = hcMode == HC_HOLD ? wrapPi(hcYawRef - g_yaw) : 0.0f;
    dbgProgressCm    = traveledDistanceCm;
}

// ======================================================
// CONTROL STEP (100 Hz)
// ======================================================

void controlStep(float dt) {

    // ---------- Odometria ----------
    int32_t rawLeft, rawRight;
    readEncoders(rawLeft, rawRight);

    updateOdometry(rawLeft, rawRight, dt);   // usa las cuentas crudas, siempre activa

    int32_t normalizedLeft  = (rawLeft  - baseLeft)  * ENCODER_SIGN_LEFT;
    int32_t normalizedRight = (rawRight - baseRight) * ENCODER_SIGN_RIGHT;

    int32_t deltaLeft  = normalizedLeft  - previousLeft;
    int32_t deltaRight = normalizedRight - previousRight;

    previousLeft  = normalizedLeft;
    previousRight = normalizedRight;

    float rawRpmLeft  = deltaLeft  * 60.0f / (PULSES_PER_REV * dt);
    float rawRpmRight = deltaRight * 60.0f / (PULSES_PER_REV * dt);

    speedLeftRPM  += SPEED_FILTER_ALPHA * (rawRpmLeft  - speedLeftRPM);
    speedRightRPM += SPEED_FILTER_ALPHA * (rawRpmRight - speedRightRPM);

    distanceLeftCm  = normalizedLeft  / PULSES_PER_CM * WHEEL_SCALE_LEFT;
    distanceRightCm = normalizedRight / PULSES_PER_CM * WHEEL_SCALE_RIGHT;

    traveledDistanceCm = (distanceLeftCm + distanceRightCm) / 2.0f;

    // Robot quieto (motores apagados y ruedas paradas): la tarea del IMU
    // aprovecha para seguir el bias del giroscopio
    g_robotStill = (fabsf(dbgOutputLeft)  < 0.5f && fabsf(dbgOutputRight) < 0.5f &&
                    fabsf(speedLeftRPM)   < 2.0f && fabsf(speedRightRPM)  < 2.0f);

    // ---------- Modo prueba (lazo abierto) ----------
    if (testMode) {
        dbgSetpointLeft  = 0.0f;
        dbgSetpointRight = 0.0f;
        dbgOutputLeft    = testDuty;
        dbgOutputRight   = testDuty;
        dbgSyncError     = distanceLeftCm - distanceRightCm;

        setLeftMotor(testDuty);
        setRightMotor(testDuty);
        return;
    }

    // ---------- Giro por encoders ----------
    if (turnActive) {
        turnStep(dt);
        return;
    }

    // ---------- Modo /cmd_vel ----------
    if (velocityMode) {
        velocityStep(dt);
        return;
    }

    if (!movementActive) {
        stopMotors();
        clearDebugOutputs();
        return;
    }

    // ---------- Todo en el marco "hacia donde va el AGV" ----------
    // (en reversa se invierten mediciones y salidas)
    float dL = pathDir * distanceLeftCm;
    float dR = pathDir * distanceRightCm;

    float vLmeas = rpmToCms(pathDir * speedLeftRPM  * WHEEL_SCALE_LEFT);
    float vRmeas = rpmToCms(pathDir * speedRightRPM * WHEEL_SCALE_RIGHT);

    float s = (dL + dR) / 2.0f;   // avance sobre la trayectoria
    dbgProgressCm = s;

    // V6: proteccion contra falta de avance
    uint32_t safetyNow = millis();

    if (s >= lastSafeProgressCm + 0.5f) {
        lastSafeProgressCm = s;
        lastProgressMs = safetyNow;
    }

    if ((uint32_t)(safetyNow - lastProgressMs) > 2000 ||
        (uint32_t)(safetyNow - pathStartMs) > 60000) {
        finishMovement();
        return;
    }

    // ---------- Fin de la trayectoria ----------
    if (s >= pathTotalCm - POSITION_TOLERANCE_CM) {
        finishMovement();
        return;
    }

    // ---------- Tramo actual ----------
    while (currentSegment < pathLength - 1 && s >= segmentStart[currentSegment + 1]) {
        currentSegment++;
    }

    float k = path[currentSegment].curvature;

    // ---------- Perfil de velocidad (aceleracion constante) ----------
    float accel = rpmToCms(ACCEL_RPM_S);
    float vMin  = rpmToCms(MIN_SPEED_RPM);

    float v;

    if (motorSaturated) {
        // Un motor ya no da mas: bajar la velocidad base para recuperar
        // margen de correccion en lugar de seguir acelerando
        v = commandedSpeedCms - accel * dt;
    } else {
        v = commandedSpeedCms + accel * dt;      // acelera
    }

    v = fminf(v, speedLimitCms(s));              // frena antes de curvas / final
    v = fmaxf(v, vMin);                          // nunca debajo del minimo

    commandedSpeedCms = v;

    // ---------- Velocidad de cada rueda segun la curva ----------
    float vLff = v * (1.0f - k * EFFECTIVE_TRACK_CM / 2.0f);
    float vRff = v * (1.0f + k * EFFECTIVE_TRACK_CM / 2.0f);

    // ---------- Correccion de rumbo ----------
    // Con IMU: error de rumbo medido por el giroscopio, convertido a cm de
    // diferencia entre ruedas (para conservar las ganancias en cm).
    // Sin IMU: el error original por encoders.
    float syncError;
    if (imuFresh()) {
        float yawTravel = pathDir * ((float)g_yaw - yawStart);       // rumbo en el marco de viaje
        float thetaDes  = desiredWheelDiffCm(s) / EFFECTIVE_TRACK_CM; // rad (0 en rectas)
        syncError = (thetaDes - yawTravel) * EFFECTIVE_TRACK_CM;
    } else {
        syncError = (dL - dR) + desiredWheelDiffCm(s);
    }
    float syncRate  = (vLmeas - vRmeas) + k * EFFECTIVE_TRACK_CM * v;

    dbgSyncError = syncError;

    headingIntegral += syncError * dt;
    headingIntegral = constrain(headingIntegral, -MAX_HEADING_INTEGRAL, MAX_HEADING_INTEGRAL);

    float correction = KP_HEADING * syncError
                     + KI_HEADING * headingIntegral
                     + KD_HEADING * syncRate;

    correction = constrain(correction, -MAX_HEADING_CORRECTION_RPM, MAX_HEADING_CORRECTION_RPM);

    float setpointLeft  = pathDir * (cmsToRpm(vLff) - correction);
    float setpointRight = pathDir * (cmsToRpm(vRff) + correction);

    float maxRpm = CRUISE_SPEED_RPM * 1.3f;
    setpointLeft  = constrain(setpointLeft,  -maxRpm, maxRpm);
    setpointRight = constrain(setpointRight, -maxRpm, maxRpm);

    // ---------- PID de velocidad ----------
    float outputLeft  = pidLeft.calculate(setpointLeft,  speedLeftRPM,  dt);
    float outputRight = pidRight.calculate(setpointRight, speedRightRPM, dt);

    setLeftMotor(outputLeft);
    setRightMotor(outputRight);

    motorSaturated = (fabsf(outputLeft) >= 99.0f) || (fabsf(outputRight) >= 99.0f);

    dbgSetpointLeft  = setpointLeft;
    dbgSetpointRight = setpointRight;
    dbgOutputLeft    = outputLeft;
    dbgOutputRight   = outputRight;
}

// ======================================================
// COMMANDS
// ======================================================

enum CommandType {
    CMD_NONE,
    CMD_DISTANCE,
    CMD_TURN,
    CMD_SQUARE
};

CommandType pendingCommand = CMD_NONE;
float       pendingValue   = 0.0f;

// ======================================================
// MICRO-ROS VARIABLES
// ======================================================

rcl_allocator_t allocator;
rclc_support_t  support;
rcl_node_t      node;

rcl_subscription_t distanceSubscriber;
rcl_subscription_t turnSubscriber;
rcl_subscription_t squareSubscriber;
rcl_subscription_t testSubscriber;
rcl_subscription_t cmdVelSubscriber;

rcl_publisher_t distancePublisher;
rcl_publisher_t debugPublisher;
rcl_publisher_t odomPublisher;

rclc_executor_t executor;

std_msgs__msg__Float32 distanceMessage;
std_msgs__msg__Float32 turnMessage;
std_msgs__msg__Float32 squareMessage;
std_msgs__msg__Float32 testMessage;
std_msgs__msg__Float32 traveledMessage;

geometry_msgs__msg__Twist cmdVelMessage;
nav_msgs__msg__Odometry   odomMessage;

// Los strings del mensaje usan buffers estaticos (micro-ROS no reserva memoria dinamica)
static char odomFrameId[]  = "odom";
static char odomChildId[]  = "base_link";

const size_t DEBUG_SIZE = 16;
std_msgs__msg__Float32MultiArray debugMessage;
float debugBuffer[DEBUG_SIZE];

enum AgentState {
    WAITING_AGENT,
    AGENT_AVAILABLE,
    AGENT_CONNECTED,
    AGENT_DISCONNECTED
};

AgentState agentState = WAITING_AGENT;

// ======================================================
// MICRO-ROS CALLBACKS
// ======================================================

void queueCommand(CommandType type, float value) {
    testMode       = false;
    pendingCommand = type;
    pendingValue   = value;
}

void distanceCallback(const void *msgIn) {
    const std_msgs__msg__Float32 *msg = (const std_msgs__msg__Float32 *)msgIn;
    if (!isfinite(msg->data) || fabsf(msg->data) > 500.0f) return;
    queueCommand(CMD_DISTANCE, msg->data);
}

void turnCallback(const void *msgIn) {
    const std_msgs__msg__Float32 *msg = (const std_msgs__msg__Float32 *)msgIn;
    if (!isfinite(msg->data) || fabsf(msg->data) > 360.0f) return;
    queueCommand(CMD_TURN, msg->data);
}

void squareCallback(const void *msgIn) {
    const std_msgs__msg__Float32 *msg = (const std_msgs__msg__Float32 *)msgIn;
    if (!isfinite(msg->data) || fabsf(msg->data) > 500.0f) return;
    queueCommand(CMD_SQUARE, msg->data);
}

void testCallback(const void *msgIn) {
    const std_msgs__msg__Float32 *msg = (const std_msgs__msg__Float32 *)msgIn;
    if (!isfinite(msg->data)) return;

    finishMovement();

    testDuty = constrain(msg->data, -100.0f, 100.0f);
    testMode = fabsf(testDuty) > 0.5f;
}

void cmdVelCallback(const void *msgIn) {
    const geometry_msgs__msg__Twist *msg = (const geometry_msgs__msg__Twist *)msgIn;

    float v = (float)msg->linear.x * 100.0f;     // m/s -> cm/s
    float w = (float)msg->angular.z;             // rad/s
    if (!isfinite(v) || !isfinite(w)) return;

    bool nonzero = fabsf(v) > 0.1f || fabsf(w) > 0.01f;

    // Una trayectoria o prueba en curso solo se cancela con un cmd_vel distinto de cero
    // (asi un flujo de ceros, p. ej. de Nav2 en reposo, no la interrumpe)
    if (movementActive || turnActive || testMode || pendingCommand != CMD_NONE) {
        if (!nonzero) return;
        testMode = false;
        pendingCommand = CMD_NONE;
        finishMovement();
    }

    cmdV = constrain(v, -CMD_MAX_LIN_CMS, CMD_MAX_LIN_CMS);
    cmdW = constrain(w, -CMD_MAX_ANG_RADS, CMD_MAX_ANG_RADS);
    lastCmdMs = millis();

    if (!velocityMode) {
        velocityMode = true;
        vRamp = 0.0f;
        wRamp = 0.0f;
        hcMode = HC_IDLE;
        pidLeft.reset();
        pidRight.reset();
    }
}

// ======================================================
// ODOM PUBLISHER
// ======================================================

void publishOdom() {
    // Marca de tiempo: hora del agente si ya se sincronizo, si no, tiempo local
    int64_t ns = rmw_uros_epoch_synchronized() ? rmw_uros_epoch_nanos()
                                                : (int64_t)millis() * 1000000LL;
    odomMessage.header.stamp.sec     = (int32_t)(ns / 1000000000LL);
    odomMessage.header.stamp.nanosec = (uint32_t)(ns % 1000000000LL);

    odomMessage.pose.pose.position.x = odomX / 100.0f;      // cm -> m
    odomMessage.pose.pose.position.y = odomY / 100.0f;
    odomMessage.pose.pose.position.z = 0.0;
    odomMessage.pose.pose.orientation.x = 0.0;
    odomMessage.pose.pose.orientation.y = 0.0;
    odomMessage.pose.pose.orientation.z = sinf(odomYaw * 0.5f);
    odomMessage.pose.pose.orientation.w = cosf(odomYaw * 0.5f);

    odomMessage.twist.twist.linear.x  = odomV / 100.0f;     // cm/s -> m/s
    odomMessage.twist.twist.linear.y  = 0.0;
    odomMessage.twist.twist.angular.z = odomW;

    (void)rcl_publish(&odomPublisher, &odomMessage, NULL);
}

// ======================================================
// MICRO-ROS ENTITIES
// ======================================================

bool initFloat32Subscription(rcl_subscription_t *sub, const char *topic) {
    return rclc_subscription_init_default(
               sub,
               &node,
               ROSIDL_GET_MSG_TYPE_SUPPORT(std_msgs, msg, Float32),
               topic) == RCL_RET_OK;
}

bool createEntities() {

    allocator = rcl_get_default_allocator();

    rcl_init_options_t initOptions = rcl_get_zero_initialized_init_options();

    if (rcl_init_options_init(&initOptions, allocator) != RCL_RET_OK) {
        return false;
    }

    if (rcl_init_options_set_domain_id(&initOptions, ROS_DOMAIN_ID) != RCL_RET_OK) {
        rcl_init_options_fini(&initOptions);
        return false;
    }

    if (rclc_support_init_with_options(&support, 0, NULL, &initOptions, &allocator) != RCL_RET_OK) {
        rcl_init_options_fini(&initOptions);
        return false;
    }

    rcl_init_options_fini(&initOptions);

    if (rclc_node_init_default(&node, "agv_esp32", "", &support) != RCL_RET_OK) {
        return false;
    }

    if (!initFloat32Subscription(&distanceSubscriber, "/agv/distance_cm")) return false;
    if (!initFloat32Subscription(&turnSubscriber,     "/agv/turn_deg"))    return false;
    if (!initFloat32Subscription(&squareSubscriber,   "/agv/square_cm"))   return false;
    if (!initFloat32Subscription(&testSubscriber,     "/agv/test_duty"))   return false;

    if (rclc_subscription_init_default(
            &cmdVelSubscriber,
            &node,
            ROSIDL_GET_MSG_TYPE_SUPPORT(geometry_msgs, msg, Twist),
            "/cmd_vel") != RCL_RET_OK) {
        return false;
    }

    if (rclc_publisher_init_default(
            &distancePublisher,
            &node,
            ROSIDL_GET_MSG_TYPE_SUPPORT(std_msgs, msg, Float32),
            "/agv/distance_travelled_cm") != RCL_RET_OK) {
        return false;
    }

    if (rclc_publisher_init_default(
            &debugPublisher,
            &node,
            ROSIDL_GET_MSG_TYPE_SUPPORT(std_msgs, msg, Float32MultiArray),
            "/agv/debug") != RCL_RET_OK) {
        return false;
    }

    // Reliable (default): permite fragmentar el mensaje Odometry (> MTU del serial)
    if (rclc_publisher_init_default(
            &odomPublisher,
            &node,
            ROSIDL_GET_MSG_TYPE_SUPPORT(nav_msgs, msg, Odometry),
            "/odom") != RCL_RET_OK) {
        return false;
    }

    debugMessage.data.data     = debugBuffer;
    debugMessage.data.size     = DEBUG_SIZE;
    debugMessage.data.capacity = DEBUG_SIZE;

    // Mensaje Odometry: strings sobre buffers estaticos + covarianzas
    odomMessage.header.frame_id.data     = odomFrameId;
    odomMessage.header.frame_id.size     = strlen(odomFrameId);
    odomMessage.header.frame_id.capacity = sizeof(odomFrameId);
    odomMessage.child_frame_id.data      = odomChildId;
    odomMessage.child_frame_id.size      = strlen(odomChildId);
    odomMessage.child_frame_id.capacity  = sizeof(odomChildId);
    for (int i = 0; i < 36; i++) {
        odomMessage.pose.covariance[i]  = 0.0;
        odomMessage.twist.covariance[i] = 0.0;
    }
    odomMessage.pose.covariance[0]   = 0.01;   // x
    odomMessage.pose.covariance[7]   = 0.01;   // y
    odomMessage.pose.covariance[35]  = 0.02;   // yaw
    odomMessage.twist.covariance[0]  = 0.01;   // vx
    odomMessage.twist.covariance[35] = 0.02;   // wz

    executor = rclc_executor_get_zero_initialized_executor();

    if (rclc_executor_init(&executor, &support.context, 5, &allocator) != RCL_RET_OK) {
        return false;
    }

    if (rclc_executor_add_subscription(&executor, &distanceSubscriber, &distanceMessage,
            &distanceCallback, ON_NEW_DATA) != RCL_RET_OK) return false;

    if (rclc_executor_add_subscription(&executor, &turnSubscriber, &turnMessage,
            &turnCallback, ON_NEW_DATA) != RCL_RET_OK) return false;

    if (rclc_executor_add_subscription(&executor, &squareSubscriber, &squareMessage,
            &squareCallback, ON_NEW_DATA) != RCL_RET_OK) return false;

    if (rclc_executor_add_subscription(&executor, &testSubscriber, &testMessage,
            &testCallback, ON_NEW_DATA) != RCL_RET_OK) return false;

    if (rclc_executor_add_subscription(&executor, &cmdVelSubscriber, &cmdVelMessage,
            &cmdVelCallback, ON_NEW_DATA) != RCL_RET_OK) return false;

    return true;
}

void destroyEntities() {

    rmw_context_t *rmwContext = rcl_context_get_rmw_context(&support.context);
    (void)rmw_uros_set_context_entity_destroy_session_timeout(rmwContext, 0);

    (void)rcl_publisher_fini(&odomPublisher, &node);
    (void)rcl_publisher_fini(&debugPublisher, &node);
    (void)rcl_publisher_fini(&distancePublisher, &node);
    (void)rcl_subscription_fini(&cmdVelSubscriber, &node);
    (void)rcl_subscription_fini(&testSubscriber, &node);
    (void)rcl_subscription_fini(&squareSubscriber, &node);
    (void)rcl_subscription_fini(&turnSubscriber, &node);
    (void)rcl_subscription_fini(&distanceSubscriber, &node);
    (void)rclc_executor_fini(&executor);
    (void)rcl_node_fini(&node);
    (void)rclc_support_fini(&support);
}

// ======================================================
// SETUP
// ======================================================

void setup() {

    Serial.begin(UROS_BAUD);
    set_microros_serial_transports(Serial);

    delay(2000);

    pinMode(L_RPWM, OUTPUT);
    pinMode(L_LPWM, OUTPUT);
    pinMode(R_RPWM, OUTPUT);
    pinMode(R_LPWM, OUTPUT);

    analogWriteResolution(8);
    analogWriteFrequency(20000);

    stopMotors();

    pinMode(L_ENC_A, INPUT_PULLUP);
    pinMode(L_ENC_B, INPUT_PULLUP);
    pinMode(R_ENC_A, INPUT_PULLUP);
    pinMode(R_ENC_B, INPUT_PULLUP);

    lastStateLeft  = (digitalRead(L_ENC_A) << 1) | digitalRead(L_ENC_B);
    lastStateRight = (digitalRead(R_ENC_A) << 1) | digitalRead(R_ENC_B);

    attachInterrupt(digitalPinToInterrupt(L_ENC_A), leftEncoderISR,  CHANGE);
    attachInterrupt(digitalPinToInterrupt(L_ENC_B), leftEncoderISR,  CHANGE);
    attachInterrupt(digitalPinToInterrupt(R_ENC_A), rightEncoderISR, CHANGE);
    attachInterrupt(digitalPinToInterrupt(R_ENC_B), rightEncoderISR, CHANGE);

    lastControlUs = micros();

    // IMU en el nucleo 0 (loop() y micro-ROS corren en el nucleo 1).
    // Mantener el robot QUIETO ~1 s al encender: la tarea calibra el bias.
    xTaskCreatePinnedToCore(imuTask, "imu", 4096, NULL, 2, NULL, 0);
}

// ======================================================
// MAIN LOOP
// ======================================================

void loop() {

    // ---------- Conexion con el micro-ROS agent ----------
    static uint32_t lastPingMs = 0;
    uint32_t nowMs = millis();

    switch (agentState) {

        case WAITING_AGENT:
            if (nowMs - lastPingMs >= 500) {
                lastPingMs = nowMs;
                if (rmw_uros_ping_agent(100, 1) == RMW_RET_OK) {
                    agentState = AGENT_AVAILABLE;
                }
            }
            break;

        case AGENT_AVAILABLE:
            if (createEntities()) {
                (void)rmw_uros_sync_session(200);   // hora del agente para el header de /odom
                agentState = AGENT_CONNECTED;
            } else {
                destroyEntities();
                agentState = WAITING_AGENT;
            }
            break;

        case AGENT_CONNECTED:
            if (nowMs - lastPingMs >= AGENT_PING_PERIOD_MS) {
                lastPingMs = nowMs;
                if (rmw_uros_ping_agent(100, 1) != RMW_RET_OK) {
                    agentState = AGENT_DISCONNECTED;
                    break;
                }
            }
            rclc_executor_spin_some(&executor, RCL_MS_TO_NS(1));
            break;

        case AGENT_DISCONNECTED:
            pendingCommand = CMD_NONE;
            pendingValue = 0.0f;
            testMode = false;
            finishMovement();
            destroyEntities();
            agentState = WAITING_AGENT;
            break;
    }

    // ---------- Ejecutar comando pendiente ----------
    if (pendingCommand != CMD_NONE) {

        CommandType command = pendingCommand;
        float value = pendingValue;
        pendingCommand = CMD_NONE;

        finishMovement();   // cualquier comando nuevo cancela el anterior (tambien /cmd_vel)

        if (fabsf(value) > POSITION_TOLERANCE_CM) {
            switch (command) {
                case CMD_DISTANCE: startStraight(value); break;
                case CMD_TURN:     startTurn(value);     break;
                case CMD_SQUARE:   startSquare(value);   break;
                default: break;
            }
        }
    }

    // ---------- Control a periodo fijo ----------
    uint32_t nowUs = micros();

    if (nowUs - lastControlUs >= CONTROL_PERIOD_US) {
        float dt = (nowUs - lastControlUs) * 1e-6f;
        lastControlUs = nowUs;

        if (dt > 0.05f) dt = CONTROL_PERIOD_US * 1e-6f;

        controlStep(dt);
    }

    if (agentState != AGENT_CONNECTED) {
        return;
    }

    // ---------- Publicar distancia cada 100 ms ----------
    static uint32_t lastPublishTime = 0;

    if (millis() - lastPublishTime >= PUBLISH_PERIOD_MS) {
        lastPublishTime = millis();
        traveledMessage.data = traveledDistanceCm;
        (void)rcl_publish(&distancePublisher, &traveledMessage, NULL);
    }

    // ---------- Publicar /odom ----------
    static uint32_t lastOdomTime = 0;

    if (millis() - lastOdomTime >= ODOM_PERIOD_MS) {
        lastOdomTime = millis();
        publishOdom();
    }

    // ---------- Publicar depuracion cada 20 ms ----------
    // Columnas: t, sp_izq, rpm_izq, out_izq, sp_der, rpm_der, out_der,
    //           error_rumbo, avance_trayectoria, largo_total, vel_cmd_rpm, tramo,
    //           yaw_imu (rad), gz_imu (rad/s), dir_i2c_imu, imu_ok
    static uint32_t lastDebugTime = 0;

    if (millis() - lastDebugTime >= DEBUG_PERIOD_MS) {
        lastDebugTime = millis();

        debugBuffer[0]  = millis() / 1000.0f;
        debugBuffer[1]  = dbgSetpointLeft;
        debugBuffer[2]  = speedLeftRPM;
        debugBuffer[3]  = dbgOutputLeft;
        debugBuffer[4]  = dbgSetpointRight;
        debugBuffer[5]  = speedRightRPM;
        debugBuffer[6]  = dbgOutputRight;
        debugBuffer[7]  = dbgSyncError;
        debugBuffer[8]  = dbgProgressCm;
        debugBuffer[9]  = pathTotalCm;
        debugBuffer[10] = cmsToRpm(commandedSpeedCms);
        debugBuffer[11] = movementActive ? (float)currentSegment : -1.0f;
        debugBuffer[12] = g_yaw;
        debugBuffer[13] = g_gz;
        debugBuffer[14] = (float)g_dbgAddr;      // diagnostico IMU: 104/105 = detectado, 0 = no responde
        debugBuffer[15] = g_imuOk ? 1.0f : 0.0f; // 1 = IMU inicializado y leyendo

        (void)rcl_publish(&debugPublisher, &debugMessage, NULL);
    }
}
