#pragma once
// ============================================================
//  Nucleo de control del AGV. NO depende de ESP-IDF ni de micro-ROS:
//  se compila igual en la ESP32 y en tu PC (tests/sim_test.py lo usa).
//
//  Entra: angulos/velocidades crudos de los encoders, giroscopio, comando /cmd_vel
//  Sale : duty de cada motor, odometria, datos de depuracion
// ============================================================
#include <math.h>
#include <stdint.h>
#include "config.h"

namespace agv {

constexpr float PI_F = 3.14159265358979f;

inline float clampf(float x, float lo, float hi) { return x < lo ? lo : (x > hi ? hi : x); }
inline float wrap_pi(float a) {
    a = fmodf(a + PI_F, 2.0f * PI_F);
    if (a < 0) a += 2.0f * PI_F;
    return a - PI_F;
}

// Limita la tasa de cambio (rampa). Acelerar y frenar pueden tener limites distintos.
inline float ramp(float cur, float target, float acc_up, float acc_dn, float dt) {
    const bool speeding_up = (fabsf(target) >= fabsf(cur)) && (target * cur >= 0.0f);
    const float step = (speeding_up ? acc_up : acc_dn) * dt;
    return cur + clampf(target - cur, -step, step);
}

// PID de rueda: error en RPM -> % de duty.  Con anti-windup (la integral no crece si la salida satura).
struct WheelPid {
    float i = 0.0f, prev_err = 0.0f;
    bool primed = false;
    void reset() { i = 0.0f; prev_err = 0.0f; primed = false; }
    float step(float target_rpm, float meas_rpm, float dt) {
        const float err = target_rpm - meas_rpm;
        const float d = primed ? KD_WHEEL * (err - prev_err) / dt : 0.0f;
        primed = true;
        prev_err = err;
        const float i_prev = i;
        i += err * dt;
        if (KI_WHEEL > 0.0f) i = clampf(i, -PID_I_LIMIT / KI_WHEEL, PID_I_LIMIT / KI_WHEEL);
        float u = KP_WHEEL * err + KI_WHEEL * i + d + KFF_WHEEL * target_rpm;
        if (u > 100.0f || u < -100.0f) {
            u = clampf(u, -100.0f, 100.0f);
            if ((err > 0.0f) == (u > 0.0f)) i = i_prev;   // saturado y el error empuja mas: no integrar
        }
        return u;
    }
};

// Controlador de rumbo con giroscopio.
//  HOLD: va recto -> mantiene el yaw que tenia al empezar (PI). Tu desvio a la izquierda lo corrige aqui.
//        El termino integral NO se reinicia entre tramos: aprende el sesgo del robot y lo conserva.
//  TURN: gira -> PI sobre la velocidad angular medida (compensa el patinaje de las orugas).
struct HeadingCtl {
    enum Mode { IDLE = 0, HOLD = 1, TURN = 2 };
    int mode = IDLE;
    float yaw_ref = 0.0f, i_h = 0.0f, i_r = 0.0f;

    float update(float v, float w, float yaw, float gz, float dt) {
        const bool moving = fabsf(v) > V_MOVING_THRESH;
        const bool turning = fabsf(w) >= W_STRAIGHT_THRESH;
        if (!moving && !turning) { mode = IDLE; return w; }
        if (turning) {
            if (mode != TURN) { i_r = 0.0f; mode = TURN; }
            const float e = w - gz;
            i_r = clampf(i_r + e * dt, -I_MAX_RATE / KI_RATE, I_MAX_RATE / KI_RATE);
            return clampf(w + KP_RATE * e + KI_RATE * i_r, -MAX_ANG, MAX_ANG);
        }
        if (mode != HOLD) { yaw_ref = yaw; mode = HOLD; }
        const float e = wrap_pi(yaw_ref - yaw);
        i_h = clampf(i_h + e * dt, -I_MAX_HEADING / KI_HEADING, I_MAX_HEADING / KI_HEADING);
        return clampf(KP_HEADING * e + KI_HEADING * i_h, -MAX_ANG, MAX_ANG);
    }
};

struct Inputs {
    float angle_l_deg, angle_r_deg;   // getAngle() crudo de cada encoder
    float speed_l_dps, speed_r_dps;   // getSpeed() crudo (grados/s, con el signo de tu encoder)
    float gz_raw;                     // rad/s antihorario-positivo, con signo y escala ya aplicados, SIN quitar bias
    int32_t gz_valid;                 // 0 si la IMU no respondio
    float cmd_v, cmd_w;               // ultimo /cmd_vel
    int32_t cmd_fresh;                // 1 si el comando es reciente (si no, se frena)
    float dt;                         // s desde el ciclo anterior
};

struct Outputs {
    float duty_l, duty_r;             // argumento para motor[i].setDuty()
    int32_t stop_l, stop_r;           // 1 => llamar motor[i].setDigitalDuty(0) (apagado real)
    float x, y, yaw, v, w;            // odometria (m, m, rad, m/s, rad/s)
    float tgt_l_rpm, tgt_r_rpm, rpm_l, rpm_r;
    float w_eff, gyro_bias;
    int32_t mode;
};

class Controller {
public:
    void setGyroBias(float b) { gyro_bias_ = b; }

    void step(const Inputs& in, Outputs& o) {
        const float dt = clampf(in.dt, 0.001f, 0.05f);

        // 1) Encoders: distancia recorrida por rueda (positiva = avanzar) y RPM filtrada
        if (!primed_) { prev_al_ = in.angle_l_deg; prev_ar_ = in.angle_r_deg; primed_ = true; }
        const float dist_l = FWD_SIGN * (in.angle_l_deg - prev_al_) * (PI_F / 180.0f) * WHEEL_RADIUS_M;
        const float dist_r = FWD_SIGN * (in.angle_r_deg - prev_ar_) * (PI_F / 180.0f) * WHEEL_RADIUS_M;
        prev_al_ = in.angle_l_deg; prev_ar_ = in.angle_r_deg;
        const float sl = isfinite(in.speed_l_dps) ? in.speed_l_dps : 0.0f;
        const float sr = isfinite(in.speed_r_dps) ? in.speed_r_dps : 0.0f;
        rpm_l_ += RPM_LPF_ALPHA * (FWD_SIGN * sl / 6.0f - rpm_l_);   // deg/s / 6 = RPM (igual que tu codigo)
        rpm_r_ += RPM_LPF_ALPHA * (FWD_SIGN * sr / 6.0f - rpm_r_);

        // 2) Comando con rampas
        float cv = 0.0f, cw = 0.0f;
        if (in.cmd_fresh && isfinite(in.cmd_v) && isfinite(in.cmd_w)) {
            cv = clampf(in.cmd_v, -MAX_LIN, MAX_LIN);
            cw = clampf(in.cmd_w, -MAX_ANG, MAX_ANG);
        }
        const bool cmd_zero = (fabsf(cv) < 1e-3f && fabsf(cw) < 1e-3f);

        // 3) Giroscopio: quitar bias (y seguirlo despacio cuando el robot esta quieto) e integrar yaw
        const bool imu = in.gz_valid != 0;
        float gz = 0.0f;
        if (imu) {
            const bool still = cmd_zero && fabsf(v_ramp_) < 1e-3f && fabsf(w_ramp_) < 1e-3f
                               && fabsf(rpm_l_) < 2.0f && fabsf(rpm_r_) < 2.0f;
            still_t_ = still ? still_t_ + dt : 0.0f;                      // exige 0.6 s seguidos quieto (la rueda sigue girando un poco al frenar)
            if (still_t_ > 0.6f && fabsf(in.gz_raw - gyro_bias_) < 0.05f)
                gyro_bias_ += (in.gz_raw - gyro_bias_) * dt / GYRO_BIAS_TAU_S;
            gz = in.gz_raw - gyro_bias_;
        }
        const float yaw_prev = yaw_;
        yaw_ += imu ? gz * dt : (dist_r - dist_l) / TRACK_WIDTH_M;   // sin IMU: yaw por encoders (peor en orugas)

        v_ramp_ = ramp(v_ramp_, cv, ACC_LIN, ACC_DEC, dt);
        w_ramp_ = ramp(w_ramp_, cw, ACC_ANG, ACC_ANG, dt);

        // 4) Correccion de rumbo con IMU
        float w_eff = w_ramp_;
#ifndef AGV_DISABLE_HEADING_HOLD
        if (imu) w_eff = hc_.update(v_ramp_, w_ramp_, yaw_, gz, dt);
        else hc_.mode = HeadingCtl::IDLE;
#endif

        // 5) Cinematica diferencial -> RPM objetivo por rueda
        const float k_rpm = 30.0f / (PI_F * WHEEL_RADIUS_M);          // (m/s) -> RPM
        const float tgt_l = (v_ramp_ * LEFT_SPEED_TRIM - w_eff * TRACK_WIDTH_M * 0.5f) * k_rpm;
        const float tgt_r = (v_ramp_ + w_eff * TRACK_WIDTH_M * 0.5f) * k_rpm;

        // 6) PID por rueda
        o.stop_l = (fabsf(tgt_l) < MIN_RPM_STOP);
        o.stop_r = (fabsf(tgt_r) < MIN_RPM_STOP);
        if (o.stop_l) { pid_l_.reset(); o.duty_l = 0.0f; }
        else          { o.duty_l = FWD_SIGN * pid_l_.step(tgt_l, rpm_l_, dt); }
        if (o.stop_r) { pid_r_.reset(); o.duty_r = 0.0f; }
        else          { o.duty_r = FWD_SIGN * pid_r_.step(tgt_r, rpm_r_, dt); }

        // 7) Odometria: posicion por encoders, orientacion por giroscopio
        const float d = 0.5f * (dist_l + dist_r);
        const float yaw_mid = 0.5f * (yaw_prev + yaw_);
        x_ += d * cosf(yaw_mid);
        y_ += d * sinf(yaw_mid);
        v_meas_ += 0.3f * (d / dt - v_meas_);

        o.x = x_; o.y = y_; o.yaw = yaw_; o.v = v_meas_; o.w = gz;
        o.tgt_l_rpm = tgt_l; o.tgt_r_rpm = tgt_r; o.rpm_l = rpm_l_; o.rpm_r = rpm_r_;
        o.w_eff = w_eff; o.gyro_bias = gyro_bias_; o.mode = hc_.mode;
    }

private:
    WheelPid pid_l_, pid_r_;
    HeadingCtl hc_;
    bool primed_ = false;
    float prev_al_ = 0, prev_ar_ = 0;
    float rpm_l_ = 0, rpm_r_ = 0;
    float v_ramp_ = 0, w_ramp_ = 0;
    float gyro_bias_ = 0;
    float still_t_ = 0;
    float x_ = 0, y_ = 0, yaw_ = 0, v_meas_ = 0;
};

}  // namespace agv
