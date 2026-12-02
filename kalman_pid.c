#include "kalman_pid.h"

void Kalman_Init(Kalman1D_t *kf, float q, float r, float initialValue) {
    kf->Q = q;
    kf->R = r;
    kf->P = 1.0f;
    kf->X = initialValue;
    kf->K = 0.0f;
}

void Kalman_Reset(Kalman1D_t *kf, float value) {
    kf->X = value;
    kf->P = 1.0f;
}

float Kalman_Update(Kalman1D_t *kf, float measurement) {
    // 1. Predicción
    kf->P = kf->P + kf->Q;

    // 2. Actualización
    kf->K = kf->P / (kf->P + kf->R);
    kf->X = kf->X + kf->K * (measurement - kf->X);
    kf->P = (1.0f - kf->K) * kf->P;

    return kf->X;
}

void PID_Init(PID_t *pid, float setpoint, float kp, float ki, float kd, float ts,
              uint16_t baseThrottle, uint16_t outMin, uint16_t outMax, float integralLimit) {
    pid->setpoint        = setpoint;
    pid->Kp              = kp;
    pid->Ki              = ki;
    pid->Kd              = kd;
    pid->Ts              = ts;
    pid->integralSum     = 0.0f;
    pid->integralLimit   = integralLimit;
    pid->prevMeasurement = setpoint;
    pid->baseThrottle    = baseThrottle;
    pid->outMin          = outMin;
    pid->outMax          = outMax;
}

void PID_Reset(PID_t *pid, float currentMeasurement) {
    pid->integralSum     = 0.0f;
    pid->prevMeasurement = currentMeasurement;
}

uint16_t PID_Compute(PID_t *pid, float currentMeasurement) {
    // Error: positivo si el objeto está por debajo del setpoint
    // Si tu mecánica necesita acelerar al acercarse, invierte a: currentMeasurement - pid->setpoint
    float error = pid->setpoint - currentMeasurement;

    // 1. Acción Proporcional
    float pOut = pid->Kp * error;

    // 2. Acción Integral con Anti-Windup
    pid->integralSum += (pid->Ki * error * pid->Ts);
    if (pid->integralSum >  pid->integralLimit) pid->integralSum =  pid->integralLimit;
    if (pid->integralSum < -pid->integralLimit) pid->integralSum = -pid->integralLimit;

    // 3. Acción Derivativa sobre la medición (evita picos al cambiar el Setpoint)
    float derivative = -(currentMeasurement - pid->prevMeasurement) / pid->Ts;
    float dOut = pid->Kd * derivative;
    pid->prevMeasurement = currentMeasurement;

    // Suma total y saturación segura para el ESC
    int32_t totalOut = (int32_t)pid->baseThrottle + (int32_t)(pOut + pid->integralSum + dOut);
    if (totalOut < (int32_t)pid->outMin) totalOut = pid->outMin;
    if (totalOut > (int32_t)pid->outMax) totalOut = pid->outMax;

    return (uint16_t)totalOut;
}
