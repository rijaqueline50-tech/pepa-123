#ifndef KALMAN_PID_H_
#define KALMAN_PID_H_

#include <stdint.h>

typedef struct {
    float Q; // Ruido del proceso (velocidad de respuesta)
    float R; // Ruido de medición del HC-SR04
    float P; // Covarianza del error de estimación
    float X; // Estado estimado (distancia filtrada en cm)
    float K; // Ganancia de Kalman
} Kalman1D_t;

typedef struct {
    float setpoint;       // Distancia objetivo (cm)
    float Kp;             // Ganancia Proporcional
    float Ki;             // Ganancia Integral
    float Kd;             // Ganancia Derivativa
    float Ts;             // Periodo de muestreo constante (segundos)
    float integralSum;    // Acumulador integral
    float integralLimit;  // Límite Anti-Windup (+/- us)
    float prevMeasurement;// Medición anterior para derivada sobre la medición
    uint16_t baseThrottle;// Pulso base de sustentación/empuje (us)
    uint16_t outMin;      // Límite mínimo operativo del ESC (us)
    uint16_t outMax;      // Límite máximo seguro del ESC (us)
} PID_t;

// Funciones del Filtro de Kalman 1D
void Kalman_Init(Kalman1D_t *kf, float q, float r, float initialValue);
void Kalman_Reset(Kalman1D_t *kf, float value);
float Kalman_Update(Kalman1D_t *kf, float measurement);

// Funciones del Controlador PID Discreto
void PID_Init(PID_t *pid, float setpoint, float kp, float ki, float kd, float ts,
              uint16_t baseThrottle, uint16_t outMin, uint16_t outMax, float integralLimit);
void PID_Reset(PID_t *pid, float currentMeasurement);
uint16_t PID_Compute(PID_t *pid, float currentMeasurement);

#endif /* KALMAN_PID_H_ */
