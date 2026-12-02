#ifndef HCSR04_ESC_H_
#define HCSR04_ESC_H_

#include <stdint.h>
#include <stdbool.h>

// Constantes de tiempo y física
#define HCSR04_SOUND_SPEED_CM_US  0.0343f
#define SAMPLE_PERIOD_US          20000U   // 20,000 us = 20 ms (50 Hz exactos)
#define SAMPLE_PERIOD_SEC         0.020f

// Periodo PWM del ESC: 4000U = 250 Hz (rápido).
// Si tu ESC no arma a 250 Hz, cámbialo a 20000U (50 Hz estándar).
#define ESC_PERIOD_US             4000U

typedef enum {
    LED_GREEN  = 12, // PD12: Sistema listo / operando
    LED_ORANGE = 13, // PD13: Esperando botón PA0 / Armando / Rampa
    LED_RED    = 14, // PD14: Paro de seguridad / Fuera de rango
    LED_BLUE   = 15  // PD15: Control PID activo
} BoardLed_t;

// Inicialización general (FPU, 168 MHz, PA0 botón, HC-SR04 PE0/PE1, ESC PB4, TIM3/TIM4)
void Hardware_Init(void);

// Retardos basados en TIM4 (1 tick = 1 us)
void Delay_us(uint16_t us);
void Delay_ms(uint32_t ms);

// Sensor ultrasónico HC-SR04 (Trig = PE0, Echo = PE1 5V-FT)
void HCSR04_Trigger(void);
void HCSR04_ResetStuckEcho(void);
bool HCSR04_ReadDistanceCm(float *distanceCm);

// Muestreo constante (20 ms)
bool Timer_IsSampleReady(void);

// Botón azul de usuario (PA0)
bool Button_IsPressed(void);
void Button_WaitRelease(void);

// Control y arranque seguro del ESC (PB4 = TIM3_CH1)
void ESC_SetPulseUs(uint16_t pulseUs);
void ESC_CalibrationMode(void);
bool ESC_SoftStart(uint16_t targetUs, uint16_t stepUs, uint16_t stepDelayMs);
void ESC_StartupSequence(uint16_t baseThrottleUs);

// LEDs integrados (PD12 - PD15)
void LED_Write(BoardLed_t led, uint8_t state);

#endif /* HCSR04_ESC_H_ */
