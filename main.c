#include "hcsr04_esc.h"
#include "kalman_pid.h"

Kalman1D_t kalman;
PID_t pid;

volatile float debugRawDist    = 0.0f;
volatile float debugKalmanDist = 0.0f;
volatile uint16_t currentPulse = 1000;

int main(void) {
    // 1. Inicializar hardware (168 MHz, PA0, PE0/PE1, PB4, TIM3/TIM4)
    Hardware_Init();

    // 2. Configurar Kalman 1D y Controlador PID
    Kalman_Init(&kalman, 0.5f, 1.8f, 15.0f);
    PID_Init(&pid,
             15.0f,             // Setpoint objetivo (cm)
             18.0f, 6.0f, 4.5f, // Kp, Ki, Kd
             SAMPLE_PERIOD_SEC, // Ts = 0.020 s (20 ms)
             1350,              // Acelerador base / final de rampa (us)
             1150, 1850,        // Límites operativo mínimo y máximo (us)
             250.0f);           // Límite Anti-Windup (+/- us)

    // 3. Arranque seguro: espera en 1000 us -> clic en PA0 -> rampa suave hasta 1350 us
    ESC_StartupSequence(pid.baseThrottle);
    currentPulse = pid.baseThrottle;

    // 4. Primer disparo ultrasónico
    HCSR04_Trigger();

    int lostEchoCount = 0;

    while (1) {
        // PARO DE EMERGENCIA: Si presionas el botón azul PA0 mientras opera
        if (Button_IsPressed()) {
            ESC_SetPulseUs(1000);
            currentPulse = 1000;
            LED_Write(LED_RED,   1);
            LED_Write(LED_GREEN, 0);
            LED_Write(LED_BLUE,  0);

            Button_WaitRelease();

            // Reinicia estados del filtro y del PID, y espera un nuevo arranque con PA0
            Kalman_Reset(&kalman, pid.setpoint);
            PID_Reset(&pid, pid.setpoint);
            ESC_StartupSequence(pid.baseThrottle);
            currentPulse = pid.baseThrottle;
            lostEchoCount = 0;
            HCSR04_Trigger();
            continue;
        }

        // Lazo de control sincronizado cada 20 ms por TIM4
        if (Timer_IsSampleReady()) {
            float rawDistance = 0.0f;
            bool validEcho = HCSR04_ReadDistanceCm(&rawDistance);

            HCSR04_ResetStuckEcho();
            HCSR04_Trigger();

            debugRawDist = rawDistance;

            if (validEcho && rawDistance >= 2.0f && rawDistance <= 35.0f) {
                lostEchoCount = 0;

                // Si el motor se había detenido por pérdida de eco, vuelve con rampa suave
                if (currentPulse == 1000) {
                    Kalman_Reset(&kalman, rawDistance);
                    PID_Reset(&pid, rawDistance);
                    if (ESC_SoftStart(pid.baseThrottle, 10, 10)) {
                        currentPulse = pid.baseThrottle;
                    }
                    continue;
                }

                float filteredDist = Kalman_Update(&kalman, rawDistance);
                debugKalmanDist = filteredDist;

                currentPulse = PID_Compute(&pid, filteredDist);

                LED_Write(LED_BLUE, 1);
                LED_Write(LED_RED,  0);
            } else {
                lostEchoCount++;
                if (lostEchoCount >= 3) {
                    currentPulse = 1000;
                    PID_Reset(&pid, pid.setpoint);
                    LED_Write(LED_RED,  1);
                    LED_Write(LED_BLUE, 0);
                }
            }

            ESC_SetPulseUs(currentPulse);
        }
    }
}
