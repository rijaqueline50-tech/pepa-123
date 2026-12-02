#include "hcsr04_esc.h"
#include "stm32f407g.h"

#define TIM4_CNT   (*(volatile uint32_t*)(ADDR_TIM4_BASE + 0x24UL))
#define SCB_CPACR  (*(volatile uint32_t*)0xE000ED88UL)

static volatile uint32_t echoStart = 0;
static volatile uint32_t echoDuration = 0;
static volatile bool newMeasurementReady = false;
static volatile bool sampleTickFlag = false;

void Hardware_Init(void) {
    // 1. Activar FPU por hardware (Cortex-M4)
    SCB_CPACR |= ((3UL << 20) | (3UL << 22));
    __asm volatile ("dsb");
    __asm volatile ("isb");

    // 2. Reloj del sistema a 168 MHz (Timers APB1 = 84 MHz)
    SystemClock_Config_168MHz();

    // 3. Habilitar relojes de periféricos (incluye GPIOA para el botón azul PA0)
    ADDR_RCC_AHB1ENR->gpioa_en  = 1;
    ADDR_RCC_AHB1ENR->gpiob_en  = 1;
    ADDR_RCC_AHB1ENR->gpiod_en  = 1;
    ADDR_RCC_AHB1ENR->gpioe_en  = 1;
    ADDR_RCC_APB2ENR->syscfg_en = 1;
    ADDR_RCC_APB1ENR->tim3en    = 1;
    ADDR_RCC_APB1ENR->tim4en    = 1;

    // 4. Configurar PA0 (Botón azul de la Discovery) como entrada digital
    ADDR_GPIOA_MODER->moder0 = 0; // Entrada (00)
    ADDR_GPIOA_PUPDR->pupdr0 = 0; // La placa ya integra pull-down físico en PA0

    // 5. Configurar HC-SR04 en Puerto E (Pines 5V-Tolerant)
    ADDR_GPIOE_MODER->moder0 = 1; // PE0 (Trig): Salida
    ADDR_GPIOE_MODER->moder1 = 0; // PE1 (Echo): Entrada
    ADDR_GPIOE_PUPDR->pupdr1 = 0; // Sin pull-up/down (modo 5V-FT)

    // 6. Configurar PB4 (PWM ESC) como AF2 (TIM3_CH1)
    ADDR_GPIOB_MODER->moder4 = 2; // Modo AF (10)
    ADDR_GPIOB_AFRL->AFRL4   = 2; // AF2 = TIM3_CH1

    // 7. Configurar LEDs PD12 - PD15 como salidas
    ADDR_GPIOD_MODER->moder12 = 1;
    ADDR_GPIOD_MODER->moder13 = 1;
    ADDR_GPIOD_MODER->moder14 = 1;
    ADDR_GPIOD_MODER->moder15 = 1;

    // 8. Configurar Interrupción Externa EXTI1 en PE1 (Puerto E = 4)
    ADDR_SYSCFG_EXTICR1->exti1 = 4;
    ADDR_EXTI_IMR->mr1         = 1;
    ADDR_EXTI_RTSR->tr1        = 1;
    ADDR_EXTI_FTSR->tr1        = 1;
    ADDR_NVIC_ISER0->exti1     = 1;

    // 9. Configurar TIM3_CH1 (PB4) para PWM del ESC (1 tick = 1 us)
    ADDR_TIM3_PSC->psc     = 84 - 1;            // 84 MHz / 84 = 1 MHz (1 us)
    ADDR_TIM3_ARR->arr_l   = ESC_PERIOD_US - 1; // 4000 us (250 Hz) o 20000 us (50 Hz)
    ADDR_TIM3_CCR1->ccr1_l = 1000;              // Arrancar siempre en 1000 us (apagado)
    ADDR_TIM3_CCMR1->oc1m  = 6;                 // Modo PWM 1
    ADDR_TIM3_CCMR1->oc1pe = 1;                 // Preload en CCR1
    ADDR_TIM3_CCER->cc1e   = 1;                 // Habilitar salida CH1
    ADDR_TIM3_CR1->arpe    = 1;
    ADDR_TIM3_EGR->ug      = 1;
    ADDR_TIM3_CR1->cen     = 1;

    // 10. Configurar TIM4 como reloj de 1 us y muestreo cada 20 ms
    ADDR_TIM4_PSC->psc     = 84 - 1;
    ADDR_TIM4_ARR->arr_l   = SAMPLE_PERIOD_US - 1;
    ADDR_TIM4_EGR->ug      = 1;
    ADDR_TIM4_SR->uif      = 0;
    ADDR_TIM4_DIER->uie    = 1;
    ADDR_TIM4_CR1->cen     = 1;
    ADDR_NVIC_ISER0->tim4  = 1;
}

void Delay_us(uint16_t us) {
    uint32_t start = TIM4_CNT;
    uint32_t elapsed = 0;
    do {
        uint32_t now = TIM4_CNT;
        elapsed = (now >= start) ? (now - start) : ((SAMPLE_PERIOD_US - start) + now);
    } while (elapsed < us);
}

void Delay_ms(uint32_t ms) {
    for (uint32_t i = 0; i < ms; i++) {
        Delay_us(1000);
    }
}

bool Button_IsPressed(void) {
    return (ADDR_GPIOA_IDR->idr0 == 1);
}

void Button_WaitRelease(void) {
    while (Button_IsPressed()) {
        Delay_ms(10);
    }
    Delay_ms(40); // Antirrebote al soltar
}

void HCSR04_Trigger(void) {
    ADDR_GPIOE_ODR->odr0 = 0;
    Delay_us(2);
    ADDR_GPIOE_ODR->odr0 = 1;
    Delay_us(10);
    ADDR_GPIOE_ODR->odr0 = 0;
}

void HCSR04_ResetStuckEcho(void) {
    if (ADDR_GPIOE_IDR->idr1 == 1) {
        ADDR_EXTI_IMR->mr1       = 0;
        ADDR_GPIOE_MODER->moder1 = 1;
        ADDR_GPIOE_ODR->odr1     = 0;
        Delay_us(2);
        ADDR_GPIOE_MODER->moder1 = 0;
        ADDR_EXTI_PR->pr1        = 1;
        ADDR_EXTI_IMR->mr1       = 1;
    }
}

bool HCSR04_ReadDistanceCm(float *distanceCm) {
    uint32_t durationCopy = 0;
    bool valid = false;

    __asm volatile ("cpsid i");
    if (newMeasurementReady) {
        durationCopy = echoDuration;
        newMeasurementReady = false;
        valid = true;
    }
    __asm volatile ("cpsie i");

    if (valid && distanceCm != 0) {
        *distanceCm = ((float)durationCopy * HCSR04_SOUND_SPEED_CM_US) / 2.0f;
    }
    return valid;
}

bool Timer_IsSampleReady(void) {
    if (sampleTickFlag) {
        sampleTickFlag = false;
        return true;
    }
    return false;
}

void ESC_SetPulseUs(uint16_t pulseUs) {
    if (pulseUs < 1000) pulseUs = 1000;
    if (pulseUs > 2000) pulseUs = 2000;
    ADDR_TIM3_CCR1->ccr1_l = pulseUs;
}

// Calibración de rango máximo (2000 us) y mínimo (1000 us) para ESC nuevo
void ESC_CalibrationMode(void) {
    // 1. Enviar máximo acelerador (2000 us) antes de conectar la batería
    ESC_SetPulseUs(2000);
    Button_WaitRelease();

    // Parpadear los 4 LEDs esperando a que conectes la batería y escuches "Bip-Bip"
    uint8_t blink = 0;
    while (!Button_IsPressed()) {
        blink = !blink;
        LED_Write(LED_GREEN,  blink);
        LED_Write(LED_ORANGE, blink);
        LED_Write(LED_RED,    blink);
        LED_Write(LED_BLUE,   blink);
        Delay_ms(120);
    }
    Button_WaitRelease();

    // 2. Bajar inmediatamente a mínimo (1000 us) para guardar el cero
    ESC_SetPulseUs(1000);
    LED_Write(LED_GREEN,  0);
    LED_Write(LED_ORANGE, 1);
    LED_Write(LED_RED,    0);
    LED_Write(LED_BLUE,   0);

    // Esperar 3 segundos a los pitidos finales de confirmación del ESC
    Delay_ms(3000);
    LED_Write(LED_ORANGE, 0);
}

// Rampa suave de aceleración (Soft-Start) desde 1000 us hasta targetUs
// Retorna false si presionas el botón PA0 para abortar durante la rampa
bool ESC_SoftStart(uint16_t targetUs, uint16_t stepUs, uint16_t stepDelayMs) {
    if (targetUs < 1000) targetUs = 1000;
    if (targetUs > 1600) targetUs = 1600; // Tope de seguridad para arranque

    LED_Write(LED_ORANGE, 1);
    LED_Write(LED_RED, 0);
    LED_Write(LED_BLUE, 0);

    for (uint16_t us = 1000; us <= targetUs; us += stepUs) {
        // Paro de emergencia instantáneo si presionas PA0 durante la rampa
        if (Button_IsPressed()) {
            ESC_SetPulseUs(1000);
            LED_Write(LED_ORANGE, 0);
            LED_Write(LED_RED, 1);
            Button_WaitRelease();
            return false;
        }
        ESC_SetPulseUs(us);
        Delay_ms(stepDelayMs);
    }

    ESC_SetPulseUs(targetUs);
    LED_Write(LED_ORANGE, 0);
    return true;
}

// Secuencia completa de arranque controlado por botón PA0
void ESC_StartupSequence(uint16_t baseThrottleUs) {
    // Si mantienes presionado PA0 al encender o resetear -> entra a calibración
    if (Button_IsPressed()) {
        Delay_ms(50);
        if (Button_IsPressed()) {
            ESC_CalibrationMode();
        }
    }

    // Bucle de espera segura en 1000 us hasta que completes un arranque limpio
    bool started = false;
    while (!started) {
        ESC_SetPulseUs(1000);
        LED_Write(LED_GREEN, 0);
        LED_Write(LED_BLUE,  0);

        // LED Naranja parpadeando lento = Enviando 1000 us (conecta la batería aquí)
        uint8_t blink = 0;
        while (!Button_IsPressed()) {
            blink = !blink;
            LED_Write(LED_ORANGE, blink);
            Delay_ms(250);
        }

        // Antirrebote y espera a que sueltes el botón azul
        Delay_ms(40);
        if (Button_IsPressed()) {
            Button_WaitRelease();

            // Rampa suave: de 1000 us a baseThrottleUs en pasos de 5 us cada 15 ms (~1.05 s)
            started = ESC_SoftStart(baseThrottleUs, 5, 15);
        }
    }

    LED_Write(LED_GREEN, 1); // Arranque completado
}

void LED_Write(BoardLed_t led, uint8_t state) {
    uint8_t val = (state != 0) ? 1 : 0;
    switch (led) {
        case LED_GREEN:  ADDR_GPIOD_ODR->odr12 = val; break;
        case LED_ORANGE: ADDR_GPIOD_ODR->odr13 = val; break;
        case LED_RED:    ADDR_GPIOD_ODR->odr14 = val; break;
        case LED_BLUE:   ADDR_GPIOD_ODR->odr15 = val; break;
    }
}

// --- RUTINAS DE INTERRUPCIÓN (ISR) ---

void EXTI1_IRQHandler(void) {
    if (ADDR_EXTI_PR->pr1 == 1) {
        ADDR_EXTI_PR->pr1 = 1;
        if (ADDR_GPIOE_IDR->idr1 == 1) {
            echoStart = TIM4_CNT;
        } else {
            uint32_t echoEnd = TIM4_CNT;
            echoDuration = (echoEnd >= echoStart)
                         ? (echoEnd - echoStart)
                         : ((SAMPLE_PERIOD_US - echoStart) + echoEnd);
            newMeasurementReady = true;
        }
    }
}

void TIM4_IRQHandler(void) {
    if (ADDR_TIM4_SR->uif == 1) {
        ADDR_TIM4_SR->uif = 0;
        sampleTickFlag = true;
    }
}
