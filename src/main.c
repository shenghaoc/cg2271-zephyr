/*
 * CG2271 mini project, ported from Keil RTX5 to Zephyr.
 *
 * The RTOS calls go through Zephyr's CMSIS-RTOS v2 API layer and the
 * peripherals are still driven through the MKL25Z4 registers directly.
 */

#include <zephyr/kernel.h>
#include <zephyr/irq.h>
#include <zephyr/portability/cmsis_os2.h>
#include <fsl_device_registers.h>
#include <fsl_clock.h>

#define MSG_COUNT 1

#define RED_LED_0 11 // Port C Pin 11
#define RED_LED_1 10 // Port C Pin 10
#define RED_LED_2 6 // Port C Pin 6
#define RED_LED_3 5 // Port C Pin 5
#define RED_LED_4 4 // Port C Pin 4
#define RED_LED_5 3 // Port C Pin 3
#define RED_LED_6 0 // Port C Pin 0
#define RED_LED_7 7 // Port C Pin 7

#define GREEN_LED_0 9 // Port C Pin 9
#define GREEN_LED_1 8 // Port C Pin 8
#define GREEN_LED_2 5 // Port A Pin 5
#define GREEN_LED_3 4 // Port A Pin 4
#define GREEN_LED_4 12 // Port A Pin 12
#define GREEN_LED_5 4 // Port D Pin 4
#define GREEN_LED_6 2 // Port A Pin 2
#define GREEN_LED_7 1 // Port A Pin 1

#define MASK(x) (1 << (x))

#define BUZZER_PIN 0 // Port B Pin 0 -> TPM1_CH0

#define LEFT_FRONT_WHEEL_PIN1 2 // Port B Pin 2 -> TPM2_CH0
#define LEFT__FRONT_WHEEL_PIN2 3 // Port B Pin 3 -> TPM2_CH1
#define RIGHT__FRONT_WHEEL_PIN1 29 // Port E Pin 29 -> TPM0_CH2
#define RIGHT__FRONT_WHEEL_PIN2 30 // Port E Pin 30 -> TPM0_CH3
#define LEFT_BACK_WHEEL_PIN1 31 // Port E Pin 31 -> TPM0_CH4
#define LEFT_BACK_WHEEL_PIN2 1 // Port C Pin 1 -> TPM0_CH0
#define RIGHT_BACK_WHEEL_PIN1 2 // Port C Pin 2 -> TPM0_CH1
#define RIGHT_BACK_WHEEL_PIN2 5 // Port D Pin 5 -> TPM0_CH5

#define BAUD_RATE 9600
#define UART_TX_PORTE0 0
#define UART_RX_PORTE1 1
#define UART1_INT_PRIO 2 // Cortex-M0+ has 4 levels; was 128 (= 128 >> 6) on the NVIC

#define c 261
#define d 294
#define e 329
#define f 349
#define g 392
#define a 440
#define b 493
#define C 523


osEventFlagsId_t moving_flag;

osThreadId_t finish_tone_flag, connecting_tone_flag, connecting_flash_flag, main_flag, wheel_control_flag;

osMutexId_t buzzerMutex;

osSemaphoreId_t mySem_Wheels;

enum color_t {
    Red, Green
};

enum state_t {
    led_on, led_off
};

volatile uint8_t rx_data = 0;
volatile uint8_t prev_num = 0;
volatile uint8_t has_prev = 0;

// coordinates
typedef struct {
    uint8_t x;
    uint8_t y;
} myDataPkt;

osMessageQueueId_t coordMsg;


// can avoid two different functions for red LED since only delay changes
volatile uint32_t motor_frequency = 250;
volatile uint8_t r = 0;//myRXData.x - 110 ;
volatile uint8_t l = 0; //(myRXData.y - 110);

int melody_connecting[] = {a, g};
int melody_connected[] = {C, b, g, C, b, e, C, c, g, a, C};
int melody_finish[] = {g, a};

// CCAAADAA
GPIO_Type *green_LED_PT[] = {PTC, PTC, PTA, PTA, PTA, PTD, PTA, PTA};
PORT_Type *green_LED_PORT[] = {PORTC, PORTC, PORTA, PORTA, PORTA, PORTD, PORTA, PORTA};
int green_LED[] = {GREEN_LED_0, GREEN_LED_1, GREEN_LED_2, GREEN_LED_3, GREEN_LED_4, GREEN_LED_5, GREEN_LED_6,
                   GREEN_LED_7};
int red_LED[] = {RED_LED_0, RED_LED_1, RED_LED_2, RED_LED_3, RED_LED_4, RED_LED_5, RED_LED_6, RED_LED_7};

void initGPIO(void) {
    // Enable Clock to PORTA, PORTC and PORTD
    SIM->SCGC5 |= ((SIM_SCGC5_PORTA_MASK) | (SIM_SCGC5_PORTC_MASK) | (SIM_SCGC5_PORTD_MASK));

    // Configure MUX settings to make all pins GPIO
    // Using the 2 rows at lower right

    // First row
    for (int i = 0; i < 8; i++) {
        PORTC->PCR[red_LED[i]] &= ~PORT_PCR_MUX_MASK;
        PORTC->PCR[red_LED[i]] |= PORT_PCR_MUX(1);
    }

    // Second row
    for (int i = 0; i < 8; i++) {
        green_LED_PORT[i]->PCR[green_LED[i]] &= ~PORT_PCR_MUX_MASK;
        green_LED_PORT[i]->PCR[green_LED[i]] |= PORT_PCR_MUX(1);
    }

    // Set Data Direction Registers for PortB and PortD

    // First row
    for (int i = 0; i < 8; i++) {
        PTC->PDDR |= MASK(red_LED[i]);
    }

    // Second row
    for (int i = 0; i < 8; i++) {
        green_LED_PT[i]->PDDR |= MASK(green_LED[i]);
    }
}

void initPWM(void) {

    //Enable clock for Ports A, B and E
    SIM->SCGC5 |= ((SIM_SCGC5_PORTD_MASK) | (SIM_SCGC5_PORTB_MASK) | (SIM_SCGC5_PORTE_MASK) | (SIM_SCGC5_PORTC_MASK));

    //Clear PTB0_Pin and PTB1_Pin settings and configure as PWM
    PORTB->PCR[BUZZER_PIN] &= ~PORT_PCR_MUX_MASK;
    PORTB->PCR[BUZZER_PIN] |= PORT_PCR_MUX(3);

    // Same for left front wheel
    PORTB->PCR[LEFT_FRONT_WHEEL_PIN1] &= ~PORT_PCR_MUX_MASK;
    PORTB->PCR[LEFT_FRONT_WHEEL_PIN1] |= PORT_PCR_MUX(3);
    PORTB->PCR[LEFT__FRONT_WHEEL_PIN2] &= ~PORT_PCR_MUX_MASK;
    PORTB->PCR[LEFT__FRONT_WHEEL_PIN2] |= PORT_PCR_MUX(3);

    // Same for right front wheel
    PORTE->PCR[RIGHT__FRONT_WHEEL_PIN1] &= ~PORT_PCR_MUX_MASK;
    PORTE->PCR[RIGHT__FRONT_WHEEL_PIN1] |= PORT_PCR_MUX(3);
    PORTE->PCR[RIGHT__FRONT_WHEEL_PIN2] &= ~PORT_PCR_MUX_MASK;
    PORTE->PCR[RIGHT__FRONT_WHEEL_PIN2] |= PORT_PCR_MUX(3);

    // same for left back wheel
    PORTE->PCR[LEFT_BACK_WHEEL_PIN1] &= ~PORT_PCR_MUX_MASK;
    PORTE->PCR[LEFT_BACK_WHEEL_PIN1] |= PORT_PCR_MUX(3);
    PORTC->PCR[LEFT_BACK_WHEEL_PIN2] &= ~PORT_PCR_MUX_MASK;
    PORTC->PCR[LEFT_BACK_WHEEL_PIN2] |= PORT_PCR_MUX(4);

    // same for right back wheel
    PORTC->PCR[RIGHT_BACK_WHEEL_PIN1] &= ~PORT_PCR_MUX_MASK;
    PORTC->PCR[RIGHT_BACK_WHEEL_PIN1] |= PORT_PCR_MUX(4);
    PORTD->PCR[RIGHT_BACK_WHEEL_PIN2] &= ~PORT_PCR_MUX_MASK;
    PORTD->PCR[RIGHT_BACK_WHEEL_PIN2] |= PORT_PCR_MUX(4);

    //Enable clock for TPM0, TPM1 and TPM2
    SIM->SCGC6 |= ((SIM_SCGC6_TPM0_MASK) | (SIM_SCGC6_TPM1_MASK) | (SIM_SCGC6_TPM2_MASK));

    //Clear the TPMSRC bits and set the clock source as MCGFLLCLK clock or MCGPLLCLK/2
    SIM->SOPT2 &= ~SIM_SOPT2_TPMSRC_MASK;
    SIM->SOPT2 |= SIM_SOPT2_TPMSRC(1);

    TPM0->MOD = 0;
    TPM0->CONTROLS[0].CnV = 0;
    TPM0->CONTROLS[1].CnV = 0;
    TPM0->CONTROLS[2].CnV = 0;
    TPM0->CONTROLS[3].CnV = 0;
    TPM0->CONTROLS[4].CnV = 0;
    TPM0->CONTROLS[5].CnV = 0;

    TPM1->MOD = 0;
    TPM1->CONTROLS[0].CnV = 0;

    TPM2->MOD = 0;
    TPM2->CONTROLS[0].CnV = 0;
    TPM2->CONTROLS[1].CnV = 0;

    //Increment on every LPTPM counter clock, set pre-scaling to 128 and operate in count up
    TPM0->SC &= ~((TPM_SC_CMOD_MASK) | (TPM_SC_PS_MASK));
    TPM0->SC |= (TPM_SC_CMOD(1)) | (TPM_SC_PS(7));
    TPM0->SC &= ~(TPM_SC_CPWMS_MASK);

    //Increment on every LPTPM counter clock, set pre-scaling to 128 and operate in count up
    TPM1->SC &= ~((TPM_SC_CMOD_MASK) | (TPM_SC_PS_MASK));
    TPM1->SC |= (TPM_SC_CMOD(1)) | (TPM_SC_PS(7));
    TPM1->SC &= ~(TPM_SC_CPWMS_MASK);

    //Increment on every LPTPM counter clock, set pre-scaling to 128 and operate in count up
    TPM2->SC &= ~((TPM_SC_CMOD_MASK) | (TPM_SC_PS_MASK));
    TPM2->SC |= (TPM_SC_CMOD(1)) | (TPM_SC_PS(7));
    TPM2->SC &= ~(TPM_SC_CPWMS_MASK);

    //Set as edge-aligned PWM with high true pulses
    TPM0->CONTROLS[0].CnSC &= ~((TPM_CnSC_ELSB_MASK) | (TPM_CnSC_ELSA_MASK) | (TPM_CnSC_MSB_MASK) | (TPM_CnSC_MSA_MASK));
    TPM0->CONTROLS[0].CnSC |= (TPM_CnSC_ELSB(1) | TPM_CnSC_MSB(1));

    TPM0->CONTROLS[1].CnSC &= ~((TPM_CnSC_ELSB_MASK) | (TPM_CnSC_ELSA_MASK) | (TPM_CnSC_MSB_MASK) | (TPM_CnSC_MSA_MASK));
    TPM0->CONTROLS[1].CnSC |= (TPM_CnSC_ELSB(1) | TPM_CnSC_MSB(1));

    TPM0->CONTROLS[2].CnSC &= ~((TPM_CnSC_ELSB_MASK) | (TPM_CnSC_ELSA_MASK) | (TPM_CnSC_MSB_MASK) | (TPM_CnSC_MSA_MASK));
    TPM0->CONTROLS[2].CnSC |= (TPM_CnSC_ELSB(1) | TPM_CnSC_MSB(1));

    TPM0->CONTROLS[3].CnSC &= ~((TPM_CnSC_ELSB_MASK) | (TPM_CnSC_ELSA_MASK) | (TPM_CnSC_MSB_MASK) | (TPM_CnSC_MSA_MASK));
    TPM0->CONTROLS[3].CnSC |= (TPM_CnSC_ELSB(1) | TPM_CnSC_MSB(1));

    TPM0->CONTROLS[4].CnSC &= ~((TPM_CnSC_ELSB_MASK) | (TPM_CnSC_ELSA_MASK) | (TPM_CnSC_MSB_MASK) | (TPM_CnSC_MSA_MASK));
    TPM0->CONTROLS[4].CnSC |= (TPM_CnSC_ELSB(1) | TPM_CnSC_MSB(1));

    TPM0->CONTROLS[5].CnSC &= ~((TPM_CnSC_ELSB_MASK) | (TPM_CnSC_ELSA_MASK) | (TPM_CnSC_MSB_MASK) | (TPM_CnSC_MSA_MASK));
    TPM0->CONTROLS[5].CnSC |= (TPM_CnSC_ELSB(1) | TPM_CnSC_MSB(1));


    //Set as edge-aligned PWM with high true pulses
    TPM1->CONTROLS[0].CnSC &= ~((TPM_CnSC_ELSB_MASK) | (TPM_CnSC_ELSA_MASK) | (TPM_CnSC_MSB_MASK) | (TPM_CnSC_MSA_MASK));
    TPM1->CONTROLS[0].CnSC |= (TPM_CnSC_ELSB(1) | TPM_CnSC_MSB(1));

    //Set as edge-aligned PWM with high true pulses
    TPM2->CONTROLS[0].CnSC &= ~((TPM_CnSC_ELSB_MASK) | (TPM_CnSC_ELSA_MASK) | (TPM_CnSC_MSB_MASK) | (TPM_CnSC_MSA_MASK));
    TPM2->CONTROLS[0].CnSC |= (TPM_CnSC_ELSB(1) | TPM_CnSC_MSB(1));

    TPM2->CONTROLS[1].CnSC &= ~((TPM_CnSC_ELSB_MASK) | (TPM_CnSC_ELSA_MASK) | (TPM_CnSC_MSB_MASK) | (TPM_CnSC_MSA_MASK));
    TPM2->CONTROLS[1].CnSC |= (TPM_CnSC_ELSB(1) | TPM_CnSC_MSB(1));
}

void uart1_isr(const void *arg);

void initUART1(uint32_t baud_rate) {
    uint32_t divisor, bus_clock;

    // enable clock to UART1 and Port E
    SIM->SCGC4 |= SIM_SCGC4_UART1_MASK;
    SIM->SCGC5 |= SIM_SCGC5_PORTE_MASK;

    // connect UART1 to pins for PTE0, PTE1
    PORTE->PCR[UART_RX_PORTE1] &= ~PORT_PCR_MUX_MASK;
    PORTE->PCR[UART_RX_PORTE1] |= PORT_PCR_MUX(3);

    // ensure rx and rx interrupt are disabled before configuration
    UART1->C2 &= ~((UART_C2_RE_MASK) | (UART_C2_RIE_MASK));

    // Set baud rate to 4800 baud
    bus_clock = CLOCK_GetFreq(kCLOCK_BusClk);
    divisor = bus_clock / (baud_rate * 16);
    UART1->BDH = UART_BDH_SBR(divisor >> 8);
    UART1->BDL = UART_BDL_SBR(divisor);

    // No parity, 8 bits, two stop bits, other settings;
    UART1->C1 = UART1->S2 = UART1->C3 = 0;

    // Enable transmitter and transmitter interrupt
    UART1->C2 |= ((UART_C2_RE_MASK) | (UART_C2_RIE_MASK));

    /* Enable Interrupts */
    IRQ_CONNECT(UART1_IRQn, UART1_INT_PRIO, uart1_isr, NULL, 0);
    irq_enable(UART1_IRQn);

}

void uart1_isr(const void *arg) {
    if ((UART1->S1 & UART_S1_RDRF_MASK)) {
        rx_data = UART1->D;

        if (has_prev == 1) {
            has_prev = 0;
            myDataPkt myData;
            myData.x = prev_num;
            myData.y = rx_data;

            osMessageQueuePut(coordMsg, &myData, 0, 0);
            osThreadFlagsSet(main_flag, 0x0001);

        } else {
            prev_num = rx_data;
            has_prev = 1;
        }
    }
}

// flash entire rows
void led_control(enum color_t color, enum state_t state) {
    if (state == led_on) {
        if (color == Red) {
            // all Cs
            for (int i = 0; i < 8; i++) {
                PTC->PSOR = MASK(red_LED[i]);
            }
        } else if (color == Green) {
            for (int i = 0; i < 8; i++) {
                green_LED_PT[i]->PSOR = MASK(green_LED[i]);
            }
        }
    } else {
        if (color == Red) {
            // all Cs
            for (int i = 0; i < 8; i++) {
                PTC->PCOR = MASK(red_LED[i]);
            }
        } else if (color == Green) {
            for (int i = 0; i < 8; i++) {
                green_LED_PT[i]->PCOR = MASK(green_LED[i]);
            }
        }
    }
}

//modValue(freq) calculates the required MOD value for a given frequency, freq.
int modValue(int freq) {
    //375000 is the new clock frequency after prescaling by 128
    return (375000 / freq) - 1;
}

void movePWM0_CH0(int duty_cycle) {
    TPM0->MOD = modValue(motor_frequency);
    TPM0->CONTROLS[0].CnV = modValue(motor_frequency) * duty_cycle / 100;
}

void movePWM0_CH1(int duty_cycle) {
    TPM0->MOD = modValue(motor_frequency);
    TPM0->CONTROLS[1].CnV = modValue(motor_frequency) * duty_cycle / 100;
}

void movePWM0_CH2(int duty_cycle) {
    TPM0->MOD = modValue(motor_frequency);
    TPM0->CONTROLS[2].CnV = modValue(motor_frequency) * duty_cycle / 100;
}

void movePWM0_CH3(int duty_cycle) {
    TPM0->MOD = modValue(motor_frequency);
    TPM0->CONTROLS[3].CnV = modValue(motor_frequency) * duty_cycle / 100;
}

void movePWM0_CH4(int duty_cycle) {
    TPM0->MOD = modValue(motor_frequency);
    TPM0->CONTROLS[4].CnV = modValue(motor_frequency) * duty_cycle / 100;
}

void movePWM0_CH5(int duty_cycle) {
    TPM0->MOD = modValue(motor_frequency);
    TPM0->CONTROLS[5].CnV = modValue(motor_frequency) * duty_cycle / 100;
}

void generateSound(int freq) {
    // 0 means silence. The Keil build got there through a divide by zero that
    // returned 0; GCC turns that division into a trap instead.
    if (freq == 0) {
        TPM1->CONTROLS[0].CnV = 0;
        return;
    }
    TPM1->MOD = modValue(freq);
    TPM1->CONTROLS[0].CnV = modValue(freq) / 2;
}


void movePWM2_CH0(int duty_cycle) {
    TPM2->MOD = modValue(motor_frequency);
    TPM2->CONTROLS[0].CnV = modValue(motor_frequency) * duty_cycle / 100;
}

void movePWM2_CH1(int duty_cycle) {
    TPM2->MOD = modValue(motor_frequency);
    TPM2->CONTROLS[1].CnV = modValue(motor_frequency) * duty_cycle / 100;
}

// Need to be higher priority than normal tone
osThreadAttr_t finish_attr = {
        .priority = osPriorityNormal1
};

// Everything else is secondary to car movement
osThreadAttr_t wheels_attr = {
        .priority = osPriorityHigh
};

// Need to preempt LED threads
osThreadAttr_t main_attr = {
        .priority = osPriorityNormal2
};


void connected_tone_thread(void *argument) {
    //...
    int i = 0;
    for (;;) {
        // connected only after both connecting tone and green led flashed twice!
        osMutexAcquire(buzzerMutex, osWaitForever);

        i = (i + 1) % 11;
        generateSound(melody_connected[i]);
        osDelay(1000);

        osMutexRelease(buzzerMutex);
    }
}

void finish_tone_thread(void *argument) {
    //...
    for (;;) {
        osThreadFlagsWait(0x0001, osFlagsWaitAny, osWaitForever);
        osMutexAcquire(buzzerMutex, osWaitForever);

        generateSound(0);
        osDelay(500);
        for (int i = 0; i < 2; i++) {
            generateSound(melody_finish[i]);
            osDelay(500);
        }
        generateSound(0);
        osDelay(500);

        osMutexRelease(buzzerMutex);
    }
}

void green_thread(void *argument) {
    //...
    int i = 0;
    for (;;) {
        if (osEventFlagsGet(moving_flag) == 0x0000001) {
            led_control(Green, led_off);
            osDelay(1000);
            i = (i + 1) % 8;
            green_LED_PT[i]->PSOR = MASK(green_LED[i]);
            osDelay(1000);
        } else {
            // always on
            led_control(Green, led_on);
        }
    }
}

void red_thread(void *argument) {
    // ...
    uint32_t delay;
    for (;;) {
        if (osEventFlagsGet(moving_flag) == 0x0000001) {
            delay = 500;
        } else {
            delay = 250;
        }
        led_control(Red, led_on);
        osDelay(delay);
        led_control(Red, led_off);
        osDelay(delay);
    }
}

void connecting_tone_thread(void *argument) {
    //...
    for (;;) {
        osThreadFlagsWait(0x0001, osFlagsWaitAny, osWaitForever);

        osMutexAcquire(buzzerMutex, osWaitForever);

        // total 2 * 1750 + 500 = 4000 ticks
        for (int i = 0; i < 2; i++) {
            generateSound(melody_connecting[i]);
            osDelay(1750);
        }
        generateSound(0);
        osDelay(500);

        osMutexRelease(buzzerMutex);

        // Set up the threads in connected state and terminate itself
        osThreadNew(connected_tone_thread, NULL, NULL);
        finish_tone_flag = osThreadNew(finish_tone_thread, NULL, &finish_attr);
        osThreadTerminate(osThreadGetId());
    }
}


void connecting_flash_thread(void *argument) {
    //...
    for (;;) {
        osThreadFlagsWait(0x0001, osFlagsWaitAny, osWaitForever);

        // flash twice, total 2 * 2 * 1000 = 4000 ticks
        for (int i = 0; i < 2; i++) {
            led_control(Green, led_on);
            osDelay(1000);
            led_control(Green, led_off);
            osDelay(1000);
        }

        // Set up the threads in connected state and terminate itself
        osThreadNew(red_thread, NULL, NULL);
        osThreadNew(green_thread, NULL, NULL);
        osThreadTerminate(osThreadGetId());
    }
}

void wheel_control_thread(void *argument) {
    //...

    for (;;) {
        osSemaphoreAcquire(mySem_Wheels, osWaitForever);
        if (osThreadFlagsGet() & 0x0001) {
            osThreadFlagsClear(0x0001);

            //Right drive (Back)
            movePWM0_CH2(0);
            movePWM0_CH5(0);
            //Right Drive(Front)
            movePWM0_CH3(r);
            movePWM0_CH1(r);
        } else if (osThreadFlagsGet() & 0x0002) {
            osThreadFlagsClear(0x0002);

            //Right drive (Back)
            movePWM0_CH2(r);
            movePWM0_CH5(r);
            //Right Drive(Front)
            movePWM0_CH3(0);
            movePWM0_CH1(0);
        }

        if (osThreadFlagsGet() & 0x0004) {
            osThreadFlagsClear(0x0004);

            // move
            //Left Drive
            movePWM2_CH1(l);
            movePWM0_CH0(l);
            // left drive
            movePWM2_CH0(0);
            movePWM0_CH4(0);
        } else if (osThreadFlagsGet() & 0x0008) {
            osThreadFlagsClear(0x0008);

            //Left Drive
            movePWM2_CH1(0);
            movePWM0_CH0(0);
            // left drive
            movePWM2_CH0(l);
            movePWM0_CH4(l);
        }
    }
}

void app_main(void *argument) {

    // ...
    myDataPkt myRXData;
    uint8_t x;
    uint8_t y;
    for (;;) {
        osThreadFlagsWait(0x0001, osFlagsWaitAny, osWaitForever);
        osMessageQueueGet(coordMsg, &myRXData, NULL, osWaitForever);
				x = myRXData.x;
				y = myRXData.y;
        if (x == 0x00) {
            osThreadFlagsSet(connecting_tone_flag, 0x0001);
            osThreadFlagsSet(connecting_flash_flag, 0x0001);
        } else if (x == 0x01) {
            // press music icon to play finish tone
            osThreadFlagsSet(finish_tone_flag, 0x0001);
        } else {

            l = 1;
            r = 1;
            // Start of Wheel_control
            if (x > 0x71 && x < 0x8F) {
                l = 0;
            }
            if (y > 0x71 && y < 0x8F) {
                r = 0;
            }

            if (l == 0 && r == 0) {
                osEventFlagsClear(moving_flag, 0x0000001);
                osThreadFlagsSet(wheel_control_flag, 0x0001 | 0x0004);
            } else {
                osEventFlagsSet(moving_flag, 0x0000001);
                if (r == 1) {
                    //for Right
                    if (y > 128) {
                        r = y - 128;
                        r = r / 2;
                        osThreadFlagsSet(wheel_control_flag, 0x0001);
                    } else {
                        r = 128 - y;
                        r = r / 2;
                        osThreadFlagsSet(wheel_control_flag, 0x0002);
                    }
                }

                if (l == 1) {
                    //for left
                    if (x > 128) {
                        l = x - 128;
                        l = l / 2;
                        osThreadFlagsSet(wheel_control_flag, 0x0004);
                    } else {
                        l = 128 - x;
                        l = l / 2;
                        osThreadFlagsSet(wheel_control_flag, 0x0008);
                    }
                }
            }
            osSemaphoreRelease(mySem_Wheels);
        }


    }
}

int main(void) {

    // System Initialization (Zephyr has already set the clocks: 48 MHz core, 24 MHz bus)
    initGPIO();
    initPWM();

    // No osKernelInitialize()/osKernelStart(): the Zephyr kernel is already running here.
    // main() has a higher priority than every thread below, so none of them runs before it returns.

    moving_flag = osEventFlagsNew(NULL);

    // mutexes
    buzzerMutex = osMutexNew(NULL);

    // semaphore
    mySem_Wheels = osSemaphoreNew(MSG_COUNT, 0, NULL);

    // message
    coordMsg = osMessageQueueNew(MSG_COUNT, sizeof(myDataPkt), NULL);

    // initial buzzer thread
    connecting_tone_flag = osThreadNew(connecting_tone_thread, NULL, NULL);

    // initial LED thread
    connecting_flash_flag = osThreadNew(connecting_flash_thread, NULL, NULL);

    // wheels thread
    wheel_control_flag = osThreadNew(wheel_control_thread, NULL, &wheels_attr);

    main_flag = osThreadNew(app_main, NULL, &main_attr);    // Create application main thread

    // Last: the UART1 ISR uses coordMsg and main_flag, so both must exist before RX interrupts are on
    initUART1(BAUD_RATE);

    return 0;
}
