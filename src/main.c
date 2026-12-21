/*
 * CG2271 mini project, ported from Keil RTX5 to Zephyr.
 *
 * The threads, delays, mutex, semaphore, message queue and events use the
 * Zephyr kernel API. UART1, the LEDs and the PWM outputs are handled by
 * Zephyr's UART, GPIO and PWM drivers. The pins are described in
 * boards/frdm_kl25z.overlay.
 */

#include <zephyr/kernel.h>
#include <zephyr/device.h>
#include <zephyr/drivers/gpio.h>
#include <zephyr/drivers/pwm.h>
#include <zephyr/drivers/uart.h>

#define MSG_COUNT 1

#define NUM_LEDS 8 // per row

// The LED pins are listed in boards/frdm_kl25z.overlay, in the order they are lit:
// red   PTC11, PTC10, PTC6, PTC5, PTC4, PTC3, PTC0, PTC7
// green PTC9, PTC8, PTA5, PTA4, PTA12, PTD4, PTA2, PTA1
#define USER_NODE DT_PATH(zephyr_user)

// The PWM pins are listed in boards/frdm_kl25z.overlay, named by timer channel:
// buzzer            PTB0  -> TPM1_CH0
// left front wheel  PTB2  -> TPM2_CH0, PTB3  -> TPM2_CH1
// right front wheel PTE29 -> TPM0_CH2, PTE30 -> TPM0_CH3
// left back wheel   PTE31 -> TPM0_CH4, PTC1  -> TPM0_CH0
// right back wheel  PTC2  -> TPM0_CH1, PTD5  -> TPM0_CH5

// UART1: RX on Port E Pin 1 at 9600 baud, set in boards/frdm_kl25z.overlay
static const struct device *const uart1_dev = DEVICE_DT_GET(DT_NODELABEL(uart1));

#define c 261
#define d 294
#define e 329
#define f 349
#define g 392
#define a 440
#define b 493
#define C 523


// Bit 0 is set while the car is moving. The LED threads read it.
K_EVENT_DEFINE(moving_flag);

// One event object per thread that is sent flags. Other threads and the UART1
// interrupt post bits to it; only the owning thread waits on it or clears it.
K_EVENT_DEFINE(finish_tone_flag);
K_EVENT_DEFINE(connecting_tone_flag);
K_EVENT_DEFINE(connecting_flash_flag);
K_EVENT_DEFINE(main_flag);
K_EVENT_DEFINE(wheel_control_flag);

// Only one thread at a time may use the buzzer
K_MUTEX_DEFINE(buzzerMutex);

// Given once per wheel command; starts at 0, limit MSG_COUNT
K_SEM_DEFINE(mySem_Wheels, 0, MSG_COUNT);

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

// One packet deep. The UART1 interrupt puts, app_main gets.
K_MSGQ_DEFINE(coordMsg, sizeof(myDataPkt), MSG_COUNT, 1);


// can avoid two different functions for red LED since only delay changes
volatile uint32_t motor_frequency = 250;
volatile uint8_t r = 0;//myRXData.x - 110 ;
volatile uint8_t l = 0; //(myRXData.y - 110);

int melody_connecting[] = {a, g};
int melody_connected[] = {C, b, g, C, b, e, C, c, g, a, C};
int melody_finish[] = {g, a};

static const struct gpio_dt_spec red_LED[] = {
        DT_FOREACH_PROP_ELEM_SEP(USER_NODE, red_gpios, GPIO_DT_SPEC_GET_BY_IDX, (,))
};
static const struct gpio_dt_spec green_LED[] = {
        DT_FOREACH_PROP_ELEM_SEP(USER_NODE, green_gpios, GPIO_DT_SPEC_GET_BY_IDX, (,))
};

BUILD_ASSERT(ARRAY_SIZE(red_LED) == NUM_LEDS, "the overlay must list 8 red LEDs");
BUILD_ASSERT(ARRAY_SIZE(green_LED) == NUM_LEDS, "the overlay must list 8 green LEDs");

static const struct pwm_dt_spec pwm0_ch[] = {
        PWM_DT_SPEC_GET_BY_NAME(USER_NODE, tpm0_ch0),
        PWM_DT_SPEC_GET_BY_NAME(USER_NODE, tpm0_ch1),
        PWM_DT_SPEC_GET_BY_NAME(USER_NODE, tpm0_ch2),
        PWM_DT_SPEC_GET_BY_NAME(USER_NODE, tpm0_ch3),
        PWM_DT_SPEC_GET_BY_NAME(USER_NODE, tpm0_ch4),
        PWM_DT_SPEC_GET_BY_NAME(USER_NODE, tpm0_ch5),
};
static const struct pwm_dt_spec pwm2_ch[] = {
        PWM_DT_SPEC_GET_BY_NAME(USER_NODE, tpm2_ch0),
        PWM_DT_SPEC_GET_BY_NAME(USER_NODE, tpm2_ch1),
};
static const struct pwm_dt_spec buzzer_pwm = PWM_DT_SPEC_GET_BY_NAME(USER_NODE, buzzer);

// Last period given to the buzzer, in timer counts. Silence keeps it and sets the pulse to 0.
static uint32_t buzzer_period;

// The GPIO driver sets the port clock, the pin mux and the direction. All LEDs start off.
void initGPIO(void) {
    // First row
    for (int i = 0; i < NUM_LEDS; i++) {
        if (!gpio_is_ready_dt(&red_LED[i])) {
            return;
        }
        gpio_pin_configure_dt(&red_LED[i], GPIO_OUTPUT_INACTIVE);
    }

    // Second row
    for (int i = 0; i < NUM_LEDS; i++) {
        if (!gpio_is_ready_dt(&green_LED[i])) {
            return;
        }
        gpio_pin_configure_dt(&green_LED[i], GPIO_OUTPUT_INACTIVE);
    }
}

// Called by Zephyr's UART driver from the UART1 interrupt
void uart1_isr(const struct device *dev, void *user_data) {
    uint8_t byte;

    uart_irq_update(dev);

    while (uart_irq_rx_ready(dev)) {
        if (uart_fifo_read(dev, &byte, 1) != 1) {
            break;
        }
#if defined(CONFIG_CAR_PROTOCOL_BUTTONS)
        // Variant C: each byte is one complete command code.
        myDataPkt myData;
        myData.x = byte;
        myData.y = 0;
        // Known bug: k_msgq_put(K_NO_WAIT) on the depth-1 queue fails but k_event_post still fires.
        k_msgq_put(&coordMsg, &myData, K_NO_WAIT);
        k_event_post(&main_flag, 0x0001);
#else
        rx_data = byte;

        if (has_prev == 1) {
            has_prev = 0;
            myDataPkt myData;
            myData.x = prev_num;
            myData.y = rx_data;

            // Known bug: k_msgq_put(K_NO_WAIT) on the depth-1 queue fails but k_event_post still fires.
            k_msgq_put(&coordMsg, &myData, K_NO_WAIT);
            k_event_post(&main_flag, 0x0001);

        } else {
            prev_num = rx_data;
            has_prev = 1;
        }
#endif
    }
}

// The driver has already set the clock gate, pin, baud rate and frame format
// from the devicetree. Only reception by interrupt is left to turn on.
void initUART1(void) {
    unsigned char stale;

    if (!device_is_ready(uart1_dev)) {
        return;
    }

    if (uart_irq_callback_user_data_set(uart1_dev, uart1_isr, NULL) != 0) {
        return;
    }

    // The driver turns the receiver on at boot, where the old code turned it on here.
    // Drop anything received before now, so a stale byte cannot be taken as half a packet.
    while (uart_poll_in(uart1_dev, &stale) == 0) {
    }

    uart_irq_rx_enable(uart1_dev);
}

// flash entire rows
void led_control(enum color_t color, enum state_t state) {
    const struct gpio_dt_spec *row = (color == Red) ? red_LED : green_LED;

    for (int i = 0; i < NUM_LEDS; i++) {
        gpio_pin_set_dt(&row[i], state == led_on);
    }
}

//modValue(pwm, freq) calculates the required MOD value for a given frequency, freq.
int modValue(const struct pwm_dt_spec *pwm, int freq) {
    uint64_t counts_per_sec;

    // The timer clock after prescaling by 128. The driver reports it from the
    // devicetree: 48 MHz / 128 = 375000, the constant the register code used.
    if (pwm_get_cycles_per_sec(pwm->dev, pwm->channel, &counts_per_sec) != 0) {
        return 0;
    }
    return ((uint32_t) counts_per_sec / freq) - 1;
}

// The driver writes these two counts to MOD and CnV, as the register code did
void movePWM(const struct pwm_dt_spec *pwm, int duty_cycle) {
    int mod = modValue(pwm, motor_frequency);

    pwm_set_cycles(pwm->dev, pwm->channel, mod, mod * duty_cycle / 100, pwm->flags);
}

void movePWM0_CH0(int duty_cycle) {
    movePWM(&pwm0_ch[0], duty_cycle);
}

void movePWM0_CH1(int duty_cycle) {
    movePWM(&pwm0_ch[1], duty_cycle);
}

void movePWM0_CH2(int duty_cycle) {
    movePWM(&pwm0_ch[2], duty_cycle);
}

void movePWM0_CH3(int duty_cycle) {
    movePWM(&pwm0_ch[3], duty_cycle);
}

void movePWM0_CH4(int duty_cycle) {
    movePWM(&pwm0_ch[4], duty_cycle);
}

void movePWM0_CH5(int duty_cycle) {
    movePWM(&pwm0_ch[5], duty_cycle);
}

void generateSound(int freq) {
    // 0 means silence: keep the period and set the pulse to 0. A period of 0 is
    // not valid, and dividing by a frequency of 0 traps.
    if (freq == 0) {
        pwm_set_cycles(buzzer_pwm.dev, buzzer_pwm.channel, buzzer_period, 0, buzzer_pwm.flags);
        return;
    }
    buzzer_period = modValue(&buzzer_pwm, freq);
    pwm_set_cycles(buzzer_pwm.dev, buzzer_pwm.channel, buzzer_period, buzzer_period / 2, buzzer_pwm.flags);
}


void movePWM2_CH0(int duty_cycle) {
    movePWM(&pwm2_ch[0], duty_cycle);
}

void movePWM2_CH1(int duty_cycle) {
    movePWM(&pwm2_ch[1], duty_cycle);
}

// The driver sets the clock gates, the pin mux and the prescaler from the devicetree.
// Start every output at 0% duty, so the motor and buzzer pins are driven low from
// the start, as they were when the register code set every CnV to 0.
void initPWM(void) {
    for (int i = 0; i < ARRAY_SIZE(pwm0_ch); i++) {
        if (!pwm_is_ready_dt(&pwm0_ch[i])) {
            return;
        }
        movePWM(&pwm0_ch[i], 0);
    }

    for (int i = 0; i < ARRAY_SIZE(pwm2_ch); i++) {
        if (!pwm_is_ready_dt(&pwm2_ch[i])) {
            return;
        }
        movePWM(&pwm2_ch[i], 0);
    }

    if (!pwm_is_ready_dt(&buzzer_pwm)) {
        return;
    }
    buzzer_period = modValue(&buzzer_pwm, a);
    generateSound(0);
}

// Every thread has its own 512-byte stack
#define THREAD_STACK_SIZE 512

// Thread priorities. In Zephyr a lower number is a higher priority.
// Everything else is secondary to car movement
#define WHEELS_PRIORITY 1
// Need to preempt LED threads
#define MAIN_PRIORITY 2
// Need to be higher priority than normal tone
#define FINISH_PRIORITY 3
// The other five threads share one priority and take turns (time slicing)
#define NORMAL_PRIORITY 4

void connected_tone_thread(void *argument, void *unused2, void *unused3);
void finish_tone_thread(void *argument, void *unused2, void *unused3);
void green_thread(void *argument, void *unused2, void *unused3);
void red_thread(void *argument, void *unused2, void *unused3);
void connecting_tone_thread(void *argument, void *unused2, void *unused3);
void connecting_flash_thread(void *argument, void *unused2, void *unused3);
void wheel_control_thread(void *argument, void *unused2, void *unused3);
void app_main(void *argument, void *unused2, void *unused3);

// No thread starts by itself (SYS_FOREVER_MS). main() starts the first four with
// k_thread_start(); the two connecting threads start the other four when they finish.
K_THREAD_DEFINE(connecting_tone_tid, THREAD_STACK_SIZE, connecting_tone_thread, NULL, NULL, NULL,
                NORMAL_PRIORITY, 0, SYS_FOREVER_MS);
K_THREAD_DEFINE(connecting_flash_tid, THREAD_STACK_SIZE, connecting_flash_thread, NULL, NULL, NULL,
                NORMAL_PRIORITY, 0, SYS_FOREVER_MS);
K_THREAD_DEFINE(wheel_control_tid, THREAD_STACK_SIZE, wheel_control_thread, NULL, NULL, NULL,
                WHEELS_PRIORITY, 0, SYS_FOREVER_MS);
K_THREAD_DEFINE(app_main_tid, THREAD_STACK_SIZE, app_main, NULL, NULL, NULL,
                MAIN_PRIORITY, 0, SYS_FOREVER_MS);
K_THREAD_DEFINE(connected_tone_tid, THREAD_STACK_SIZE, connected_tone_thread, NULL, NULL, NULL,
                NORMAL_PRIORITY, 0, SYS_FOREVER_MS);
K_THREAD_DEFINE(finish_tone_tid, THREAD_STACK_SIZE, finish_tone_thread, NULL, NULL, NULL,
                FINISH_PRIORITY, 0, SYS_FOREVER_MS);
K_THREAD_DEFINE(red_tid, THREAD_STACK_SIZE, red_thread, NULL, NULL, NULL,
                NORMAL_PRIORITY, 0, SYS_FOREVER_MS);
K_THREAD_DEFINE(green_tid, THREAD_STACK_SIZE, green_thread, NULL, NULL, NULL,
                NORMAL_PRIORITY, 0, SYS_FOREVER_MS);


void connected_tone_thread(void *argument, void *unused2, void *unused3) {
    //...
    int i = 0;
    for (;;) {
        // connected only after both connecting tone and green led flashed twice!
        k_mutex_lock(&buzzerMutex, K_FOREVER);

        i = (i + 1) % 11;
        generateSound(melody_connected[i]);
        k_msleep(1000);

        k_mutex_unlock(&buzzerMutex);
    }
}

void finish_tone_thread(void *argument, void *unused2, void *unused3) {
    //...
    for (;;) {
        k_event_wait_safe(&finish_tone_flag, 0x0001, false, K_FOREVER);
        k_mutex_lock(&buzzerMutex, K_FOREVER);

        generateSound(0);
        k_msleep(500);
        for (int i = 0; i < 2; i++) {
            generateSound(melody_finish[i]);
            k_msleep(500);
        }
        generateSound(0);
        k_msleep(500);

        k_mutex_unlock(&buzzerMutex);
    }
}

void green_thread(void *argument, void *unused2, void *unused3) {
    //...
    int i = 0;
    for (;;) {
        if (k_event_test(&moving_flag, 0x0000001) == 0x0000001) {
            led_control(Green, led_off);
            k_msleep(1000);
            i = (i + 1) % 8;
            gpio_pin_set_dt(&green_LED[i], 1);
            k_msleep(1000);
        } else {
            // always on
            led_control(Green, led_on);
        }
    }
}

void red_thread(void *argument, void *unused2, void *unused3) {
    // ...
    uint32_t delay;
    for (;;) {
        if (k_event_test(&moving_flag, 0x0000001) == 0x0000001) {
            delay = 500;
        } else {
            delay = 250;
        }
        led_control(Red, led_on);
        k_msleep(delay);
        led_control(Red, led_off);
        k_msleep(delay);
    }
}

void connecting_tone_thread(void *argument, void *unused2, void *unused3) {
    //...
    for (;;) {
        k_event_wait_safe(&connecting_tone_flag, 0x0001, false, K_FOREVER);

        k_mutex_lock(&buzzerMutex, K_FOREVER);

        // total 2 * 1750 + 500 = 4000 ticks
        for (int i = 0; i < 2; i++) {
            generateSound(melody_connecting[i]);
            k_msleep(1750);
        }
        generateSound(0);
        k_msleep(500);

        k_mutex_unlock(&buzzerMutex);

        // Set up the threads in connected state and terminate itself
        k_thread_start(connected_tone_tid);
        // A finish-tone request sent before this point is dropped, as it was
        // when the finish tone thread did not exist yet.
        k_event_clear(&finish_tone_flag, 0x0001);
        k_thread_start(finish_tone_tid);
        return;
    }
}


void connecting_flash_thread(void *argument, void *unused2, void *unused3) {
    //...
    for (;;) {
        k_event_wait_safe(&connecting_flash_flag, 0x0001, false, K_FOREVER);

        // flash twice, total 2 * 2 * 1000 = 4000 ticks
        for (int i = 0; i < 2; i++) {
            led_control(Green, led_on);
            k_msleep(1000);
            led_control(Green, led_off);
            k_msleep(1000);
        }

        // Set up the threads in connected state and terminate itself
        k_thread_start(red_tid);
        k_thread_start(green_tid);
        return;
    }
}

void wheel_control_thread(void *argument, void *unused2, void *unused3) {
    //...

    for (;;) {
        k_sem_take(&mySem_Wheels, K_FOREVER);
        if (k_event_test(&wheel_control_flag, 0x0001)) {
            k_event_clear(&wheel_control_flag, 0x0001);

            //Right drive (Back)
            movePWM0_CH2(0);
            movePWM0_CH5(0);
            //Right Drive(Front)
            movePWM0_CH3(r);
            movePWM0_CH1(r);
        } else if (k_event_test(&wheel_control_flag, 0x0002)) {
            k_event_clear(&wheel_control_flag, 0x0002);

            //Right drive (Back)
            movePWM0_CH2(r);
            movePWM0_CH5(r);
            //Right Drive(Front)
            movePWM0_CH3(0);
            movePWM0_CH1(0);
        }

        if (k_event_test(&wheel_control_flag, 0x0004)) {
            k_event_clear(&wheel_control_flag, 0x0004);

            // move
            //Left Drive
            movePWM2_CH1(l);
            movePWM0_CH0(l);
            // left drive
            movePWM2_CH0(0);
            movePWM0_CH4(0);
        } else if (k_event_test(&wheel_control_flag, 0x0008)) {
            k_event_clear(&wheel_control_flag, 0x0008);

            //Left Drive
            movePWM2_CH1(0);
            movePWM0_CH0(0);
            // left drive
            movePWM2_CH0(l);
            movePWM0_CH4(l);
        }
    }
}

#if defined(CONFIG_CAR_PROTOCOL_BUTTONS)
// Variant C button commands: forward/back at one duty, left/right as
// steering arcs (one wheel duty-delta, the other duty+delta).
#define BUTTON_FORWARD_BYTE (128 + 2 * CONFIG_CAR_PROTOCOL_BUTTON_DUTY_PERCENT)
#define BUTTON_REVERSE_BYTE (128 - 2 * CONFIG_CAR_PROTOCOL_BUTTON_DUTY_PERCENT)
#define BUTTON_SLOW_BYTE \
    (128 + 2 * (CONFIG_CAR_PROTOCOL_BUTTON_DUTY_PERCENT - CONFIG_CAR_PROTOCOL_BUTTON_TURN_DELTA_PERCENT))
#define BUTTON_FAST_BYTE \
    (128 + 2 * (CONFIG_CAR_PROTOCOL_BUTTON_DUTY_PERCENT + CONFIG_CAR_PROTOCOL_BUTTON_TURN_DELTA_PERCENT))
#endif

/*
 * Apply a twin-slider command: x drives the left side, y the right side.
 * This is the original variant A decoder, and is also the last stage of the
 * joystick (B) and button (C) decoders.
 */
static void apply_twin_slider_command(uint8_t x, uint8_t y) {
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
        k_event_clear(&moving_flag, 0x0000001);
        k_event_post(&wheel_control_flag, 0x0001 | 0x0004);
    } else {
        k_event_post(&moving_flag, 0x0000001);
        if (r == 1) {
            //for Right
            if (y > 128) {
                r = y - 128;
                r = r / 2;
                k_event_post(&wheel_control_flag, 0x0001);
            } else {
                r = 128 - y;
                r = r / 2;
                k_event_post(&wheel_control_flag, 0x0002);
            }
        }

        if (l == 1) {
            //for left
            if (x > 128) {
                l = x - 128;
                l = l / 2;
                k_event_post(&wheel_control_flag, 0x0004);
            } else {
                l = 128 - x;
                l = l / 2;
                k_event_post(&wheel_control_flag, 0x0008);
            }
        }
    }
    k_sem_give(&mySem_Wheels);
}

void app_main(void *argument, void *unused2, void *unused3) {

    // ...
    myDataPkt myRXData;
    uint8_t x;
    uint8_t y;
    for (;;) {
        k_event_wait_safe(&main_flag, 0x0001, false, K_FOREVER);
        k_msgq_get(&coordMsg, &myRXData, K_FOREVER);
				x = myRXData.x;
				y = myRXData.y;
        if (x == 0x00) {
            k_event_post(&connecting_tone_flag, 0x0001);
            k_event_post(&connecting_flash_flag, 0x0001);
        } else if (x == 0x01) {
            // press music icon to play finish tone
            k_event_post(&finish_tone_flag, 0x0001);
        } else {
#if defined(CONFIG_CAR_PROTOCOL_BUTTONS)
            // Variant C: each received byte is one command code.
            switch (x) {
            case 0x02: // forward
                apply_twin_slider_command(BUTTON_FORWARD_BYTE, BUTTON_FORWARD_BYTE);
                break;
            case 0x03: // back
                apply_twin_slider_command(BUTTON_REVERSE_BYTE, BUTTON_REVERSE_BYTE);
                break;
            case 0x04: // left: steer left while moving (left wheel slower)
                apply_twin_slider_command(BUTTON_SLOW_BYTE, BUTTON_FAST_BYTE);
                break;
            case 0x05: // right: steer right while moving
                apply_twin_slider_command(BUTTON_FAST_BYTE, BUTTON_SLOW_BYTE);
                break;
            case 0x06: // stop
            default:   // unknown code: fail safe, stop
                apply_twin_slider_command(128, 128);
                break;
            }
#elif defined(CONFIG_CAR_PROTOCOL_JOYSTICK)
            // Variant B: x = throttle, y = turn; 128,128 = stop. Mix here.
            {
                int left = (int)x + (int)y - 128;
                int right = (int)x - (int)y + 128;

                if (left < 2) {
                    left = 2;
                } else if (left > 255) {
                    left = 255;
                }
                if (right < 2) {
                    right = 2;
                } else if (right > 255) {
                    right = 255;
                }
                apply_twin_slider_command((uint8_t)left, (uint8_t)right);
            }
#else
            apply_twin_slider_command(x, y);
#endif
        }


    }
}

int main(void) {

    // System Initialization (Zephyr has already set the clocks: 48 MHz core, 24 MHz bus)
    initGPIO();
    initPWM();

    // The Zephyr kernel is already running here.
    // main() has priority 0, higher than every thread below, so none of them runs before it returns.

    // initial buzzer thread
    k_thread_start(connecting_tone_tid);

    // initial LED thread
    k_thread_start(connecting_flash_tid);

    // wheels thread
    k_thread_start(wheel_control_tid);

    k_thread_start(app_main_tid);    // Start application main thread

    // Last: turn on RX interrupts only after the threads are started
    initUART1();

    return 0;
}
