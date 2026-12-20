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

#include <array>

#include "units.h"
#include "zpp/event.h"
#include "zpp/led.h"
#include "zpp/msgq.h"
#include "zpp/mutex.h"
#include "zpp/pwm_channel.h"
#include "zpp/semaphore.h"

using units::DutyPercent;
using units::Hertz;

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

// Note frequencies in hertz. The old single-letter macros collided with
// names used by the C++ headers.
enum class Note : uint32_t {
    c = 261,
    d = 294,
    e = 329,
    f = 349,
    g = 392,
    a = 440,
    b = 493,
    C = 523,
};

constexpr Hertz note_frequency(Note note) {
    return Hertz(static_cast<uint32_t>(note));
}

enum class LedColor {
    Red,
    Green
};

enum class LedState {
    On,
    Off
};

enum class Command {
    Connect,
    Finish,
    Drive
};

// The protocol's neutral band is kept exactly as the original car used it.
// The endpoints themselves are outside the dead zone.
constexpr uint8_t kDeadZoneLow = 0x71;
constexpr uint8_t kDeadZoneHigh = 0x8F;

constexpr bool in_dead_zone(uint8_t value) {
    return value > kDeadZoneLow && value < kDeadZoneHigh;
}

// |v - 128| / 2, the duty the original app_main computed with two branches.
constexpr uint8_t duty_percent(uint8_t value) {
    return static_cast<uint8_t>((value > 128 ? value - 128 : 128 - value) / 2);
}

constexpr bool duty_percent_range_fits() {
    for (uint32_t value = 0; value <= 0xFF; ++value) {
        if (duty_percent(static_cast<uint8_t>(value)) > DutyPercent::kMax) {
            return false;
        }
    }
    return true;
}

constexpr Command decode_command(uint8_t x, uint8_t y) {
    (void)y;
    if (x == 0x00) {
        return Command::Connect;
    }
    if (x == 0x01) {
        return Command::Finish;
    }
    return Command::Drive;
}

static_assert(kDeadZoneLow == 0x71 && kDeadZoneHigh == 0x8F,
              "the dead-zone limits are part of the protocol");
static_assert(kDeadZoneLow < kDeadZoneHigh,
              "the dead-zone limits must be in ascending order");
static_assert(!in_dead_zone(kDeadZoneLow) && in_dead_zone(kDeadZoneLow + 1) &&
                  in_dead_zone(kDeadZoneHigh - 1) && !in_dead_zone(kDeadZoneHigh),
              "the dead zone is strictly inside its two limits");
static_assert(duty_percent_range_fits(),
              "no 8-bit axis value may produce a duty above 100 percent");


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

volatile uint8_t rx_data = 0;
volatile uint8_t prev_num = 0;
volatile uint8_t has_prev = 0;

// coordinates
typedef struct {
    uint8_t x;
    uint8_t y;
} myDataPkt;

// One packet deep. The UART1 interrupt puts, app_main gets.
K_MSGQ_DEFINE(coordMsg,
              (zpp::MsgQueue<myDataPkt, MSG_COUNT>::kMessageSize), MSG_COUNT, 1);

static constinit const zpp::Event moving_event{moving_flag};
static constinit const zpp::Event finish_tone_event{finish_tone_flag};
static constinit const zpp::Event connecting_tone_event{connecting_tone_flag};
static constinit const zpp::Event connecting_flash_event{connecting_flash_flag};
static constinit const zpp::Event main_event{main_flag};
static constinit const zpp::Event wheel_control_event{wheel_control_flag};
static constinit const zpp::Mutex buzzer_mutex{buzzerMutex};
static constinit const zpp::Semaphore wheels_semaphore{mySem_Wheels};
static constinit const zpp::MsgQueue<myDataPkt, MSG_COUNT> coord_queue{coordMsg};


// can avoid two different functions for red LED since only delay changes
static constexpr Hertz motor_frequency{250};
volatile uint8_t r = 0;//myRXData.x - 110 ;
volatile uint8_t l = 0; //(myRXData.y - 110);

static constexpr std::array<Note, 2> melody_connecting = {Note::a, Note::g};
static constexpr std::array<Note, 11> melody_connected = {
    Note::C, Note::b, Note::g, Note::C, Note::b, Note::e,
    Note::C, Note::c, Note::g, Note::a, Note::C,
};
static constexpr std::array<Note, 2> melody_finish = {Note::g, Note::a};

// boards/frdm_kl25z.overlay selects the 48 MHz TPM counter clock and a
// prescaler of 128. That makes the PWM counter 375000 Hz, the value
// pwm_get_cycles_per_sec() reports at run time. The KL25Z TPM is 16-bit and
// the driver rejects a period of 0 or 0xFFFF, so a usable period is 1..0xFFFE.
constexpr uint32_t kPwmClockHz = 48'000'000;
constexpr uint32_t kPwmPrescaler = 128;
constexpr uint32_t kPwmCounterHz = kPwmClockHz / kPwmPrescaler;
constexpr uint32_t kPwmPeriodCeiling = 0xFFFF;

constexpr uint32_t pwm_period_at_configured_clock(Hertz frequency) {
    return kPwmCounterHz / frequency.value() - 1;
}

constexpr std::array<Note, 8> kAllNotes = {
    Note::c, Note::d, Note::e, Note::f, Note::g, Note::a, Note::b, Note::C,
};

constexpr bool all_note_periods_fit() {
    for (const Note note : kAllNotes) {
        const uint32_t period = pwm_period_at_configured_clock(note_frequency(note));
        if (period == 0 || period >= kPwmPeriodCeiling) {
            return false;
        }
    }
    return true;
}

static_assert(kPwmCounterHz == 375000,
              "the configured TPM clock and prescaler give 375000 Hz");
static_assert(all_note_periods_fit(),
              "every note's period must fit the TPM's 16-bit MOD register");
static_assert(pwm_period_at_configured_clock(motor_frequency) > 0 &&
                  pwm_period_at_configured_clock(motor_frequency) < kPwmPeriodCeiling,
              "the motor period must fit the TPM's 16-bit MOD register");

#define ZPP_LED_FROM_DT(node_id, prop, idx) \
        zpp::Led(GPIO_DT_SPEC_GET_BY_IDX(node_id, prop, idx))

static constinit const std::array<zpp::Led, NUM_LEDS> red_LED = {
        DT_FOREACH_PROP_ELEM_SEP(USER_NODE, red_gpios, ZPP_LED_FROM_DT, (,))
};
static constinit const std::array<zpp::Led, NUM_LEDS> green_LED = {
        DT_FOREACH_PROP_ELEM_SEP(USER_NODE, green_gpios, ZPP_LED_FROM_DT, (,))
};

#undef ZPP_LED_FROM_DT

BUILD_ASSERT(ARRAY_SIZE(red_LED) == NUM_LEDS, "the overlay must list 8 red LEDs");
BUILD_ASSERT(ARRAY_SIZE(green_LED) == NUM_LEDS, "the overlay must list 8 green LEDs");

static constinit const std::array<zpp::PwmChannel, 6> pwm0_ch = {
        zpp::PwmChannel(PWM_DT_SPEC_GET_BY_NAME(USER_NODE, tpm0_ch0)),
        zpp::PwmChannel(PWM_DT_SPEC_GET_BY_NAME(USER_NODE, tpm0_ch1)),
        zpp::PwmChannel(PWM_DT_SPEC_GET_BY_NAME(USER_NODE, tpm0_ch2)),
        zpp::PwmChannel(PWM_DT_SPEC_GET_BY_NAME(USER_NODE, tpm0_ch3)),
        zpp::PwmChannel(PWM_DT_SPEC_GET_BY_NAME(USER_NODE, tpm0_ch4)),
        zpp::PwmChannel(PWM_DT_SPEC_GET_BY_NAME(USER_NODE, tpm0_ch5)),
};
static constinit const std::array<zpp::PwmChannel, 2> pwm2_ch = {
        zpp::PwmChannel(PWM_DT_SPEC_GET_BY_NAME(USER_NODE, tpm2_ch0)),
        zpp::PwmChannel(PWM_DT_SPEC_GET_BY_NAME(USER_NODE, tpm2_ch1)),
};
static constinit const zpp::PwmChannel buzzer_pwm{
        PWM_DT_SPEC_GET_BY_NAME(USER_NODE, buzzer)};

// Last period given to the buzzer, in timer counts. Silence keeps it and sets the pulse to 0.
static uint32_t buzzer_period;

// The GPIO driver sets the port clock, the pin mux and the direction. All LEDs start off.
void initGPIO(void) {
    // First row
    for (size_t i = 0; i < red_LED.size(); i++) {
        if (!red_LED[i].is_ready()) {
            return;
        }
        red_LED[i].configure_inactive();
    }

    // Second row
    for (size_t i = 0; i < green_LED.size(); i++) {
        if (!green_LED[i].is_ready()) {
            return;
        }
        green_LED[i].configure_inactive();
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
        rx_data = byte;

        if (has_prev == 1) {
            has_prev = 0;
            myDataPkt myData;
            myData.x = prev_num;
            myData.y = rx_data;

            coord_queue.try_put(myData);
            main_event.post(0x0001);

        } else {
            prev_num = rx_data;
            has_prev = 1;
        }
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
void led_control(LedColor color, LedState state) {
    const auto &row = (color == LedColor::Red) ? red_LED : green_LED;

    for (size_t i = 0; i < row.size(); i++) {
        row[i].set(state == LedState::On);
    }
}

// The driver writes these two counts to MOD and CnV, as the register code did
void movePWM(const zpp::PwmChannel &pwm, DutyPercent duty_cycle) {
    pwm.set_duty(motor_frequency, duty_cycle);
}

void movePWM0_CH0(DutyPercent duty_cycle) {
    movePWM(pwm0_ch[0], duty_cycle);
}

void movePWM0_CH1(DutyPercent duty_cycle) {
    movePWM(pwm0_ch[1], duty_cycle);
}

void movePWM0_CH2(DutyPercent duty_cycle) {
    movePWM(pwm0_ch[2], duty_cycle);
}

void movePWM0_CH3(DutyPercent duty_cycle) {
    movePWM(pwm0_ch[3], duty_cycle);
}

void movePWM0_CH4(DutyPercent duty_cycle) {
    movePWM(pwm0_ch[4], duty_cycle);
}

void movePWM0_CH5(DutyPercent duty_cycle) {
    movePWM(pwm0_ch[5], duty_cycle);
}

void generateSound(Hertz freq) {
    // 0 means silence: keep the period and set the pulse to 0. A period of 0 is
    // not valid, and dividing by a frequency of 0 traps.
    if (freq.value() == 0) {
        buzzer_pwm.set_cycles(buzzer_period, 0);
        return;
    }
    buzzer_period = buzzer_pwm.period_counts(freq);
    buzzer_pwm.set_cycles(buzzer_period, buzzer_period / 2);
}


void movePWM2_CH0(DutyPercent duty_cycle) {
    movePWM(pwm2_ch[0], duty_cycle);
}

void movePWM2_CH1(DutyPercent duty_cycle) {
    movePWM(pwm2_ch[1], duty_cycle);
}

// The driver sets the clock gates, the pin mux and the prescaler from the devicetree.
// Start every output at 0% duty, so the motor and buzzer pins are driven low from
// the start, as they were when the register code set every CnV to 0.
void initPWM(void) {
    for (size_t i = 0; i < pwm0_ch.size(); i++) {
        if (!pwm0_ch[i].is_ready()) {
            return;
        }
        movePWM(pwm0_ch[i], DutyPercent{0});
    }

    for (size_t i = 0; i < pwm2_ch.size(); i++) {
        if (!pwm2_ch[i].is_ready()) {
            return;
        }
        movePWM(pwm2_ch[i], DutyPercent{0});
    }

    if (!buzzer_pwm.is_ready()) {
        return;
    }
    buzzer_period = buzzer_pwm.period_counts(note_frequency(Note::a));
    generateSound(Hertz{0});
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
        {
            zpp::LockGuard lock(buzzer_mutex);

            i = (i + 1) % static_cast<int>(melody_connected.size());
            generateSound(note_frequency(melody_connected[i]));
            k_msleep(1000);
        }
    }
}

void finish_tone_thread(void *argument, void *unused2, void *unused3) {
    //...
    for (;;) {
        finish_tone_event.wait_safe(0x0001, false, K_FOREVER);
        {
            zpp::LockGuard lock(buzzer_mutex);

            generateSound(Hertz{0});
            k_msleep(500);
            for (size_t i = 0; i < melody_finish.size(); i++) {
                generateSound(note_frequency(melody_finish[i]));
                k_msleep(500);
            }
            generateSound(Hertz{0});
            k_msleep(500);
        }
    }
}

void green_thread(void *argument, void *unused2, void *unused3) {
    //...
    int i = 0;
    for (;;) {
        if (moving_event.test(0x0000001) == 0x0000001) {
            led_control(LedColor::Green, LedState::Off);
            k_msleep(1000);
            i = (i + 1) % 8;
            green_LED[i].set(true);
            k_msleep(1000);
        } else {
            // always on
            led_control(LedColor::Green, LedState::On);
        }
    }
}

void red_thread(void *argument, void *unused2, void *unused3) {
    // ...
    uint32_t delay;
    for (;;) {
        if (moving_event.test(0x0000001) == 0x0000001) {
            delay = 500;
        } else {
            delay = 250;
        }
        led_control(LedColor::Red, LedState::On);
        k_msleep(delay);
        led_control(LedColor::Red, LedState::Off);
        k_msleep(delay);
    }
}

void connecting_tone_thread(void *argument, void *unused2, void *unused3) {
    //...
    for (;;) {
        connecting_tone_event.wait_safe(0x0001, false, K_FOREVER);

        {
            zpp::LockGuard lock(buzzer_mutex);

            // total 2 * 1750 + 500 = 4000 ticks
            for (size_t i = 0; i < melody_connecting.size(); i++) {
                generateSound(note_frequency(melody_connecting[i]));
                k_msleep(1750);
            }
            generateSound(Hertz{0});
            k_msleep(500);
        }

        // Set up the threads in connected state and terminate itself
        k_thread_start(connected_tone_tid);
        // A finish-tone request sent before this point is dropped, as it was
        // when the finish tone thread did not exist yet.
        finish_tone_event.clear(0x0001);
        k_thread_start(finish_tone_tid);
        return;
    }
}


void connecting_flash_thread(void *argument, void *unused2, void *unused3) {
    //...
    for (;;) {
        connecting_flash_event.wait_safe(0x0001, false, K_FOREVER);

        // flash twice, total 2 * 2 * 1000 = 4000 ticks
        for (size_t i = 0; i < 2; i++) {
            led_control(LedColor::Green, LedState::On);
            k_msleep(1000);
            led_control(LedColor::Green, LedState::Off);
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
        wheels_semaphore.take(K_FOREVER);
        if (wheel_control_event.test(0x0001)) {
            wheel_control_event.clear(0x0001);

            //Right drive (Back)
            movePWM0_CH2(DutyPercent{0});
            movePWM0_CH5(DutyPercent{0});
            //Right Drive(Front)
            movePWM0_CH3(DutyPercent{r});
            movePWM0_CH1(DutyPercent{r});
        } else if (wheel_control_event.test(0x0002)) {
            wheel_control_event.clear(0x0002);

            //Right drive (Back)
            movePWM0_CH2(DutyPercent{r});
            movePWM0_CH5(DutyPercent{r});
            //Right Drive(Front)
            movePWM0_CH3(DutyPercent{0});
            movePWM0_CH1(DutyPercent{0});
        }

        if (wheel_control_event.test(0x0004)) {
            wheel_control_event.clear(0x0004);

            // move
            //Left Drive
            movePWM2_CH1(DutyPercent{l});
            movePWM0_CH0(DutyPercent{l});
            // left drive
            movePWM2_CH0(DutyPercent{0});
            movePWM0_CH4(DutyPercent{0});
        } else if (wheel_control_event.test(0x0008)) {
            wheel_control_event.clear(0x0008);

            //Left Drive
            movePWM2_CH1(DutyPercent{0});
            movePWM0_CH0(DutyPercent{0});
            // left drive
            movePWM2_CH0(DutyPercent{l});
            movePWM0_CH4(DutyPercent{l});
        }
    }
}

void app_main(void *argument, void *unused2, void *unused3) {

    // ...
    myDataPkt myRXData;
    uint8_t x;
    uint8_t y;
    for (;;) {
        main_event.wait_safe(0x0001, false, K_FOREVER);
        coord_queue.get(myRXData, K_FOREVER);
				x = myRXData.x;
				y = myRXData.y;
        const Command command = decode_command(x, y);
        if (command == Command::Connect) {
            connecting_tone_event.post(0x0001);
            connecting_flash_event.post(0x0001);
        } else if (command == Command::Finish) {
            // press music icon to play finish tone
            finish_tone_event.post(0x0001);
        } else {

            l = 1;
            r = 1;
            // Start of Wheel_control
            if (in_dead_zone(x)) {
                l = 0;
            }
            if (in_dead_zone(y)) {
                r = 0;
            }

            if (l == 0 && r == 0) {
                moving_event.clear(0x0000001);
                wheel_control_event.post(0x0001 | 0x0004);
            } else {
                moving_event.post(0x0000001);
                if (r == 1) {
                    //for Right
                    if (y > 128) {
                        r = duty_percent(y);
                        wheel_control_event.post(0x0001);
                    } else {
                        r = duty_percent(y);
                        wheel_control_event.post(0x0002);
                    }
                }

                if (l == 1) {
                    //for left
                    if (x > 128) {
                        l = duty_percent(x);
                        wheel_control_event.post(0x0004);
                    } else {
                        l = duty_percent(x);
                        wheel_control_event.post(0x0008);
                    }
                }
            }
            wheels_semaphore.give();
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
