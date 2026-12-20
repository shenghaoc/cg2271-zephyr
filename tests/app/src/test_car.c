/*
 * Tests for src/main.c on native_sim.
 *
 * Command bytes go in through the emulated UART1. The tests then read the
 * LED pins back from the emulated GPIO ports and the PWM writes from the fake
 * PWM driver, whose set_cycles calls are all logged with their time.
 *
 * main.c starts its threads once and they never stop, so the suite is one
 * timeline: the tests run in name order and each one starts where the one
 * before left the car.
 */

#include <zephyr/kernel.h>
#include <zephyr/ztest.h>
#include <zephyr/drivers/gpio.h>
#include <zephyr/drivers/gpio/gpio_emul.h>
#include <zephyr/drivers/pwm.h>
#include <zephyr/drivers/pwm/pwm_fake.h>
#include <zephyr/drivers/serial/uart_emul.h>
#include <zephyr/debug/thread_analyzer.h>
#include <zephyr/fff.h>

DEFINE_FFF_GLOBALS;

/* main.c, built with its main() renamed (see CMakeLists.txt) */
int car_main(void);
extern const k_tid_t connecting_tone_tid, connecting_flash_tid, wheel_control_tid, app_main_tid,
	connected_tone_tid, finish_tone_tid, red_tid, green_tid;
extern struct k_event moving_flag;

/* The same devicetree lists that main.c reads (boards/native_sim.overlay) */
#define USER_NODE DT_PATH(zephyr_user)

static const struct gpio_dt_spec red_led[] = {
	DT_FOREACH_PROP_ELEM_SEP(USER_NODE, red_gpios, GPIO_DT_SPEC_GET_BY_IDX, (,))
};
static const struct gpio_dt_spec green_led[] = {
	DT_FOREACH_PROP_ELEM_SEP(USER_NODE, green_gpios, GPIO_DT_SPEC_GET_BY_IDX, (,))
};

static const struct device *const uart1 = DEVICE_DT_GET(DT_NODELABEL(uart1));
static const struct device *const tpm0 = DEVICE_DT_GET(DT_NODELABEL(tpm0));
static const struct device *const tpm1 = DEVICE_DT_GET(DT_NODELABEL(tpm1));
static const struct device *const tpm2 = DEVICE_DT_GET(DT_NODELABEL(tpm2));

/*
 * Expected timer counts. The fake timers count at 375000 Hz, the KL25Z's
 * 48 MHz / 128, so modValue() gives the same numbers as on the board.
 */
#define MOTOR_MOD 1499u /* 375000 / 250 - 1 */
#define DUTY(pct) (MOTOR_MOD * (pct) / 100u)
#define TONE_MOD(hz) (375000u / (hz) - 1u)

#define NOTE_C 261
#define NOTE_E 329
#define NOTE_G 392
#define NOTE_A 440
#define NOTE_B 493
#define NOTE_HIGH_C 523

/* ---- PWM write log ---------------------------------------------------- */

/*
 * Small enough for a 16 KB part (the whole suite makes about 70 writes):
 * the timer is stored as 0, 1, 2 for tpm0..tpm2.
 */
struct pwm_call {
	uint8_t tpm;
	uint8_t channel;
	uint16_t period;
	uint16_t pulse;
	int32_t ms;
};

static struct pwm_call calls[104];
static size_t n_calls;
static bool log_full;

static int tpm_index(const struct device *dev)
{
	return dev == tpm0 ? 0 : dev == tpm1 ? 1 : dev == tpm2 ? 2 : -1;
}

static int record_set_cycles(const struct device *dev, uint32_t channel, uint32_t period,
			     uint32_t pulse, pwm_flags_t flags)
{
	ARG_UNUSED(flags);
	unsigned int key = irq_lock();

	if (n_calls < ARRAY_SIZE(calls)) {
		calls[n_calls++] = (struct pwm_call){
			.tpm = tpm_index(dev),
			.channel = channel,
			.period = period,
			.pulse = pulse,
			.ms = k_uptime_get_32(),
		};
	} else {
		log_full = true;
	}
	irq_unlock(key);
	return 0;
}

/* Last write to one channel */
static const struct pwm_call *last_call(const struct device *dev, uint32_t channel)
{
	zassert_false(log_full, "PWM log full");
	for (size_t i = n_calls; i > 0; i--) {
		if (calls[i - 1].tpm == tpm_index(dev) && calls[i - 1].channel == channel) {
			return &calls[i - 1];
		}
	}
	return NULL;
}

static void assert_pwm(const struct device *dev, uint32_t channel, uint32_t period,
		       uint32_t pulse, const char *what)
{
	const struct pwm_call *call = last_call(dev, channel);

	zassert_not_null(call, "%s: %s ch%u never written", what, dev->name, channel);
	zassert_equal(call->period, period, "%s: %s ch%u period %u, expected %u", what,
		      dev->name, channel, call->period, period);
	zassert_equal(call->pulse, pulse, "%s: %s ch%u pulse %u, expected %u", what, dev->name,
		      channel, call->pulse, pulse);
}

/*
 * All eight motor outputs, as duty percentages, in main.c's naming:
 * right back  TPM0_CH2, TPM0_CH5   right front TPM0_CH3, TPM0_CH1
 * left        TPM2_CH1, TPM0_CH0 (forward)  TPM2_CH0, TPM0_CH4 (reverse)
 */
struct wheels {
	uint32_t right_back; /* TPM0_CH2 and TPM0_CH5 */
	uint32_t right_front; /* TPM0_CH3 and TPM0_CH1 */
	uint32_t left_fwd; /* TPM2_CH1 and TPM0_CH0 */
	uint32_t left_rev; /* TPM2_CH0 and TPM0_CH4 */
};

static void assert_wheels(struct wheels w, const char *what)
{
	assert_pwm(tpm0, 2, MOTOR_MOD, DUTY(w.right_back), what);
	assert_pwm(tpm0, 5, MOTOR_MOD, DUTY(w.right_back), what);
	assert_pwm(tpm0, 3, MOTOR_MOD, DUTY(w.right_front), what);
	assert_pwm(tpm0, 1, MOTOR_MOD, DUTY(w.right_front), what);
	assert_pwm(tpm2, 1, MOTOR_MOD, DUTY(w.left_fwd), what);
	assert_pwm(tpm0, 0, MOTOR_MOD, DUTY(w.left_fwd), what);
	assert_pwm(tpm2, 0, MOTOR_MOD, DUTY(w.left_rev), what);
	assert_pwm(tpm0, 4, MOTOR_MOD, DUTY(w.left_rev), what);
}

static void assert_buzzer(uint32_t period, uint32_t pulse, const char *what)
{
	assert_pwm(tpm1, 0, period, pulse, what);
}

static void assert_tone(int hz, const char *what)
{
	assert_buzzer(TONE_MOD(hz), TONE_MOD(hz) / 2, what);
}

/* ---- LEDs ------------------------------------------------------------- */

/* Bit i set: LED i of the row is lit */
static uint8_t row_bits(const struct gpio_dt_spec *row)
{
	uint8_t bits = 0;

	for (int i = 0; i < 8; i++) {
		int v = gpio_emul_output_get_dt(&row[i]);

		zassert_true(v >= 0, "cannot read %s pin %u", row[i].port->name, row[i].pin);
		bits |= (v ? 1u : 0u) << i;
	}
	return bits;
}

#define assert_red(bits, what)                                                                 \
	zassert_equal(row_bits(red_led), (bits), "%s: red row 0x%02x, expected 0x%02x", what,     \
		      row_bits(red_led), (bits))
#define assert_green(bits, what)                                                               \
	zassert_equal(row_bits(green_led), (bits), "%s: green row 0x%02x, expected 0x%02x",       \
		      what, row_bits(green_led), (bits))

/* ---- Commands and time ------------------------------------------------ */

static void send_bytes(const uint8_t *bytes, size_t len)
{
	zassert_equal(uart_emul_put_rx_data(uart1, bytes, len), len, "UART1 RX FIFO full");
	/* Let the emulated UART interrupt and app_main() run */
	k_sleep(K_MSEC(1));
}

/* One command: two bytes, x then y */
static void send(uint8_t x, uint8_t y)
{
	const uint8_t pkt[2] = {x, y};

	send_bytes(pkt, sizeof(pkt));
}

static int64_t t0;

static void mark(void)
{
	t0 = k_uptime_get();
}

/* Sleep until t0 + ms */
static void at(int64_t ms)
{
	k_sleep(K_TIMEOUT_ABS_MS(t0 + ms));
}

/*
 * Allowed lateness of a timed event. native_sim time is exact; QEMU runs
 * qemu_cortex_m0 on the host clock (no icount), so allow for host jitter.
 */
#define SLACK_MS (IS_ENABLED(CONFIG_QEMU_TARGET) ? 20 : 2)

static bool moving(void)
{
	return k_event_test(&moving_flag, 0x1) != 0;
}

/* ---- Suite ------------------------------------------------------------ */

static size_t boot_calls;

static void *car_setup(void)
{
	zassert_true(device_is_ready(uart1));
	zassert_true(device_is_ready(tpm0));
	zassert_true(device_is_ready(tpm1));
	zassert_true(device_is_ready(tpm2));

	fake_pwm_set_cycles_fake.custom_fake = record_set_cycles;
	/* As the kernel would call main(): from the main thread, priority 0 */
	zassert_equal(car_main(), 0);
	boot_calls = n_calls;
	return NULL;
}

static void car_before(void *fixture)
{
	ARG_UNUSED(fixture);
	/* The fake PWM's own ztest rule resets the fake before each test */
	fake_pwm_set_cycles_fake.custom_fake = record_set_cycles;
}

ZTEST_SUITE(car, NULL, car_setup, car_before, NULL, NULL);

/*
 * At boot every motor output is at 0 % of MOD 1499, the buzzer is silent at
 * the nominal 440 Hz period, every LED is off, and nothing more happens until
 * a command arrives.
 */
ZTEST(car, test_01_boot_state)
{
	zassert_equal(boot_calls, 9, "boot wrote %zu PWM channels, expected 9", boot_calls);
	assert_wheels((struct wheels){0, 0, 0, 0}, "boot");
	assert_buzzer(TONE_MOD(NOTE_A), 0, "boot");
	assert_red(0x00, "boot");
	assert_green(0x00, "boot");

	k_sleep(K_SECONDS(5));
	zassert_equal(n_calls, boot_calls, "PWM written with no command");
	assert_red(0x00, "idle before connect");
	assert_green(0x00, "idle before connect");
}

/*
 * One byte is half a command and does nothing. x = 0x00 is "connect":
 * the connecting tone (A 1750 ms, G 1750 ms, silence 500 ms) and two green
 * flashes (1 s on, 1 s off, twice) run together, then the connected threads
 * start: the connected melody, the red row blinking and the green thread.
 *
 * The car is told to drive before the flashes end. green_thread()'s
 * not-moving branch lights the row in a loop that never sleeps; on native_sim
 * simulated time only moves while the CPU idles, so that branch would stop
 * the whole simulation. See test_05.
 */
ZTEST(car, test_02_connect)
{
	const uint8_t half = 0x00;

	send_bytes(&half, 1);
	k_sleep(K_MSEC(200));
	zassert_equal(n_calls, boot_calls, "half a command wrote the PWM");
	assert_green(0x00, "after half a command");

	mark();
	send_bytes(&half, 1); /* completes 0x00 0x00 */

	at(100);
	assert_tone(NOTE_A, "connecting tone 1");
	assert_green(0xff, "first flash on");
	assert_red(0x00, "red waits for connection");

	at(1100);
	assert_green(0x00, "first flash off");

	at(1850);
	assert_tone(NOTE_G, "connecting tone 2");

	at(2100);
	assert_green(0xff, "second flash on");

	at(3100);
	assert_green(0x00, "second flash off");

	at(3600);
	assert_buzzer(TONE_MOD(NOTE_G), 0, "silence keeps the last period");
	assert_red(0x00, "red waits for connection");

	/* Full forward on both sides: the car is moving when green_thread starts */
	send(0xff, 0xff);
	zassert_true(moving(), "moving flag");

	/* connected_tone_thread starts at melody_connected[1] = B */
	at(4100);
	assert_tone(NOTE_B, "connected melody, first note");
	assert_red(0xff, "red row on once connected");
	assert_green(0x00, "moving: green row cleared");

	at(5100);
	assert_tone(NOTE_G, "connected melody, second note");
	assert_green(0x02, "moving: green LED 1 lit");
}

/*
 * Wheel commands. x drives the left side, y the right side; 0x72..0x8E is the
 * dead zone, above 128 is forward, below is reverse, and the duty is
 * |value - 128| / 2 percent of MOD 1499.
 */
ZTEST(car, test_03_drive)
{
	/* From test_02: 0xff 0xff, (255 - 128) / 2 = 63 % */
	assert_wheels((struct wheels){.right_front = 63, .left_fwd = 63}, "forward 0xff 0xff");
	zassert_equal(DUTY(63), 944);

	/* Reverse: x = 0x02 -> (128 - 2) / 2 = 63 %, y = 0x00 -> 64 % */
	send(0x02, 0x00);
	k_sleep(K_MSEC(10));
	assert_wheels((struct wheels){.right_back = 64, .left_rev = 63}, "reverse 0x02 0x00");
	zassert_true(moving());

	/* Half a command again changes nothing */
	size_t before = n_calls;
	const uint8_t x = 0xc0;
	const uint8_t y = 0x80;

	send_bytes(&x, 1);
	k_sleep(K_MSEC(50));
	for (size_t i = before; i < n_calls; i++) {
		zassert_equal(calls[i].tpm, 1, "half a command moved a wheel");
	}

	/*
	 * x = 0xc0 left forward at (192 - 128) / 2 = 32 %, y = 0x80 in the dead
	 * zone. Only the left side is written: the right side keeps the
	 * reverse 64 % from the last command, it is not stopped.
	 */
	send_bytes(&y, 1);
	k_sleep(K_MSEC(10));
	assert_wheels((struct wheels){.right_back = 64, .left_fwd = 32},
		      "left only 0xc0 0x80: right side kept");

	/* Dead zone edges: 0x71 and 0x8f are just outside it, 7 % each way */
	send(0x71, 0x8f);
	k_sleep(K_MSEC(10));
	assert_wheels((struct wheels){.right_front = 7, .left_rev = 7}, "edges 0x71 0x8f");
	zassert_equal(DUTY(7), 104);

	/* Red blinks every 500 ms while moving */
	mark();
	uint8_t first = row_bits(red_led);

	at(250);
	zassert_equal(row_bits(red_led), first, "red changed within 250 ms while moving");
	at(750);
	zassert_equal(row_bits(red_led), first ^ 0xff, "red did not toggle after 500 ms");
}

/*
 * x = 0x01 plays the finish tone: it waits for the buzzer mutex (the
 * connected melody holds it for each 1 s note), then silence 500 ms, G and A
 * 500 ms each, silence 500 ms.
 */
ZTEST(car, test_04_finish_tone)
{
	mark();
	size_t start = n_calls;
	int32_t sent = k_uptime_get_32();

	send(0x01, 0x00);
	at(3500);

	const struct pwm_call *seq[4];
	size_t n = 0;
	size_t i;

	/* The first buzzer silence after the command starts the finish tone */
	for (i = start; i < n_calls; i++) {
		if (calls[i].tpm == 1 && calls[i].pulse == 0) {
			break;
		}
	}
	zassert_true(i < n_calls, "finish tone never started");
	for (; i < n_calls && n < ARRAY_SIZE(seq); i++) {
		if (calls[i].tpm == 1) {
			seq[n++] = &calls[i];
		}
	}
	zassert_equal(n, 4, "finish tone has %zu buzzer writes, expected 4", n);

	zassert_true(seq[0]->ms - sent <= 1000 + SLACK_MS,
		     "finish tone waited %d ms for the buzzer, more than one note",
		     (int)(seq[0]->ms - sent));
	zassert_equal(seq[1]->period, TONE_MOD(NOTE_G));
	zassert_equal(seq[1]->pulse, TONE_MOD(NOTE_G) / 2);
	zassert_equal(seq[2]->period, TONE_MOD(NOTE_A));
	zassert_equal(seq[2]->pulse, TONE_MOD(NOTE_A) / 2);
	zassert_equal(seq[3]->period, TONE_MOD(NOTE_A), "silence keeps the A period");
	zassert_equal(seq[3]->pulse, 0);
	for (int k = 1; k < 4; k++) {
		int32_t gap = seq[k]->ms - seq[k - 1]->ms;

		zassert_true(gap >= 500 && gap <= 500 + SLACK_MS, "finish tone step %d took %d ms", k,
			     (int)gap);
	}

	/* The wheels did not move */
	assert_wheels((struct wheels){.right_front = 7, .left_rev = 7}, "after finish tone");
}

/*
 * Both values in the dead zone: every motor output to 0 %, moving cleared,
 * red blinks every 250 ms.
 *
 * green_thread is suspended first. With the car stopped it would loop on
 * led_control(Green, led_on) without ever sleeping (main.c, green_thread,
 * else branch); native_sim cannot advance time past such a loop. It is
 * resumed only after the car is moving again.
 */
ZTEST(car, test_05_stop)
{
	k_thread_suspend(green_tid);

	send(0x80, 0x80);
	k_sleep(K_MSEC(10));
	assert_wheels((struct wheels){0, 0, 0, 0}, "stop 0x80 0x80");
	zassert_false(moving(), "moving flag after stop");

	/*
	 * red_thread reads the moving flag once per on/off cycle, so a cycle
	 * with the 500 ms delay can still run for up to 1000 ms
	 */
	k_sleep(K_MSEC(1100));

	/* Find an edge, then check the 250 ms period on the next four */
	uint8_t prev = row_bits(red_led);
	int64_t edge = -1;

	for (int ms = 0; ms < 300; ms++) {
		k_sleep(K_MSEC(1));
		if (row_bits(red_led) != prev) {
			edge = k_uptime_get();
			break;
		}
	}
	zassert_true(edge >= 0, "red row did not blink while stopped");
	t0 = edge;
	for (int k = 0; k < 4; k++) {
		uint8_t now = row_bits(red_led);

		at(250 * k + 125);
		zassert_equal(row_bits(red_led), now, "red toggled early, half period %d", k);
		/* Each relative k_msleep() can add a tick, so allow some drift */
		at(250 * (k + 1) + 20);
		zassert_equal(row_bits(red_led), now ^ 0xff, "red missed edge %d", k + 1);
	}

	/* Drive again, then let green_thread run */
	send(0xff, 0x00);
	k_sleep(K_MSEC(10));
	assert_wheels((struct wheels){.right_back = 64, .left_fwd = 63}, "0xff 0x00");
	zassert_true(moving());
	k_thread_resume(green_tid);
	k_sleep(K_SECONDS(3));
	zassert_true(row_bits(green_led) == 0 || IS_POWER_OF_TWO(row_bits(green_led)),
		     "moving: at most one green LED lit, got 0x%02x", row_bits(green_led));
}

/*
 * Stack use of main.c's threads, measured by the stack fill pattern
 * (CONFIG_INIT_STACKS) after the whole suite has exercised them. Runs only
 * where CONFIG_THREAD_ANALYZER is available (qemu_cortex_m0): on native_sim
 * the threads run on host stacks and the fill pattern is never touched.
 *
 * The emulated GPIO, PWM and UART drivers stand in for the MCUX ones, so the
 * driver part of each call chain differs from the KL25Z's.
 */
ZTEST(car, test_99_stack_use)
{
	Z_TEST_SKIP_IFNDEF(CONFIG_THREAD_ANALYZER);

	static const struct {
		const char *name;
		const k_tid_t *tid;
	} threads[] = {
		{"connecting_tone", &connecting_tone_tid},
		{"connecting_flash", &connecting_flash_tid},
		{"wheel_control", &wheel_control_tid},
		{"app_main", &app_main_tid},
		{"connected_tone", &connected_tone_tid},
		{"finish_tone", &finish_tone_tid},
		{"red", &red_tid},
		{"green", &green_tid},
	};
	bool over = false;

#ifdef CONFIG_THREAD_ANALYZER
	thread_analyzer_print(0);
#endif
	printk("main.c threads (512-byte stacks):\n");
	for (size_t i = 0; i < ARRAY_SIZE(threads); i++) {
		struct k_thread *t = *threads[i].tid;
		size_t size = t->stack_info.size;
		size_t unused;

		zassert_ok(k_thread_stack_space_get(t, &unused));
		printk("  %-17s used %4zu of %4zu (%2zu %%)\n", threads[i].name, size - unused, size,
		       (size - unused) * 100 / size);
		/* Keep a quarter of every stack free */
		over |= (size - unused) * 4 > size * 3;
	}
	zassert_false(over, "a main.c thread uses more than 75 %% of its stack");
}
