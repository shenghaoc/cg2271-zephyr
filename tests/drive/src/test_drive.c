/*
 * Drivability scenario: one ztest binary per UI variant runs one course
 * once, so the firmware always starts from a fresh boot.  The variant is
 * the compiled-in car protocol choice; all scenario values come from
 * --testargs key=value pairs (see drive_config.c).
 *
 * The firmware's main() is renamed to car_main() and called once.  The
 * green LED thread is suspended for the same reason as in tests/app: when
 * the car is stopped it loops without sleeping, and native_sim only moves
 * simulated time forward when the CPU idles.  LEDs do not affect motion.
 */

#include <zephyr/kernel.h>
#include <zephyr/ztest.h>
#include <zephyr/device.h>
#include <zephyr/sys/printk.h>
#include <zephyr/fff.h>
#include <zephyr/drivers/serial/uart_emul.h>
#include <errno.h>
#include <string.h>

#include "drive_assumptions.h"
#include "drive_config.h"
#include "drive_courses.h"
#include "drive_model.h"

DEFINE_FFF_GLOBALS;

/* src/main.c, built with its main() renamed (see CMakeLists.txt) */
int car_main(void);
extern const k_tid_t green_tid;

/*
 * The firmware's depth-1 coordMsg queue: count the k_msgq_put() calls it
 * rejects while the finish bytes are handled.  The test is linked with
 * -Wl,--wrap=z_impl_k_msgq_put (see CMakeLists.txt); on native_sim without
 * CONFIG_USERSPACE, k_msgq_put() is an inline call to this real function.
 */
extern struct k_msgq coordMsg;
extern int __real_z_impl_k_msgq_put(struct k_msgq *msgq, const void *data,
				    k_timeout_t timeout);
static volatile unsigned int finish_queue_put_failures;

int __wrap_z_impl_k_msgq_put(struct k_msgq *msgq, const void *data, k_timeout_t timeout)
{
	int ret = __real_z_impl_k_msgq_put(msgq, data, timeout);

	if (msgq == &coordMsg && ret == -ENOMSG) {
		finish_queue_put_failures++;
	}
	return ret;
}

static void *drive_setup(void)
{
	const struct device *const uart1 = DEVICE_DT_GET(DT_NODELABEL(uart1));
	const struct device *const tpm0 = DEVICE_DT_GET(DT_NODELABEL(tpm0));
	const struct device *const tpm1 = DEVICE_DT_GET(DT_NODELABEL(tpm1));
	const struct device *const tpm2 = DEVICE_DT_GET(DT_NODELABEL(tpm2));

	zassert_true(device_is_ready(uart1));
	zassert_true(device_is_ready(tpm0));
	zassert_true(device_is_ready(tpm1));
	zassert_true(device_is_ready(tpm2));

	drive_pwm_attach();

	/* Stop the one firmware thread that busy-loops when the car is stopped. */
	k_thread_suspend(green_tid);

	/* As the kernel would call main(): from the main thread, priority 0 */
	zassert_equal(car_main(), 0);
	return NULL;
}

static void drive_before(void *fixture)
{
	ARG_UNUSED(fixture);
	/* The fake PWM's own ztest rule resets the fake before each test */
	drive_pwm_attach();
}

ZTEST_SUITE(drive, NULL, drive_setup, drive_before, NULL, NULL);

ZTEST(drive, test_01_drive_scenario)
{
	struct drive_config cfg;
	char err[DRIVE_CONFIG_ERR_LEN];
	const struct drive_course *course;
	const struct drive_result *r;
	bool woke;
	unsigned int finish_queue_drops = 0;

	if (!drive_config_load(&cfg, err, sizeof(err))) {
		printk("drive: invalid command-line parameter: %s\n", err);
		ztest_test_fail();
		return;
	}
	course = drive_course_by_index(cfg.course);

	drive_sim_start(&cfg);
	/* The model itself ends at cfg.max_time_ms; this is a safety net. */
	woke = drive_sim_wait(cfg.max_time_ms + 10000);
	if (!woke) {
		drive_sim_force_timeout();
	}
	drive_sim_stop();
	r = drive_sim_result();

	/* One CSV line per run, parsed by scripts/drive_sweep.py. */
	printk("%s,%s,%d,%d,%d,%d,%d,%d,%d,%s,%d,%lld,%d,%d,%lld\n",
	       course->name, drive_variant_name(), cfg.reaction_ms, cfg.bt_delay_ms,
	       cfg.bt_jitter_ms, cfg.p_drop_permille, cfg.thumb_noise, cfg.update_ms,
	       cfg.seed, r->finished ? "yes" : "no", r->wall_hits,
	       (long long)r->lap_time_ms,
	       (int)(r->mean_path_error_m * 1000.0 + 0.5),
	       (int)(r->max_path_error_m * 1000.0 + 0.5), (long long)r->swapped_ms);

	/* Sanity that must hold for every run, even a failed attempt. */
	zassert_true(r->finished || r->wall_hits > 0 || r->timed_out,
		     "run ended without finish, wall hit or timeout");
	zassert_true(r->mean_path_error_m >= 0.0);
	zassert_true(r->max_path_error_m + 1e-6 >= r->mean_path_error_m);
	zassert_true(r->swapped_ms >= 0);
	zassert_true(r->finished || r->lap_time_ms == -1);
	zassert_true(!r->finished || r->wall_hits == 0, "a finished run has no wall hit");
	zassert_true(r->wall_hits <= 1, "a wall hit ends the run");

	/*
	 * The straight corridor with no Bluetooth delay and no byte loss is
	 * the one must-hold case: the real firmware, the human model and
	 * this course have to let the car finish without touching a wall.
	 * Every other point of the sweep is measurement, not a gate.
	 */
	if (strcmp(course->name, "straight") == 0 && cfg.bt_delay_ms == 0 &&
	    cfg.p_drop_permille == 0) {
		zassert_true(r->finished,
			     "straight corridor at zero delay must finish");
		zassert_equal(r->wall_hits, 0,
			      "straight corridor at zero delay must have no wall hits");
	}

	/*
	 * The connect code (x = 0) must start the connecting tone in every UI
	 * variant.  With byte loss the connect packet may be lost, so only
	 * the lossless runs must show the tone.
	 */
	if (cfg.p_drop_permille == 0) {
		zassert_true(drive_buzzer_tone_seen(),
			     "connect code must start the connecting tone");
	}

	/*
	 * The finish code (x = 1) must still be decoded in every variant.
	 * A/B pair bytes, so send three 1s in one UART write: whichever
	 * pairing phase the receiver is in, one pair is (1, 1).  C has no
	 * byte pairing.  The finish-tone thread plays 500 ms G then 500 ms A,
	 * unlike the 1000 ms connected melody; look for that pattern in the
	 * buzzer PWM history.  Only lossless runs can be sure the connect
	 * sequence (and therefore the finish-tone thread) started.
	 */
	if (cfg.p_drop_permille == 0) {
		int64_t since = k_uptime_get();
		bool saw_finish = false;

		/* Reset just before the finish write; only its put result counts. */
		finish_queue_put_failures = 0;

#if defined(CONFIG_CAR_PROTOCOL_BUTTONS)
		{
			const uint8_t finish[1] = {0x01};

			zassert_equal(uart_emul_put_rx_data(DEVICE_DT_GET(DT_NODELABEL(uart1)),
							    finish, 1), 1);
		}
#else
		{
			const uint8_t finish[3] = {0x01, 0x01, 0x01};

			zassert_equal(uart_emul_put_rx_data(DEVICE_DT_GET(DT_NODELABEL(uart1)),
							    finish, 3), 3);
		}
#endif
		for (int i = 0; i < 40 && !saw_finish; i++) {
			k_sleep(K_MSEC(100));
			saw_finish = drive_buzzer_saw_finish(since);
		}

		/*
		 * Known firmware bug: with has_prev == 1, one UART write of
		 * 01 01 01 makes the ISR form two pairs.  The first
		 * k_msgq_put fills the depth-1 queue; the second
		 * k_msgq_put(..., K_NO_WAIT) fails, but k_event_post still
		 * fires.  The finish command can therefore be lost.  The wrapped
		 * z_impl_k_msgq_put counter is the evidence: pass only when the
		 * depth-1 queue actually rejected this put; do not fix the
		 * firmware here.
		 */
		if (!saw_finish) {
#if !defined(CONFIG_CAR_PROTOCOL_BUTTONS)
			if (finish_queue_put_failures > 0) {
				finish_queue_drops += finish_queue_put_failures;
				printk("drive: finish command dropped by the depth-1 "
				       "coordMsg queue (has_prev=1; k_msgq_put K_NO_WAIT "
				       "failed but k_event_post fired)\n");
			} else
#endif
			{
				zassert_true(false,
					     "finish code must start the 500 ms G-A finish "
					     "tone");
			}
		}
		printk("drive: finish-code queue drops=%u\n", finish_queue_drops);
	}
}
