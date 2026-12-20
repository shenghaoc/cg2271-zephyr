/*
 * Drivability scenario: one ztest binary runs one course once, so the
 * firmware always starts from a fresh boot.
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

#include "drive_assumptions.h"
#include "drive_config.h"
#include "drive_courses.h"
#include "drive_model.h"

DEFINE_FFF_GLOBALS;

/* src/main.c, built with its main() renamed (see CMakeLists.txt) */
int car_main(void);
extern const k_tid_t green_tid;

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

	if (!drive_config_load(&cfg, err, sizeof(err))) {
		printk("drive: invalid command-line parameter: %s\n", err);
		ztest_test_fail();
		return;
	}
	course = drive_course_by_index(cfg.course);

	drive_sim_start(&cfg);
	woke = drive_sim_wait(cfg.max_time_ms + 10000);
	if (!woke) {
		drive_sim_force_timeout();
	}
	drive_sim_stop();
	r = drive_sim_result();

	/* One CSV line per run, parsed by scripts/drive_sweep.py. */
	printk("%s,A,%d,%d,%d,%d,%d,%d,%d,%s,%d,%lld,%d,%d,%lld\n",
	       course->name, cfg.reaction_ms, cfg.bt_delay_ms, cfg.bt_jitter_ms,
	       cfg.p_drop_permille, cfg.thumb_noise, cfg.update_ms, cfg.seed,
	       r->finished ? "yes" : "no", r->wall_hits, (long long)r->lap_time_ms,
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
	 * The straight corridor with an ideal Bluetooth link is the one
	 * must-hold case: the real firmware, the human model and this course
	 * have to let the car finish without touching a wall.
	 */
	if (strcmp(course->name, "straight") == 0 && cfg.bt_delay_ms == 0 &&
	    cfg.p_drop_permille == 0) {
		zassert_true(r->finished,
			     "straight corridor at zero delay must finish");
		zassert_equal(r->wall_hits, 0,
			      "straight corridor at zero delay must have no wall hits");
	}
}
