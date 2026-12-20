/*
 * Closed-loop drivability simulation around the real CG2271 firmware.
 *
 * test_drive.c boots src/main.c, feeds it through an emulated UART1, and
 * reads the wheel duties back from the fake PWM timers.  The car, the human
 * and the Bluetooth link are plain C threads in this same process.
 */

#ifndef DRIVE_MODEL_H_
#define DRIVE_MODEL_H_

#include <stdbool.h>
#include <stdint.h>

#include "drive_config.h"
#include "drive_courses.h"

struct drive_result {
	const struct drive_course *course;
	bool finished;
	int wall_hits;
	bool timed_out;
	int64_t end_reason_ms; /* simulated time the run ended */
	int64_t lap_time_ms;   /* driving start to finish, -1 if not finished */
	double mean_path_error_m;
	double max_path_error_m;
	int64_t swapped_ms;    /* time with the byte-pair phase shifted */
	double elapsed_ms;
};

/* Reset the fake-PWM bookkeeping and hook the fake PWM driver. */
void drive_pwm_attach(void);

/* Start the scenario.  Safe to call once per test binary. */
void drive_sim_start(const struct drive_config *config);

/* Wait for the run to end; false if the safety timeout expired. */
bool drive_sim_wait(int timeout_ms);

/* Stop model threads and finish the statistics.  Call after drive_sim_wait. */
void drive_sim_stop(void);

/* If wait() timed out, turn the wait itself into a timeout result. */
void drive_sim_force_timeout(void);

const struct drive_result *drive_sim_result(void);

const char *drive_variant_name(void);
bool drive_buzzer_tone_seen(void);
bool drive_buzzer_saw_finish(int64_t since_ms);

#endif /* DRIVE_MODEL_H_ */
