/*
 * Runtime scenario parameters for the drivability test.
 *
 * Compiled-in Kconfig is reserved for the phone UI / firmware protocol;
 * everything that varies per run is read from the native_sim test command
 * line (the arguments after --testargs):
 *
 *   zephyr.exe --testargs course=slalom reaction_ms=250 bt_delay_ms=100 p_drop=5 seed=1
 *
 * A key not given keeps the default from drive_assumptions.h.
 */

#ifndef DRIVE_CONFIG_H_
#define DRIVE_CONFIG_H_

#include <stdbool.h>
#include <stddef.h>

#define DRIVE_CONFIG_ERR_LEN 160

struct drive_config {
	int course;            /* index into drive_courses: 0..3 */
	int reaction_ms;
	int bt_delay_ms;
	int bt_jitter_ms;
	int p_drop_permille;
	int thumb_noise;
	int update_ms;
	int seed;
	int max_time_ms;
	bool trajectory;
};

/* Fill the default scenario values documented in drive_assumptions.h. */
void drive_config_defaults(struct drive_config *cfg);

/*
 * Parse native_get_test_cmd_line_args().  Returns false and writes a
 * human-readable message to err for an unknown key, a malformed key=value
 * or an out-of-range value.
 */
bool drive_config_load(struct drive_config *cfg, char *err, size_t err_len);

#endif /* DRIVE_CONFIG_H_ */
