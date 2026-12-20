/*
 * Runtime scenario parameters: key=value pairs from --testargs.
 */

#include <cmdline.h>
#include <errno.h>
#include <limits.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

#include "drive_assumptions.h"
#include "drive_config.h"
#include "drive_courses.h"

void drive_config_defaults(struct drive_config *cfg)
{
	cfg->course = 0; /* straight */
	cfg->reaction_ms = DRIVE_REACTION_MS_DEFAULT;
	cfg->bt_delay_ms = DRIVE_BT_DELAY_MS_DEFAULT;
	cfg->bt_jitter_ms = DRIVE_BT_JITTER_MS_DEFAULT;
	cfg->p_drop_permille = DRIVE_P_DROP_PERMILLE_DEFAULT;
	cfg->thumb_noise = DRIVE_THUMB_NOISE_DEFAULT;
	cfg->update_ms = DRIVE_UPDATE_MS_DEFAULT;
	cfg->seed = DRIVE_SEED_DEFAULT;
	cfg->max_time_ms = DRIVE_MAX_TIME_MS_DEFAULT;
	cfg->trajectory = false;
}

static bool parse_int(const char *key, const char *value, long lo, long hi, int *out,
		      char *err, size_t err_len)
{
	char *end = NULL;
	long v;

	errno = 0;
	v = strtol(value, &end, 10);
	if (errno != 0 || end == value || *end != '\0') {
		(void)snprintf(err, err_len, "%s must be an integer, got '%s'", key, value);
		return false;
	}
	if (v < lo || v > hi) {
		(void)snprintf(err, err_len, "%s=%ld is out of range %ld..%ld", key, v, lo,
			       hi);
		return false;
	}
	*out = (int)v;
	return true;
}

static bool key_is(const char *arg, size_t key_len, const char *name)
{
	return strlen(name) == key_len && strncmp(arg, name, key_len) == 0;
}

bool drive_config_load(struct drive_config *cfg, char *err, size_t err_len)
{
	int argc = 0;
	char **argv = NULL;

	drive_config_defaults(cfg);
	native_get_test_cmd_line_args(&argc, &argv);

	for (int i = 0; i < argc; i++) {
		const char *arg = argv[i];
		const char *eq = strchr(arg, '=');
		const char *value;
		size_t key_len;

		if (arg == NULL) {
			continue;
		}
		if (eq == NULL || eq == arg) {
			(void)snprintf(err, err_len, "expected key=value, got '%s'", arg);
			return false;
		}
		key_len = (size_t)(eq - arg);
		value = eq + 1;

		if (key_is(arg, key_len, "course")) {
			bool found = false;

			for (int c = 0; c < DRIVE_COURSE_COUNT; c++) {
				if (strcmp(value, drive_course_by_index(c)->name) == 0) {
					cfg->course = c;
					found = true;
					break;
				}
			}
			if (!found) {
				(void)snprintf(err, err_len,
					       "unknown course '%s' (straight, turn90, slalom, "
					       "uturn)",
					       value);
				return false;
			}
		} else if (key_is(arg, key_len, "reaction_ms")) {
			if (!parse_int("reaction_ms", value, 0, 2000,
				       &cfg->reaction_ms, err, err_len)) {
				return false;
			}
		} else if (key_is(arg, key_len, "bt_delay_ms")) {
			if (!parse_int("bt_delay_ms", value, 0, 2000,
				       &cfg->bt_delay_ms, err, err_len)) {
				return false;
			}
		} else if (key_is(arg, key_len, "bt_jitter_ms")) {
			if (!parse_int("bt_jitter_ms", value, 0, 1000,
				       &cfg->bt_jitter_ms, err, err_len)) {
				return false;
			}
		} else if (key_is(arg, key_len, "p_drop")) {
			if (!parse_int("p_drop", value, 0, 1000, &cfg->p_drop_permille, err,
				       err_len)) {
				return false;
			}
		} else if (key_is(arg, key_len, "thumb_noise")) {
			if (!parse_int("thumb_noise", value, 0, 64, &cfg->thumb_noise, err,
				       err_len)) {
				return false;
			}
		} else if (key_is(arg, key_len, "update_ms")) {
			if (!parse_int("update_ms", value, 10, 1000, &cfg->update_ms, err,
				       err_len)) {
				return false;
			}
		} else if (key_is(arg, key_len, "seed")) {
			if (!parse_int("seed", value, 0, INT_MAX, &cfg->seed, err, err_len)) {
				return false;
			}
		} else if (key_is(arg, key_len, "max_time_ms")) {
			if (!parse_int("max_time_ms", value, 5000, 180000, &cfg->max_time_ms,
				       err, err_len)) {
				return false;
			}
		} else if (key_is(arg, key_len, "trajectory")) {
			int trajectory = 0;

			if (!parse_int("trajectory", value, 0, 1, &trajectory, err, err_len)) {
				return false;
			}
			cfg->trajectory = trajectory != 0;
		} else {
			(void)snprintf(err, err_len,
				       "unknown parameter '%s' (known: course, reaction_ms, "
				       "bt_delay_ms, bt_jitter_ms, p_drop, thumb_noise, "
				       "update_ms, seed, max_time_ms, trajectory)",
				       arg);
			return false;
		}
	}
	return true;
}
