/*
 * The four drivability courses.
 *
 * They are simplified stand-ins for the original home course, not measured
 * copies: a straight corridor, one 90 degree turn, a slalom around three
 * posts and back, and a U-turn around an obstacle.  Each course is a set of
 * line-segment walls plus the waypoint path the human follows.  "Up" is +y,
 * heading 0 points along +x, and all lengths are metres.
 */

#ifndef DRIVE_COURSES_H_
#define DRIVE_COURSES_H_

#include <stddef.h>

struct drive_point {
	double x;
	double y;
};

struct drive_segment {
	struct drive_point a;
	struct drive_point b;
};

struct drive_course {
	const char *name;
	const char *description;
	const struct drive_segment *walls;
	size_t wall_count;
	const struct drive_point *path;
	size_t path_count;
	struct drive_point start;
	double start_heading;
};

#define DRIVE_COURSE_COUNT 4

const struct drive_course *drive_course_by_index(int index);

#endif /* DRIVE_COURSES_H_ */
