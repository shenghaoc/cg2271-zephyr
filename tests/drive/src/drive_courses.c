/*
 * Simplified stand-in courses for the drivability simulation.
 *
 * These are NOT measured copies of the original home course.  They are
 * four hand-drawn layouts with the features the question asks about: a
 * straight run, one 90 degree corner, three posts and a return trip, and a
 * U-turn around a block.  Coordinates are metres, +x is "forward" at the
 * start and +y is left.
 */

#include "drive_courses.h"

/* ---- (a) straight corridor -------------------------------------------- */

static const struct drive_segment straight_walls[] = {
	{{-0.25, -0.40}, {3.25, -0.40}},
	{{3.25, -0.40}, {3.25, 0.40}},
	{{3.25, 0.40}, {-0.25, 0.40}},
	{{-0.25, 0.40}, {-0.25, -0.40}},
};

static const struct drive_point straight_path[] = {
	{0.00, 0.00}, {0.50, 0.00}, {1.00, 0.00}, {1.50, 0.00},
	{2.00, 0.00}, {2.50, 0.00}, {3.00, 0.00},
};

/* ---- (b) 90 degree turn ----------------------------------------------- */

static const struct drive_segment turn90_walls[] = {
	{{-0.25, -0.40}, {1.90, -0.40}},
	{{1.90, -0.40}, {1.90, 2.00}},
	{{1.90, 2.00}, {1.10, 2.00}},
	{{1.10, 2.00}, {1.10, 0.40}},
	{{1.10, 0.40}, {-0.25, 0.40}},
	{{-0.25, 0.40}, {-0.25, -0.40}},
};

/* The corner is a quarter circle of radius 0.40 m between (1.1, 0) and
 * (1.5, 0.4), followed by the vertical leg. */
static const struct drive_point turn90_path[] = {
	{0.00, 0.00},   {0.50, 0.00},   {0.80, 0.00},   {1.10, 0.00},
	{1.2035, 0.0136}, {1.3000, 0.0536}, {1.3828, 0.1172}, {1.4464, 0.2000},
	{1.4864, 0.2964}, {1.5000, 0.4000}, {1.5000, 0.8000}, {1.5000, 1.2000},
	{1.5000, 1.6000}, {1.5000, 1.8500},
};

/* ---- (c) slalom around three square posts and back -------------------- */

static const struct drive_segment slalom_walls[] = {
	/* arena */
	{{-0.30, -0.95}, {3.55, -0.95}},
	{{3.55, -0.95}, {3.55, 0.95}},
	{{3.55, 0.95}, {-0.30, 0.95}},
	{{-0.30, 0.95}, {-0.30, -0.95}},
	/* post 1 at (0.85, 0.25), 0.15 m square */
	{{0.775, 0.175}, {0.925, 0.175}},
	{{0.925, 0.175}, {0.925, 0.325}},
	{{0.925, 0.325}, {0.775, 0.325}},
	{{0.775, 0.325}, {0.775, 0.175}},
	/* post 2 at (1.65, -0.25) */
	{{1.575, -0.325}, {1.725, -0.325}},
	{{1.725, -0.325}, {1.725, -0.175}},
	{{1.725, -0.175}, {1.575, -0.175}},
	{{1.575, -0.175}, {1.575, -0.325}},
	/* post 3 at (2.45, 0.25) */
	{{2.375, 0.175}, {2.525, 0.175}},
	{{2.525, 0.175}, {2.525, 0.325}},
	{{2.525, 0.325}, {2.375, 0.325}},
	{{2.375, 0.325}, {2.375, 0.175}},
};

/* Out below post 1, above post 2, below post 3, round the far end and
 * back along the clear upper lane. */
static const struct drive_point slalom_path[] = {
	{0.00, 0.00},   {0.25, -0.05},  {0.45, -0.30},  {0.62, -0.48},
	{0.85, -0.52},  {1.05, -0.48},  {1.22, -0.30},  {1.38, -0.05},
	{1.52, 0.25},   {1.65, 0.52},   {1.87, 0.48},   {2.02, 0.27},
	{2.15, 0.00},   {2.28, -0.28},  {2.45, -0.52},  {2.68, -0.50},
	{2.82, -0.46},  {2.97, -0.33},  {3.10, -0.16},  {3.18, 0.02},
	{3.13, 0.22},   {3.02, 0.40},   {2.85, 0.54},   {2.68, 0.60},
	{2.50, 0.62},   {2.20, 0.62},   {1.80, 0.62},   {1.40, 0.62},
	{1.00, 0.62},   {0.70, 0.60},   {0.48, 0.48},   {0.30, 0.30},
	{0.15, 0.12},   {0.00, 0.00},
};

/* ---- (d) U-turn round an obstacle ------------------------------------- */

static const struct drive_segment uturn_walls[] = {
	/* arena */
	{{-0.25, -0.85}, {3.00, -0.85}},
	{{3.00, -0.85}, {3.00, 0.85}},
	{{3.00, 0.85}, {-0.25, 0.85}},
	{{-0.25, 0.85}, {-0.25, -0.85}},
	/* obstacle block at x 1.35..1.95, y -0.25..0.25 */
	{{1.35, -0.25}, {1.95, -0.25}},
	{{1.95, -0.25}, {1.95, 0.25}},
	{{1.95, 0.25}, {1.35, 0.25}},
	{{1.35, 0.25}, {1.35, -0.25}},
};

static const struct drive_point uturn_path[] = {
	{0.00, 0.00},   {0.28, 0.04},   {0.50, 0.24},   {0.72, 0.46},
	{1.00, 0.55},   {1.35, 0.55},   {1.65, 0.55},   {1.95, 0.55},
	{2.20, 0.55},   {2.475, 0.476}, {2.676, 0.275}, {2.75, 0.00},
	{2.676, -0.275}, {2.475, -0.476}, {2.20, -0.55}, {1.95, -0.55},
	{1.65, -0.55},  {1.35, -0.55},  {1.00, -0.55},  {0.72, -0.46},
	{0.50, -0.24},  {0.28, -0.04},  {0.00, 0.00},
};

#define ARRAY_LEN(a) (sizeof(a) / sizeof((a)[0]))

static const struct drive_course courses[DRIVE_COURSE_COUNT] = {
	{
		.name = "straight",
		.description = "straight corridor",
		.walls = straight_walls,
		.wall_count = ARRAY_LEN(straight_walls),
		.path = straight_path,
		.path_count = ARRAY_LEN(straight_path),
		.start = {0.0, 0.0},
		.start_heading = 0.0,
	},
	{
		.name = "turn90",
		.description = "90 degree turn",
		.walls = turn90_walls,
		.wall_count = ARRAY_LEN(turn90_walls),
		.path = turn90_path,
		.path_count = ARRAY_LEN(turn90_path),
		.start = {0.0, 0.0},
		.start_heading = 0.0,
	},
	{
		.name = "slalom",
		.description = "slalom round three posts and back",
		.walls = slalom_walls,
		.wall_count = ARRAY_LEN(slalom_walls),
		.path = slalom_path,
		.path_count = ARRAY_LEN(slalom_path),
		.start = {0.0, 0.0},
		.start_heading = 0.0,
	},
	{
		.name = "uturn",
		.description = "U-turn round an obstacle",
		.walls = uturn_walls,
		.wall_count = ARRAY_LEN(uturn_walls),
		.path = uturn_path,
		.path_count = ARRAY_LEN(uturn_path),
		.start = {0.0, 0.0},
		.start_heading = 0.0,
	},
};

const struct drive_course *drive_course_by_index(int index)
{
	if (index < 0 || index >= DRIVE_COURSE_COUNT) {
		return &courses[0];
	}
	return &courses[index];
}
