/*
 * Assumptions for the drivability simulation.
 *
 * Every number in this file is an ASSUMPTION, not a measurement of the
 * CG2271 car or of a person using the phone app.  They are deliberately
 * simple, order-of-magnitude values for a small two-wheel-plus-caster RC
 * car and a careful adult driver.  The simulation is a stand-in for the
 * original home course, not a reconstruction of it.  If one of these
 * numbers is ever measured, replace it here and record the source.
 *
 * The firmware (src/main.c) is the only part of the loop that is real.
 */

#ifndef DRIVE_ASSUMPTIONS_H_
#define DRIVE_ASSUMPTIONS_H_

/* ---- Fixed-step integration ------------------------------------------ */

/* Assumption: 5 ms is short compared with the 150 ms motor lag. */
#define DRIVE_STEP_MS 5

/* ---- Car -------------------------------------------------------------- */

/* Assumption: a small skid-steer RC car, like the coursework car. */
#define DRIVE_CAR_LENGTH_M 0.22
#define DRIVE_CAR_WIDTH_M 0.16
/* Assumption: centre-to-centre distance between the left and right wheels. */
#define DRIVE_TRACK_WIDTH_M 0.14
/*
 * Assumption: wheel speed at 100 % PWM duty.  The app can only command
 * 63 % (|v - 128| / 2), so the fastest the car can go is about 0.57 m/s.
 */
#define DRIVE_MAX_SPEED_MPS 0.90
/* Assumption: first-order motor + drivetrain time constant. */
#define DRIVE_MOTOR_TAU_MS 150

/* ---- Human ------------------------------------------------------------ */

/*
 * Assumption: a person follows the waypoint path with pure pursuit and a
 * 0.45 m look-ahead, at 62 % of the slider range.
 */
#define DRIVE_LOOKAHEAD_M 0.45
#define DRIVE_CRUISE_COMMAND 0.62
/*
 * Assumption: a full throttle slider command is 1.0.  The app's slider
 * range 2..255 is mapped linearly around 128: byte = 128 + 126 * command.
 */
#define DRIVE_SLIDER_SPAN 126.0
/* Assumption: the run finishes when the follower's path progress is this
 * close to the end of the waypoint path. */
#define DRIVE_FINISH_PROGRESS_MARGIN_M 0.30
/*
 * Assumption (variant C, bang-bang buttons): press left or right (a
 * steering arc, see CONFIG_CAR_PROTOCOL_BUTTON_DUTY_PERCENT and
 * CONFIG_CAR_PROTOCOL_BUTTON_TURN_DELTA_PERCENT) while the pure-pursuit bearing
 * error exceeds this angle, otherwise press forward.
 */
#define DRIVE_BUTTON_TURN_RAD 0.20
/* Assumption: the driver starts 100 ms after the 4 s connect tone ends. */
#define DRIVE_CONNECT_CHIME_MS 4000
#define DRIVE_START_AFTER_CONNECT_MS 100
/* The pose history has to cover the longest reaction time. */
#define DRIVE_HISTORY_SAMPLES 400
/* Default runtime scenario parameters (drive_config.c reads key=value overrides). */
#define DRIVE_REACTION_MS_DEFAULT 250
#define DRIVE_BT_DELAY_MS_DEFAULT 0
#define DRIVE_BT_JITTER_MS_DEFAULT 0
#define DRIVE_P_DROP_PERMILLE_DEFAULT 0
#define DRIVE_THUMB_NOISE_DEFAULT 3
#define DRIVE_UPDATE_MS_DEFAULT 100
#define DRIVE_SEED_DEFAULT 1
#define DRIVE_MAX_TIME_MS_DEFAULT 50000

/* ---- Bluetooth serial link -------------------------------------------- */

/*
 * 9600 baud, 8N1 = 10 bits per byte = 1.042 ms per byte.  The model rounds
 * this up to the 1 ms system tick, i.e. at least 2 ms per byte (<= 4800
 * baud): slower than the link, never faster.  The delay, jitter and drop
 * probability are scenario parameters, not assumptions.
 */
#define DRIVE_UART_BAUD 9600
#define DRIVE_UART_BITS_PER_BYTE 10

#endif /* DRIVE_ASSUMPTIONS_H_ */
