/*
 * Car, human and Bluetooth-link models around the real firmware.
 *
 * The aim is to measure how the existing phone-app protocol behaves with
 * delay, dropouts and human reaction time.  Only the firmware is real; the
 * numbers in drive_assumptions.h are assumptions, not measurements.
 */

#include <zephyr/kernel.h>
#include <zephyr/device.h>
#include <zephyr/drivers/pwm.h>
#include <zephyr/drivers/pwm/pwm_fake.h>
#include <zephyr/drivers/serial/uart_emul.h>
#include <zephyr/spinlock.h>
#include <zephyr/sys/printk.h>
#include <zephyr/toolchain.h>

#include <math.h>
#include <stdbool.h>
#include <stdint.h>
#include <string.h>

#include "drive_assumptions.h"
#include "drive_config.h"
#include "drive_courses.h"
#include "drive_model.h"
#include "drive_rng.h"

#define SIM_BYTE_GAP_MS 2 /* see DRIVE_UART_BAUD comment */
#define SIM_LINK_QUEUE 256
#define SIM_CAR_STACK 8192
#define SIM_HUMAN_STACK 8192
#define SIM_LINK_STACK 4096
#define SIM_LINK_PRIO 5
#define SIM_HUMAN_PRIO 6
#define SIM_CAR_PRIO 7

#if defined(CONFIG_CAR_PROTOCOL_BUTTONS)
#define SIM_UI_BUTTONS 1
#define SIM_UI_VARIANT "C"
#elif defined(CONFIG_CAR_PROTOCOL_JOYSTICK)
#define SIM_UI_JOYSTICK 1
#define SIM_UI_VARIANT "B"
#else
#define SIM_UI_TWIN_SLIDERS 1
#define SIM_UI_VARIANT "A"
#endif

#define SIM_PI 3.14159265358979323846

/* ---- Shared state ------------------------------------------------------ */

struct drive_pose_sample {
	int64_t t_ms;
	double x;
	double y;
	double theta;
};

struct drive_link_packet {
	bool used;
	bool started;
	uint8_t len;
	uint8_t data[2];
	bool drop[2];
	int64_t due_ms;
};

static struct k_spinlock g_lock;

static struct {
	struct drive_config cfg;
	const struct drive_course *course;
	double path_length;
	int64_t sim_start_ms;
	int64_t human_start_ms;

	volatile bool done;
	bool abort;

	struct drive_pose_sample history[DRIVE_HISTORY_SAMPLES];
	int hist_head;
	int hist_count;

	double human_progress;
	bool first_touch_left;

	double error_sum;
	double error_max;
	uint32_t error_count;

	int wall_hits;
	bool finished;
	bool timed_out;
	int64_t end_ms;

	struct drive_link_packet queue[SIM_LINK_QUEUE];
	bool phase_odd;
	int64_t swap_since;
	int64_t swapped_ms;
} g;

static struct drive_rng human_rng;
static struct drive_rng link_rng;
static struct drive_rng touch_rng;
static struct drive_result result;
static bool result_ready;

K_SEM_DEFINE(drive_done_sem, 0, 1);

/* ---- Small helpers ----------------------------------------------------- */

static double clampd(double v, double lo, double hi)
{
	if (v < lo) {
		return lo;
	}
	if (v > hi) {
		return hi;
	}
	return v;
}

static double wrap_pi(double a)
{
	while (a > SIM_PI) {
		a -= 2.0 * SIM_PI;
	}
	while (a < -SIM_PI) {
		a += 2.0 * SIM_PI;
	}
	return a;
}

static void sleep_until_ms(int64_t deadline)
{
	int64_t now = k_uptime_get();

	if (deadline > now) {
		k_sleep(K_TIMEOUT_ABS_MS(deadline));
	}
}

/* ---- Fake PWM bookkeeping --------------------------------------------- */

static const struct device *const sim_tpm0 = DEVICE_DT_GET(DT_NODELABEL(tpm0));
static const struct device *const sim_tpm1 = DEVICE_DT_GET(DT_NODELABEL(tpm1));
static const struct device *const sim_tpm2 = DEVICE_DT_GET(DT_NODELABEL(tpm2));
static const struct device *const sim_uart1 = DEVICE_DT_GET(DT_NODELABEL(uart1));

static uint32_t pwm_period[3][6];
static uint32_t pwm_pulse[3][6];
static volatile bool buzzer_tone_seen;

struct drive_buzzer_write {
	int64_t t_ms;
	uint32_t period;
	uint32_t pulse;
};
#define SIM_BUZZER_HISTORY 128
static struct drive_buzzer_write buzzer_history[SIM_BUZZER_HISTORY];
static int buzzer_history_head;
static int buzzer_history_count;

static int tpm_index(const struct device *dev)
{
	if (dev == sim_tpm0) {
		return 0;
	}
	if (dev == sim_tpm1) {
		return 1;
	}
	if (dev == sim_tpm2) {
		return 2;
	}
	return -1;
}

static int drive_pwm_record(const struct device *dev, uint32_t channel, uint32_t period,
			    uint32_t pulse, pwm_flags_t flags)
{
	int idx = tpm_index(dev);
	unsigned int key = irq_lock();

	ARG_UNUSED(flags);
	if (idx >= 0 && channel < 6) {
		pwm_period[idx][channel] = period;
		pwm_pulse[idx][channel] = pulse;
	}
	if (idx == 1 && channel == 0) {
		struct drive_buzzer_write *w;

		if (pulse > 0) {
			buzzer_tone_seen = true;
		}
		if (buzzer_history_count < SIM_BUZZER_HISTORY) {
			w = &buzzer_history[(buzzer_history_head + buzzer_history_count) %
					    SIM_BUZZER_HISTORY];
			buzzer_history_count++;
		} else {
			w = &buzzer_history[buzzer_history_head];
			buzzer_history_head = (buzzer_history_head + 1) % SIM_BUZZER_HISTORY;
		}
		w->t_ms = k_uptime_get();
		w->period = period;
		w->pulse = pulse;
	}
	irq_unlock(key);
	return 0;
}

void drive_pwm_attach(void)
{
	unsigned int key = irq_lock();

	memset(pwm_period, 0, sizeof(pwm_period));
	memset(pwm_pulse, 0, sizeof(pwm_pulse));
	buzzer_tone_seen = false;
	buzzer_history_head = 0;
	buzzer_history_count = 0;
	irq_unlock(key);
	fake_pwm_set_cycles_fake.custom_fake = drive_pwm_record;
}

bool drive_buzzer_tone_seen(void)
{
	return buzzer_tone_seen;
}

/*
 * The finish melody is silence, G 392 Hz, A 440 Hz, each held for 500 ms.
 * The continuous connected melody also contains G then A, but holds every
 * note for 1000 ms.  Look for the G -> A pair with the finish-tone 500 ms
 * spacing after since_ms (fake timer runs at 375000 Hz).
 */
bool drive_buzzer_saw_finish(int64_t since_ms)
{
	const uint32_t g_period = 375000u / 392u - 1u;
	const uint32_t a_period = 375000u / 440u - 1u;

	for (int i = 0; i + 1 < buzzer_history_count; i++) {
		int a_idx = (buzzer_history_head + i) % SIM_BUZZER_HISTORY;
		int b_idx = (buzzer_history_head + i + 1) % SIM_BUZZER_HISTORY;
		const struct drive_buzzer_write *a = &buzzer_history[a_idx];
		const struct drive_buzzer_write *b = &buzzer_history[b_idx];
		int64_t gap = b->t_ms - a->t_ms;

		if (a->t_ms >= since_ms && a->pulse > 0 && b->pulse > 0 &&
		    a->period == g_period && b->period == a_period && gap >= 300 &&
		    gap <= 800) {
			return true;
		}
	}
	return false;
}

static double duty_of(int tpm, int channel)
{
	uint32_t period = pwm_period[tpm][channel];

	if (period == 0) {
		return 0.0;
	}
	return (double)pwm_pulse[tpm][channel] / (double)period;
}

/*
 * Map the eight motor channels of src/main.c to one signed duty per side:
 *   left  forward  TPM2_CH1, TPM0_CH0   reverse TPM2_CH0, TPM0_CH4
 *   right forward  TPM0_CH3, TPM0_CH1   reverse TPM0_CH2, TPM0_CH5
 */
static void read_signed_duty(double *left, double *right)
{
	unsigned int key = irq_lock();
	double left_fwd = (duty_of(2, 1) + duty_of(0, 0)) / 2.0;
	double left_rev = (duty_of(2, 0) + duty_of(0, 4)) / 2.0;
	double right_fwd = (duty_of(0, 3) + duty_of(0, 1)) / 2.0;
	double right_rev = (duty_of(0, 2) + duty_of(0, 5)) / 2.0;

	irq_unlock(key);
	*left = left_fwd - left_rev;
	*right = right_fwd - right_rev;
}

/* ---- Path geometry ------------------------------------------------------ */

static double seg_length(const struct drive_point *a, const struct drive_point *b)
{
	return hypot(b->x - a->x, b->y - a->y);
}

static double path_length(const struct drive_course *c)
{
	double total = 0.0;

	for (size_t i = 0; i + 1 < c->path_count; i++) {
		total += seg_length(&c->path[i], &c->path[i + 1]);
	}
	return total;
}

static void path_point_at(const struct drive_course *c, double s, struct drive_point *out)
{
	double acc = 0.0;

	if (c->path_count == 0) {
		*out = c->start;
		return;
	}
	if (s <= 0.0) {
		*out = c->path[0];
		return;
	}
	for (size_t i = 0; i + 1 < c->path_count; i++) {
		double len = seg_length(&c->path[i], &c->path[i + 1]);

		if (len <= 1e-9) {
			continue;
		}
		if (s <= acc + len || i + 2 == c->path_count) {
			double t = clampd((s - acc) / len, 0.0, 1.0);

			out->x = c->path[i].x + t * (c->path[i + 1].x - c->path[i].x);
			out->y = c->path[i].y + t * (c->path[i + 1].y - c->path[i].y);
			return;
		}
		acc += len;
	}
	*out = c->path[c->path_count - 1];
}

static double point_segment_distance(double px, double py, const struct drive_point *a,
				     const struct drive_point *b, double *t_out)
{
	double dx = b->x - a->x;
	double dy = b->y - a->y;
	double len2 = dx * dx + dy * dy;
	double t = 0.0;

	if (len2 > 1e-18) {
		t = clampd(((px - a->x) * dx + (py - a->y) * dy) / len2, 0.0, 1.0);
	}
	if (t_out != NULL) {
		*t_out = t;
	}
	return hypot(px - (a->x + t * dx), py - (a->y + t * dy));
}

/* Nearest path point, restricted to a forward window [s_lo, s_hi]. */
static double path_project(const struct drive_course *c, double px, double py, double s_lo,
			   double s_hi, double *dist_out)
{
	double acc = 0.0;
	double best_s = clampd(s_lo, 0.0, s_hi);
	double best_d = 1e30;

	if (s_hi < s_lo) {
		double tmp = s_lo;

		s_lo = s_hi;
		s_hi = tmp;
	}
	for (size_t i = 0; i + 1 < c->path_count; i++) {
		const struct drive_point *a = &c->path[i];
		const struct drive_point *b = &c->path[i + 1];
		double len = seg_length(a, b);
		double seg_lo = acc;
		double seg_hi = acc + len;
		double t, s, d;

		acc = seg_hi;
		if (len <= 1e-9) {
			continue;
		}
		if (seg_hi < s_lo || seg_lo > s_hi) {
			continue;
		}
		d = point_segment_distance(px, py, a, b, &t);
		s = seg_lo + t * len;
		if (s < s_lo) {
			t = (s_lo - seg_lo) / len;
			s = s_lo;
			d = hypot(px - (a->x + t * (b->x - a->x)),
				  py - (a->y + t * (b->y - a->y)));
		} else if (s > s_hi) {
			t = (s_hi - seg_lo) / len;
			s = s_hi;
			d = hypot(px - (a->x + t * (b->x - a->x)),
				  py - (a->y + t * (b->y - a->y)));
		}
		if (d < best_d) {
			best_d = d;
			best_s = s;
		}
	}
	if (dist_out != NULL) {
		*dist_out = best_d;
	}
	return best_s;
}

static double path_distance(const struct drive_course *c, double px, double py, double total)
{
	double d;

	(void)path_project(c, px, py, 0.0, total, &d);
	return d;
}

/* ---- Collision: rectangle vs. line segments ---------------------------- */

static double cross2(double ax, double ay, double bx, double by)
{
	return ax * by - ay * bx;
}

static bool on_segment(double px, double py, double ax, double ay, double bx, double by)
{
	const double eps = 1e-9;

	return px >= fmin(ax, bx) - eps && px <= fmax(ax, bx) + eps &&
	       py >= fmin(ay, by) - eps && py <= fmax(ay, by) + eps;
}

static bool segments_intersect(double ax, double ay, double bx, double by, double cx, double cy,
			       double dx, double dy)
{
	const double eps = 1e-12;
	double d1 = cross2(bx - ax, by - ay, cx - ax, cy - ay);
	double d2 = cross2(bx - ax, by - ay, dx - ax, dy - ay);
	double d3 = cross2(dx - cx, dy - cy, ax - cx, ay - cy);
	double d4 = cross2(dx - cx, dy - cy, bx - cx, by - cy);

	if (((d1 > eps && d2 < -eps) || (d1 < -eps && d2 > eps)) &&
	    ((d3 > eps && d4 < -eps) || (d3 < -eps && d4 > eps))) {
		return true;
	}
	if (fabs(d1) <= eps && on_segment(cx, cy, ax, ay, bx, by)) {
		return true;
	}
	if (fabs(d2) <= eps && on_segment(dx, dy, ax, ay, bx, by)) {
		return true;
	}
	if (fabs(d3) <= eps && on_segment(ax, ay, cx, cy, dx, dy)) {
		return true;
	}
	if (fabs(d4) <= eps && on_segment(bx, by, cx, cy, dx, dy)) {
		return true;
	}
	return false;
}

static bool point_in_footprint(double px, double py, double x, double y, double theta)
{
	double ct = cos(theta);
	double st = sin(theta);
	double lx = (px - x) * ct + (py - y) * st;
	double ly = -(px - x) * st + (py - y) * ct;

	return fabs(lx) <= DRIVE_CAR_LENGTH_M / 2.0 + 1e-9 &&
	       fabs(ly) <= DRIVE_CAR_WIDTH_M / 2.0 + 1e-9;
}

static bool footprint_touches_wall(const struct drive_course *c, double x, double y, double theta)
{
	double ct = cos(theta);
	double st = sin(theta);
	double hl = DRIVE_CAR_LENGTH_M / 2.0;
	double hw = DRIVE_CAR_WIDTH_M / 2.0;
	struct drive_point corner[4];
	struct drive_point edge[4];

	corner[0] = (struct drive_point){x + ct * hl - st * hw, y + st * hl + ct * hw};
	corner[1] = (struct drive_point){x + ct * hl + st * hw, y + st * hl - ct * hw};
	corner[2] = (struct drive_point){x - ct * hl + st * hw, y - st * hl - ct * hw};
	corner[3] = (struct drive_point){x - ct * hl - st * hw, y - st * hl + ct * hw};
	for (int i = 0; i < 4; i++) {
		edge[i] = corner[i];
	}

	for (size_t w = 0; w < c->wall_count; w++) {
		const struct drive_segment *s = &c->walls[w];

		if (point_in_footprint(s->a.x, s->a.y, x, y, theta) ||
		    point_in_footprint(s->b.x, s->b.y, x, y, theta)) {
			return true;
		}
		for (int e = 0; e < 4; e++) {
			const struct drive_point *p = &edge[e];
			const struct drive_point *q = &edge[(e + 1) % 4];

			if (segments_intersect(p->x, p->y, q->x, q->y, s->a.x, s->a.y, s->b.x,
					       s->b.y)) {
				return true;
			}
		}
	}
	return false;
}

/* ---- Pose history ------------------------------------------------------ */

static void history_push(int64_t t_ms, double x, double y, double theta)
{
	k_spinlock_key_t key = k_spin_lock(&g_lock);
	int idx;

	if (g.hist_count < DRIVE_HISTORY_SAMPLES) {
		idx = (g.hist_head + g.hist_count) % DRIVE_HISTORY_SAMPLES;
		g.hist_count++;
	} else {
		idx = g.hist_head;
		g.hist_head = (g.hist_head + 1) % DRIVE_HISTORY_SAMPLES;
	}
	g.history[idx] = (struct drive_pose_sample){t_ms, x, y, theta};
	k_spin_unlock(&g_lock, key);
}

/* Latest sample at or before t_ms.  Falls back to the oldest sample. */
static bool history_lookup(int64_t t_ms, struct drive_pose_sample *out)
{
	k_spinlock_key_t key = k_spin_lock(&g_lock);
	bool found = false;
	struct drive_pose_sample best = {0};

	if (g.hist_count > 0) {
		int oldest = g.hist_head;

		best = g.history[oldest];
		for (int i = 0; i < g.hist_count; i++) {
			int idx = (g.hist_head + i) % DRIVE_HISTORY_SAMPLES;

			if (g.history[idx].t_ms <= t_ms &&
			    g.history[idx].t_ms >= best.t_ms) {
				best = g.history[idx];
				found = true;
			}
		}
		if (!found) {
			best = g.history[oldest];
			found = true;
		}
	}
	k_spin_unlock(&g_lock, key);
	if (found) {
		*out = best;
	}
	return found;
}

/* ---- Bluetooth link ---------------------------------------------------- */

#if !defined(SIM_UI_BUTTONS)
static void link_drop(int64_t now)
{
	k_spinlock_key_t key = k_spin_lock(&g_lock);

	if (g.phase_odd) {
		if (now > g.swap_since) {
			g.swapped_ms += now - g.swap_since;
		}
		g.phase_odd = false;
	} else {
		g.phase_odd = true;
		g.swap_since = now;
	}
	k_spin_unlock(&g_lock, key);
}
#endif

/*
 * Queue a packet.  For A and B a dropped byte shifts the firmware's
 * two-byte pairing (has_prev never resyncs); for C each byte is a complete
 * command, so a loss is just a lost command and there is no pairing phase.
 */
static void link_send_bytes(const uint8_t *bytes, uint8_t len)
{
	struct drive_link_packet pkt = {0};
	int64_t now = k_uptime_get();
	uint32_t jitter = 0;
	k_spinlock_key_t key;
	int slot = -1;

	if (len > 2) {
		return;
	}
	if (g.cfg.bt_jitter_ms > 0) {
		jitter = drive_rng_u32(&link_rng) % (uint32_t)(g.cfg.bt_jitter_ms + 1);
	}
	pkt.len = len;
	for (uint8_t i = 0; i < len; i++) {
		pkt.data[i] = bytes[i];
		pkt.drop[i] =
			(drive_rng_u32(&link_rng) % 1000u) < (uint32_t)g.cfg.p_drop_permille;
	}
	pkt.due_ms = now + g.cfg.bt_delay_ms + (int64_t)jitter;
	pkt.used = true;

	key = k_spin_lock(&g_lock);
	for (int i = 0; i < SIM_LINK_QUEUE; i++) {
		if (!g.queue[i].used) {
			slot = i;
			break;
		}
	}
	if (slot >= 0) {
		g.queue[slot] = pkt;
	}
	k_spin_unlock(&g_lock, key);
}

/* ---- Car model --------------------------------------------------------- */

static void finish_run(int64_t now, bool finished, bool timed_out)
{
	k_spinlock_key_t key = k_spin_lock(&g_lock);

	if (!g.done) {
		g.finished = finished;
		g.timed_out = timed_out;
		g.end_ms = now;
		g.done = true;
	}
	k_spin_unlock(&g_lock, key);
	k_sem_give(&drive_done_sem);
}

static void drive_car_thread(void *a, void *b, void *c)
{
	double x = g.course->start.x;
	double y = g.course->start.y;
	double theta = g.course->start_heading;
	double wheel_l = 0.0;
	double wheel_r = 0.0;
	int64_t next = g.sim_start_ms;
	const double dt = (double)DRIVE_STEP_MS / 1000.0;
	const double alpha_motor = 1.0 - exp(-(double)DRIVE_STEP_MS / (double)DRIVE_MOTOR_TAU_MS);
	const double finish_margin = DRIVE_FINISH_PROGRESS_MARGIN_M;

	ARG_UNUSED(a);
	ARG_UNUSED(b);
	ARG_UNUSED(c);

	while (!g.done) {
		double duty_l, duty_r, target_l, target_r, v, omega;
		double err;
		int64_t now;

		next += DRIVE_STEP_MS;
		sleep_until_ms(next);
		if (g.done) {
			break;
		}
		now = k_uptime_get();

		read_signed_duty(&duty_l, &duty_r);
		target_l = duty_l * DRIVE_MAX_SPEED_MPS;
		target_r = duty_r * DRIVE_MAX_SPEED_MPS;
		wheel_l += (target_l - wheel_l) * alpha_motor;
		wheel_r += (target_r - wheel_r) * alpha_motor;

		v = (wheel_l + wheel_r) / 2.0;
		omega = (wheel_r - wheel_l) / DRIVE_TRACK_WIDTH_M;
		theta += omega * dt;
		x += v * cos(theta) * dt;
		y += v * sin(theta) * dt;

		history_push(now, x, y, theta);

		if (g.cfg.trajectory) {
			printk("traj,%s," SIM_UI_VARIANT ",%d,%d,%d,%d,%lld,%d,%d,%d,%d,%d\n",
			       g.course->name, g.cfg.reaction_ms, g.cfg.bt_delay_ms,
			       g.cfg.p_drop_permille, g.cfg.seed,
			       (long long)(now - g.sim_start_ms),
			       (int)lround(x * 1000.0), (int)lround(y * 1000.0),
			       (int)lround(theta * 1000.0),
			       (int)lround(duty_l * 1000.0),
			       (int)lround(duty_r * 1000.0));
		}

		err = path_distance(g.course, x, y, g.path_length);
		{
			k_spinlock_key_t key = k_spin_lock(&g_lock);

			g.error_sum += err;
			if (err > g.error_max) {
				g.error_max = err;
			}
			g.error_count++;
			k_spin_unlock(&g_lock, key);
		}

		{
			k_spinlock_key_t key = k_spin_lock(&g_lock);
			double progress = g.human_progress;

			k_spin_unlock(&g_lock, key);
			if (progress >= g.path_length - finish_margin) {
				finish_run(now, true, false);
				break;
			}
		}
		if (footprint_touches_wall(g.course, x, y, theta)) {
			k_spinlock_key_t key = k_spin_lock(&g_lock);

			g.wall_hits++;
			k_spin_unlock(&g_lock, key);
			finish_run(now, false, false);
			break;
		}
		if (now - g.sim_start_ms >= g.cfg.max_time_ms) {
			finish_run(now, false, true);
			break;
		}
	}
}

/* ---- Human model ------------------------------------------------------- */

#if !defined(SIM_UI_BUTTONS)
static double gauss_noise(void)
{
	double n = drive_rng_gauss(&human_rng);

	if (g.cfg.thumb_noise <= 0) {
		return 0.0;
	}
	return n * (double)g.cfg.thumb_noise;
}

static int slider_byte(double command)
{
	double v = 128.0 + DRIVE_SLIDER_SPAN * clampd(command, -1.0, 1.0) + gauss_noise();

	return (int)lround(clampd(v, 2.0, 255.0));
}
#endif

/*
 * Human path follower.  Pure pursuit on the course's waypoint path, using
 * only the pose the human saw reaction_ms ago, then the mental mix
 * left = v + turn, right = v - turn, slider quantisation, per-thumb noise,
 * and the phone app's independent "slider value starts at 0" bug.
 */
static void drive_human_thread(void *a, void *b, void *c)
{
	double progress = 0.0;
#if defined(SIM_UI_TWIN_SLIDERS)
	bool left_touched = false;
	bool right_touched = false;
	bool left_first = g.first_touch_left;
#endif
	int64_t next = g.human_start_ms;

	ARG_UNUSED(a);
	ARG_UNUSED(b);
	ARG_UNUSED(c);

	while (!g.done) {
		struct drive_pose_sample pose = {0};
		struct drive_point target;
		double s_lo, s_hi, dist, s_closest, s_target;
		double dx, dy, d, alpha, kappa, v_actual, omega, diff, turn, v_cmd;
		int64_t now;

		now = k_uptime_get();
		if (now < next) {
			sleep_until_ms(next);
			if (g.done) {
				break;
			}
			now = k_uptime_get();
		}

		if (!history_lookup(now - g.cfg.reaction_ms, &pose)) {
			pose.t_ms = now - g.cfg.reaction_ms;
			pose.x = g.course->start.x;
			pose.y = g.course->start.y;
			pose.theta = g.course->start_heading;
		}

		s_lo = progress - 0.25;
		if (s_lo < 0.0) {
			s_lo = 0.0;
		}
		s_hi = progress + 1.5;
		if (s_hi > g.path_length) {
			s_hi = g.path_length;
		}
		s_closest = path_project(g.course, pose.x, pose.y, s_lo, s_hi, &dist);
		if (s_closest > progress) {
			progress = s_closest;
		}
		{
			k_spinlock_key_t key = k_spin_lock(&g_lock);

			if (progress > g.human_progress) {
				g.human_progress = progress;
			}
			k_spin_unlock(&g_lock, key);
		}

		s_target = progress + DRIVE_LOOKAHEAD_M;
		if (s_target > g.path_length) {
			s_target = g.path_length;
		}
		path_point_at(g.course, s_target, &target);

		dx = target.x - pose.x;
		dy = target.y - pose.y;
		d = hypot(dx, dy);
		if (d < 0.02) {
			alpha = 0.0;
			kappa = 0.0;
		} else {
			alpha = wrap_pi(atan2(dy, dx) - pose.theta);
			kappa = 2.0 * sin(alpha) / d;
		}

		/* Normalised speed command [0, 1], then split the differential. */
		v_cmd = DRIVE_CRUISE_COMMAND;
		v_actual = v_cmd * 0.63 * DRIVE_MAX_SPEED_MPS;
		omega = v_actual * kappa;
		diff = omega * DRIVE_TRACK_WIDTH_M / 2.0;
		turn = -diff / (0.63 * DRIVE_MAX_SPEED_MPS);

#if defined(SIM_UI_BUTTONS)
		{
			uint8_t command;

			/*
			 * Variant C: bang-bang buttons.  Spin towards the
			 * look-ahead point while the bearing error is large,
			 * otherwise press forward; stop at the end of the path.
			 */
			if (progress >= g.path_length - DRIVE_FINISH_PROGRESS_MARGIN_M) {
				command = 0x06; /* stop */
			} else if (fabs(alpha) > DRIVE_BUTTON_TURN_RAD) {
				command = (alpha > 0.0) ? 0x04 : 0x05; /* left / right */
			} else {
				command = 0x02; /* forward */
			}
			link_send_bytes(&command, 1);
		}
#elif defined(SIM_UI_JOYSTICK)
		{
			/*
			 * Variant B: no mental mixing.  Send throttle = v and
			 * turn separately and let the firmware mix them.  A
			 * released (zero) command is the centred joystick:
			 * 128,128, which is stop.
			 */
			int throttle_byte = slider_byte(v_cmd);
			int turn_byte = slider_byte(turn);
			uint8_t pkt[2];

			if (v_cmd <= 1e-9 && fabs(turn) <= 1e-9) {
				throttle_byte = 128;
				turn_byte = 128;
			}
			pkt[0] = (uint8_t)throttle_byte;
			pkt[1] = (uint8_t)turn_byte;
			link_send_bytes(pkt, 2);
		}
#else
		{
			double left_cmd = clampd(v_cmd + turn, -1.0, 1.0);
			double right_cmd = clampd(v_cmd - turn, -1.0, 1.0);
			int left_byte = slider_byte(left_cmd);
			int right_byte = slider_byte(right_cmd);
			uint8_t out_x, out_y;
			uint8_t pkt[2];

			/*
			 * Phone app first-touch bug: both slider values start at 0
			 * while the UI shows them at 128.  The first touch of one
			 * slider sends that slider with the other side still 0;
			 * the other slider is touched on the next update.
			 */
			if (!left_touched && !right_touched) {
				if (left_first) {
					left_touched = true;
				} else {
					right_touched = true;
				}
			} else if (!left_touched) {
				left_touched = true;
			} else if (!right_touched) {
				right_touched = true;
			}
			out_x = left_touched ? (uint8_t)left_byte : 0;
			out_y = right_touched ? (uint8_t)right_byte : 0;
			pkt[0] = out_x;
			pkt[1] = out_y;
			link_send_bytes(pkt, 2);
		}
#endif

		next += g.cfg.update_ms;
		if (next <= now) {
			next = now + g.cfg.update_ms;
		}
	}
}

/* ---- Link thread ------------------------------------------------------- */

static void drive_link_thread(void *a, void *b, void *c)
{
	ARG_UNUSED(a);
	ARG_UNUSED(b);
	ARG_UNUSED(c);

	while (!g.done) {
		int slot = -1;
		int64_t best = INT64_MAX;
		struct drive_link_packet pkt;
		int64_t now = k_uptime_get();
		k_spinlock_key_t key = k_spin_lock(&g_lock);

		for (int i = 0; i < SIM_LINK_QUEUE; i++) {
			if (g.queue[i].used && !g.queue[i].started &&
			    g.queue[i].due_ms < best) {
				best = g.queue[i].due_ms;
				slot = i;
			}
		}
		if (slot >= 0 && best <= now) {
			g.queue[slot].started = true;
			pkt = g.queue[slot];
		} else {
			slot = -1;
		}
		k_spin_unlock(&g_lock, key);

		if (slot < 0) {
			k_sleep(K_MSEC(1));
			continue;
		}

		for (int i = 0; i < pkt.len; i++) {
			bool drop;
			uint8_t byte;

			if (i > 0) {
				k_sleep(K_MSEC(SIM_BYTE_GAP_MS));
			}
			if (g.done) {
				break;
			}
			drop = pkt.drop[i];
			byte = pkt.data[i];
			if (drop) {
#if !defined(SIM_UI_BUTTONS)
				link_drop(k_uptime_get());
#endif
			} else {
				(void)uart_emul_put_rx_data(sim_uart1, &byte, 1);
			}
		}
		key = k_spin_lock(&g_lock);
		g.queue[slot].used = false;
		k_spin_unlock(&g_lock, key);
	}
}

/* ---- Threads and public API ------------------------------------------- */

K_THREAD_DEFINE(drive_car_tid, SIM_CAR_STACK, drive_car_thread, NULL, NULL, NULL, SIM_CAR_PRIO, 0,
		SYS_FOREVER_MS);
K_THREAD_DEFINE(drive_human_tid, SIM_HUMAN_STACK, drive_human_thread, NULL, NULL, NULL,
		SIM_HUMAN_PRIO, 0, SYS_FOREVER_MS);
K_THREAD_DEFINE(drive_link_tid, SIM_LINK_STACK, drive_link_thread, NULL, NULL, NULL, SIM_LINK_PRIO,
		0, SYS_FOREVER_MS);

const char *drive_variant_name(void)
{
	return SIM_UI_VARIANT;
}

void drive_sim_start(const struct drive_config *config)
{
	memset(&g, 0, sizeof(g));
	memset(&result, 0, sizeof(result));
	result_ready = false;

	g.cfg = *config;
	g.course = drive_course_by_index(config->course);
	g.path_length = path_length(g.course);
	g.sim_start_ms = k_uptime_get();
	g.human_start_ms = g.sim_start_ms + g.cfg.bt_delay_ms + g.cfg.bt_jitter_ms +
			   DRIVE_CONNECT_CHIME_MS + DRIVE_START_AFTER_CONNECT_MS;

	drive_rng_seed(&human_rng, g.cfg.seed, 1);
	drive_rng_seed(&link_rng, g.cfg.seed, 2);
	drive_rng_seed(&touch_rng, g.cfg.seed, 3);
	g.first_touch_left = (drive_rng_u32(&touch_rng) & 1u) == 0u;

	history_push(g.sim_start_ms, g.course->start.x, g.course->start.y,
		     g.course->start_heading);

	k_thread_start(drive_car_tid);
	k_thread_start(drive_human_tid);
	k_thread_start(drive_link_tid);

	/* The app's "connect" button: x = 0 (two bytes in A/B, one in C). */
#if defined(SIM_UI_BUTTONS)
	{
		uint8_t connect = 0x00;

		link_send_bytes(&connect, 1);
	}
#else
	{
		uint8_t connect[2] = {0x00, 0x00};

		link_send_bytes(connect, 2);
	}
#endif
}

bool drive_sim_wait(int timeout_ms)
{
	return k_sem_take(&drive_done_sem, K_MSEC(timeout_ms)) == 0;
}

void drive_sim_force_timeout(void)
{
	k_spinlock_key_t key = k_spin_lock(&g_lock);
	bool give = false;

	if (!g.done) {
		g.timed_out = true;
		g.end_ms = k_uptime_get();
		g.done = true;
		give = true;
	}
	k_spin_unlock(&g_lock, key);
	if (give) {
		k_sem_give(&drive_done_sem);
	}
}

void drive_sim_stop(void)
{
	int64_t end;
	k_spinlock_key_t key;

	/* Let the model threads notice done and leave their loops. */
	k_sleep(K_MSEC(150));

	key = k_spin_lock(&g_lock);
	if (g.end_ms == 0) {
		g.end_ms = k_uptime_get();
	}
	end = g.end_ms;
	if (g.phase_odd && end > g.swap_since) {
		g.swapped_ms += end - g.swap_since;
		g.phase_odd = false;
	}
	result.course = g.course;
	result.finished = g.finished;
	result.wall_hits = g.wall_hits;
	result.timed_out = g.timed_out;
	result.end_reason_ms = end;
	result.lap_time_ms = g.finished ? (end - g.human_start_ms) : -1;
	result.mean_path_error_m = g.error_count > 0 ? g.error_sum / g.error_count : 0.0;
	result.max_path_error_m = g.error_max;
	result.swapped_ms = g.swapped_ms;
	result.elapsed_ms = (double)(end - g.sim_start_ms);
	k_spin_unlock(&g_lock, key);
	result_ready = true;
}

const struct drive_result *drive_sim_result(void)
{
	return result_ready ? &result : &result;
}
