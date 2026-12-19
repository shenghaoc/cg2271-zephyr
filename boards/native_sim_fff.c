/*
 * The fake PWM driver (boards/native_sim.overlay) is built on FFF, whose
 * globals each program must define once. The tests define them in their own
 * source; this file does it for the plain native_sim build of the app.
 * Not built for frdm_kl25z.
 */
#include <zephyr/fff.h>

DEFINE_FFF_GLOBALS;
