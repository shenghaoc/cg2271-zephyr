/*
 * Small, seedable PRNG for the drivability models.
 *
 * native_sim has a seedable entropy driver, but it is a single global
 * device seeded from the command line (--seed) and its stream is shared
 * with anything else in Zephyr that consumes entropy.  The scenario seed
 * is a run-time parameter, and each model needs its own reproducible stream,
 * so we use xoshiro256** with a SplitMix64 seed expander here.  This is
 * plain C with no dependency beyond the C library.
 */

#ifndef DRIVE_RNG_H_
#define DRIVE_RNG_H_

#include <math.h>
#include <stdint.h>

struct drive_rng {
	uint64_t s[4];
};

static inline uint64_t drive_rng_splitmix(uint64_t *x)
{
	uint64_t z = (*x += 0x9e3779b97f4a7c15ULL);

	z = (z ^ (z >> 30)) * 0xbf58476d1ce4e5b9ULL;
	z = (z ^ (z >> 27)) * 0x94d049bb133111ebULL;
	return z ^ (z >> 31);
}

static inline uint64_t drive_rng_rotl(uint64_t x, int k)
{
	return (x << k) | (x >> (64 - k));
}

/* stream separates the human, link and touch-order streams of one seed */
static inline void drive_rng_seed(struct drive_rng *r, uint32_t seed, uint32_t stream)
{
	uint64_t x = ((uint64_t)seed << 32) ^ ((uint64_t)stream * 0xd6e8feb86659fd93ULL) ^
		     0xa0761d6478bd642fULL;

	for (int i = 0; i < 4; i++) {
		r->s[i] = drive_rng_splitmix(&x);
	}
}

static inline uint64_t drive_rng_u64(struct drive_rng *r)
{
	const uint64_t result = drive_rng_rotl(r->s[1] * 5, 7) * 9;
	const uint64_t t = r->s[1] << 17;

	r->s[2] ^= r->s[0];
	r->s[3] ^= r->s[1];
	r->s[1] ^= r->s[2];
	r->s[0] ^= r->s[3];
	r->s[2] ^= t;
	r->s[3] = drive_rng_rotl(r->s[3], 45);
	return result;
}

static inline uint32_t drive_rng_u32(struct drive_rng *r)
{
	return (uint32_t)(drive_rng_u64(r) >> 32);
}

/* uniform double in [0, 1) */
static inline double drive_rng_unit(struct drive_rng *r)
{
	return (double)(drive_rng_u64(r) >> 11) * (1.0 / 9007199254740992.0);
}

/* standard normal via Box-Muller */
static inline double drive_rng_gauss(struct drive_rng *r)
{
	double u1 = drive_rng_unit(r);
	double u2 = drive_rng_unit(r);

	if (u1 <= 0.0) {
		u1 = 1e-12;
	}
	return sqrt(-2.0 * log(u1)) * cos(6.283185307179586 * u2);
}

#endif /* DRIVE_RNG_H_ */
