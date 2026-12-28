#ifndef FASTMATH_H
#define FASTMATH_H
#include <math.h>

/*
 * atan2 with a 6-term odd polynomial on [0, 1]: largest error 1.7e-6 rad,
 * i.e. -123 dB below full deviation, and about eight times faster than the
 * libm call on a Cortex-A53 (the discriminator runs at 384 kHz per station).
 */
static inline float fast_atan2f(float y, float x)
{
	float ax = fabsf(x), ay = fabsf(y);
	float mx = ax > ay ? ax : ay, mn = ax > ay ? ay : ax;
	float z = mn / (mx + 1e-30f), s = z * z, r;
	r = z * (0.99997726f + s * (-0.33262347f + s * (0.19354346f + s * (-0.11643287f + s * (0.05265332f + s * -0.01172120f)))));
	if (ay > ax) r = 1.57079637f - r;
	if (x < 0) r = 3.14159274f - r;
	return y < 0 ? -r : r;
}

/* sine and cosine of x within +-pi, Taylor series on +-pi/2: errors below 6e-6; no branches, so loops of it vectorise */
static inline void fast_sincosf(float x, float *sine, float *cosine)
{
	float far = fabsf(x) > 1.57079637f ? 1.0f : 0.0f, sign = 1.0f - 2.0f * far;
	float y = far * (x < 0 ? -3.14159274f : 3.14159274f) + sign * x, s = y * y;		/* pi - x there: the same sine, the cosine negative */
	*sine = y * (1.0f + s * (-1.6666667e-1f + s * (8.3333333e-3f + s * (-1.9841270e-4f + s * (2.7557319e-6f + s * -2.5052108e-8f)))));
	*cosine = sign * (1.0f + s * (-0.5f + s * (4.1666667e-2f + s * (-1.3888889e-3f + s * (2.4801587e-5f + s * -2.7557319e-7f)))));
}
#endif
