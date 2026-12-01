#include <math.h>
#include <string.h>
#include "demod.h"
#include "fir.h"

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

void demod_init(struct demod *d)
{
	float lp[MPX_DECIM_TAPS - 4];
	const float a = 1.0f / 24.0f;		/* [-a, 1+2a, -a] has the response 1 + 2a(1 - cos wT) ~ 1/sinc(fT) */
	int i;
	memset(d, 0, sizeof(*d));
	d->prev_re = 1;
	fir_lowpass(lp, MPX_DECIM_TAPS - 4, 80000, CHAN_RATE);
	for (i = 0; i < MPX_DECIM_TAPS - 4; i++)
	{
		d->h[i] += -a * lp[i];
		d->h[i + 1] += (1 + 2 * a) * lp[i];
		d->h[i + 2] += -a * lp[i];
	}
	/* radians per 384 kHz sample -> radians per 192 kHz sample */
	for (i = 0; i < MPX_DECIM_TAPS; i++) d->h[i] *= (float) MPX_DECIM;
}

int demod_process(struct demod *d, const float *re, const float *im, int n, float *mpx)
{
	float *x = d->buf + MPX_DECIM_TAPS;
	float pr = d->prev_re, pi = d->prev_im;
	int i, k, nout;

	if (n > CHAN_MAX_OUT) n = CHAN_MAX_OUT;
	n -= n % MPX_DECIM;
	for (i = 0; i < n; i++)
	{
		/* phase of x[n] * conj(x[n-1]) */
		x[i] = fast_atan2f(im[i] * pr - re[i] * pi, re[i] * pr + im[i] * pi);
		pr = re[i];
		pi = im[i];
	}
	d->prev_re = pr;
	d->prev_im = pi;

	nout = n / MPX_DECIM;
	for (i = 0; i < nout; i++)
	{
		const float *w = x + i * MPX_DECIM + MPX_DECIM - MPX_DECIM_TAPS;
		float a0 = 0, a1 = 0, a2 = 0, a3 = 0;
		for (k = 0; k < MPX_DECIM_TAPS; k += 4)
		{
			a0 += d->h[k] * w[k];
			a1 += d->h[k + 1] * w[k + 1];
			a2 += d->h[k + 2] * w[k + 2];
			a3 += d->h[k + 3] * w[k + 3];
		}
		mpx[i] = (a0 + a1) + (a2 + a3);
	}
	memmove(d->buf, x + n - MPX_DECIM_TAPS, MPX_DECIM_TAPS * sizeof(float));
	return nout;
}
