#include <math.h>
#include <string.h>
#include "track.h"
#include "fir.h"
#include "fastmath.h"

#define FOLLOW_HZ	8000		/* what of the modulation is followed: 8 kHz is better than 12 and 16 by 1..4 dB at the threshold */
#define PASS_HZ		40000		/* +-30 and +-50 kHz are worse by up to 1 dB */

void track_init(struct track *t)
{
	memset(t, 0, sizeof(*t));
	fir_sym_lowpass(t->follow, FOLLOW_HZ, CHAN_RATE);
	fir_sym_lowpass(t->pass, PASS_HZ, CHAN_RATE);
}

static void keep_history(float *x, int n) { memmove(x, x + n, TRACK_HIST * sizeof(float)); }

void track_process(struct track *t, const float *re, const float *im, int n, float *out_re, float *out_im)
{
	float *xr = t->in_re + TRACK_HIST, *xi = t->in_im + TRACK_HIST, *f = t->freq + TRACK_HIST;
	float *br = t->back_re + TRACK_HIST, *bi = t->back_im + TRACK_HIST, *cr = t->rot_re + TRACK_HIST, *ci = t->rot_im + TRACK_HIST;
	float slow[CHAN_MAX_OUT];
	double p = t->phase;
	int i;

	if (n > CHAN_MAX_OUT) n = CHAN_MAX_OUT;
	memcpy(xr, re, (size_t) n * sizeof(float));
	memcpy(xi, im, (size_t) n * sizeof(float));
	for (i = 0; i < n; i++) f[i] = fast_atan2f(xi[i] * xr[i - 1] - xr[i] * xi[i - 1], xr[i] * xr[i - 1] + xi[i] * xi[i - 1]);
	fir_sym(t->follow, f, n, slow);
	for (i = 0; i < n; i++)
	{
		p += slow[i];
		if (p > M_PI) p -= 2 * M_PI; else if (p < -M_PI) p += 2 * M_PI;
		slow[i] = (float) p;
	}
	t->phase = p;
	for (i = 0; i < n; i++) fast_sincosf(slow[i], &ci[i], &cr[i]);
	for (i = 0; i < n; i++)
	{
		float x = xr[i - FIR_SYM_DELAY], y = xi[i - FIR_SYM_DELAY];
		br[i] = x * cr[i] + y * ci[i];
		bi[i] = y * cr[i] - x * ci[i];
	}
	fir_sym(t->pass, br, n, out_re);
	fir_sym(t->pass, bi, n, out_im);
	for (i = 0; i < n; i++)
	{
		float x = out_re[i], y = out_im[i], c = cr[i - FIR_SYM_DELAY], s = ci[i - FIR_SYM_DELAY];
		out_re[i] = x * c - y * s;
		out_im[i] = x * s + y * c;
	}
	keep_history(t->in_re, n); keep_history(t->in_im, n); keep_history(t->freq, n);
	keep_history(t->back_re, n); keep_history(t->back_im, n);
	keep_history(t->rot_re, n); keep_history(t->rot_im, n);
}
