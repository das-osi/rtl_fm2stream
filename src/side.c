#include <math.h>
#include <string.h>
#include "side.h"
#include "fft.h"

#define KEEP			0.985f		/* decision-directed: share of the last block's estimate (0.96 follows a little better, but leaves single tones in the silence) */
#define SMOOTH			0.10f		/* noise level: about 50 ms */
#define OVER			1.0f		/* the noise is taken this much stronger: 0.6 keeps a little more stereo and noise */
#define FLOOR			0.056f		/* the lowest gain, -25 dB */
#ifndef HINT
#define HINT			0.5f		/* how much of the L-R that L+R lets expect is believed */
#endif
#define RATIO_SMOOTH	0.01f		/* L-R against L+R: about half a second, */
#define RATIO_BINS		4			/* and this many bins to each side */
#define SPLIT_BIN		21			/* 2 kHz, for the status */
#define CAP_STEP		(1.0f / 16384.0f)	/* all of it in or out in a third of a second */

void side_init(struct side *s)
{
	int k;
	memset(s, 0, sizeof(*s));
	for (k = 0; k < SIDE_N; k++) s->win[k] = sinf((float) M_PI * (float) k / SIDE_N);		/* squared: Hann, adds up to 1 */
}

static void block(struct side *s)
{
	float re[SIDE_N], im[SIDE_N], raw[SIDE_BINS + 4], x_re[SIDE_BINS], x_im[SIDE_BINS], sm = s->blocks < 10 ? 1.0f / (float) (s->blocks + 1) : SMOOTH;
	float pw[SIDE_BINS], mid[SIDE_BINS], rs = s->blocks < 100 ? 1.0f / (float) (s->blocks + 1) : RATIO_SMOOTH;
	float kept[2] = { 0, 0 }, all[2] = { 0, 0 };
	int k;
	memmove(s->out, s->out + SIDE_HOP, SIDE_HOP * sizeof(float));
	memset(s->out + SIDE_HOP, 0, SIDE_HOP * sizeof(float));
	if (s->blocks < 1000) s->blocks++;
	/* L+R has 20 dB less noise: it tells where something plays */
	for (k = 0; k < SIDE_N; k++) { re[k] = s->sum[(s->pos + k) % SIDE_N] * s->win[k]; im[k] = 0; }
	fft(re, im, SIDE_N, 0);
	for (k = 0; k < SIDE_BINS; k++) mid[k] = re[k] * re[k] + im[k] * im[k];
	/* both at once: L-R in the real part, the quadrature in the imaginary one */
	for (k = 0; k < SIDE_N; k++) { int p = (s->pos + k) % SIDE_N; re[k] = s->dif[p] * s->win[k]; im[k] = s->quad[p] * s->win[k]; }
	fft(re, im, SIDE_N, 0);
	for (k = 0; k < SIDE_BINS; k++)
	{
		int j = (SIDE_N - k) % SIDE_N;
		float a = 0.5f * (im[k] + im[j]), b = 0.5f * (re[j] - re[k]);
		x_re[k] = 0.5f * (re[k] + re[j]); x_im[k] = 0.5f * (im[k] - im[j]);
		raw[k + 2] = a * a + b * b;
	}
	raw[1] = raw[3]; raw[0] = raw[4]; raw[SIDE_BINS + 2] = raw[SIDE_BINS]; raw[SIDE_BINS + 3] = raw[SIDE_BINS - 1];
	for (k = 0; k < SIDE_BINS; k++)
	{
		float q = (raw[k] + raw[k + 4]) / 9 + (raw[k + 1] + raw[k + 3]) * 2 / 9 + raw[k + 2] / 3;
		pw[k] = x_re[k] * x_re[k] + x_im[k] * x_im[k];
		s->noise[k] += sm * (q - s->noise[k]);
		s->side_avg[k] += rs * (pw[k] - s->noise[k] - s->side_avg[k]);
		s->mid_avg[k] += rs * (mid[k] - s->mid_avg[k]);
	}
	for (k = 0; k < SIDE_BINS; k++)
	{
		float p = pw[k], si = 0, mi = 1e-20f, q, n, x, g;
		int j, to = k + RATIO_BINS < SIDE_BINS ? k + RATIO_BINS : SIDE_BINS - 1;
		for (j = k > RATIO_BINS ? k - RATIO_BINS : 0; j <= to; j++) { si += s->side_avg[j]; mi += s->mid_avg[j]; }
		n = OVER * s->noise[k] + 1e-20f;
		x = p / n - 1;
		x = KEEP * s->power[k] / n + (1 - KEEP) * (x > 0 ? x : 0);
		/* what plays in L+R now is in L-R as well, by as much as it was so far: no waiting for it to stand out of the noise */
		q = HINT * si / mi * mid[k] / n;
		if (x < q) x = q;
		g = x / (1 + x);
		s->power[k] = g * g * p;
		if (g < FLOOR) g = FLOOR;
		x = p - s->noise[k];
		q = 0.1f * s->noise[k];				/* (so that a programme in mono does not read as noise over noise) */
		all[k >= SPLIT_BIN] += x + q; kept[k >= SPLIT_BIN] += g * g * x + q;
		x_re[k] *= g; x_im[k] *= g;
	}
	for (k = 0; k < 2; k++) { s->all[k] += 0.01f * (all[k] - s->all[k]); s->kept[k] += 0.01f * (kept[k] - s->kept[k]); }
	for (k = 0; k < SIDE_BINS; k++)
	{
		re[k] = x_re[k]; im[k] = x_im[k];
		if (k > 0 && k < SIDE_N / 2) { re[SIDE_N - k] = x_re[k]; im[SIDE_N - k] = -x_im[k]; }
	}
	fft(re, im, SIDE_N, 1);
	for (k = 0; k < SIDE_N; k++) s->out[k] += re[k] * s->win[k] / SIDE_N;
}

void side_process(struct side *s, float *sum, float *dif, const float *quad, int n, int on)
{
	int i;
	for (i = 0; i < n; i++)
	{
		int p = s->pos;
		float l = sum[i], d = dif[i];
		if (s->cap < s->cap_to) { s->cap += CAP_STEP; if (s->cap > s->cap_to) s->cap = s->cap_to; }
		else if (s->cap > s->cap_to) { s->cap -= CAP_STEP; if (s->cap < s->cap_to) s->cap = s->cap_to; }
		sum[i] = s->sum[p];
		dif[i] = s->cap * (on ? s->out[p % SIDE_HOP] : s->dif[p]);
		s->sum[p] = l; s->dif[p] = d; s->quad[p] = quad[i];
		s->pos = (p + 1) % SIDE_N;
		if (on && s->pos % SIDE_HOP == 0) block(s);
	}
}

void side_kept(const struct side *s, float *lo, float *hi)
{
	float g[2];
	int k;
	for (k = 0; k < 2; k++) { g[k] = s->all[k] > 1e-12f ? s->kept[k] / s->all[k] : 1; g[k] = s->cap * (g[k] <= 0 ? 0 : g[k] >= 1 ? 1 : sqrtf(g[k])); }
	*lo = g[0]; *hi = g[1];
}
