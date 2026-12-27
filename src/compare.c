#include <math.h>
#include <stdlib.h>
#include <string.h>
#include "compare.h"
#include "fft.h"

#define RATE		48000.0
#define BINS		641							/* up to 15 kHz */
#define FIRST		13							/* from 0.3 kHz */
#define PIECE		93							/* spectra averaged together: 2 s; the streams' clocks may differ by no more than that shows */
#define GROUP		12							/* bins sharing one gain: 280 Hz */
#define GROUPS		((BINS - 8) / GROUP)
#define LOUD		6							/* the loudest cells of a group in a piece: there noise does not count, and the gain is read */
#define PIECES		16							/* kept for the gain */
#define MIN_SNR		3.0f						/* dB: when neither has more in common with the other, they are not the same thing, or not lined up */
#define MIN_LEVEL	1e-5						/* programme power (L+R)/2 squared: -50 dBFS */

struct compare
{
	float win[CMP_N], weight[BINS];
	float re[CMP_N], im[CMP_N];
	/* the piece in progress */
	int n;
	double u[BINS], v[BINS], xr[BINS], xi[BINS];
	float loud_h[GROUPS][LOUD], loud_u[GROUPS][LOUD], loud_v[GROUPS][LOUD];
	/* all pieces */
	int total, pieces;
	double pa[BINS], pb[BINS], s[BINS];
	double gu[PIECES][GROUPS], gv[PIECES][GROUPS];
};

/* ITU-R BS.468 noise weighting, amplitude, 0 dB at 1 kHz */
static double weight468(double f)
{
	double f2 = f * f, h1 = -4.737338981378384e-24 * f2 * f2 * f2 + 2.043828333606125e-15 * f2 * f2 - 1.363894795463638e-7 * f2 + 1;
	double h2 = 1.306612257412824e-19 * f2 * f2 * f - 2.118150887518656e-11 * f2 * f + 5.559488023498642e-4 * f;
	return 1.246332637532143e-4 * f / sqrt(h1 * h1 + h2 * h2) * 8.128305161640991;
}

struct compare *compare_new(void)
{
	struct compare *c = calloc(1, sizeof(*c));
	int i;
	if (!c) return NULL;
	for (i = 0; i < CMP_N; i++) c->win[i] = (float) (0.5 - 0.5 * cos(2 * M_PI * i / CMP_N));
	for (i = 0; i < BINS; i++) { double w = weight468(i * RATE / CMP_N); c->weight[i] = (float) (w * w); }
	return c;
}
void compare_free(struct compare *c) { free(c); }
float compare_seconds(const struct compare *c) { return (float) (c->pieces * PIECE * CMP_HOP / RATE); }

static void piece_done(struct compare *c)
{
	const double m = PIECE;
	int i, g, k;
	for (i = 0; i < BINS; i++)
	{
		double u = c->u[i] / m, v = c->v[i] / m, x2 = (c->xr[i] * c->xr[i] + c->xi[i] * c->xi[i]) / (m * m);
		double own = (u * v - x2) / (m * 0.7);		/* what an average of m has in common by chance (half overlapping: 0.7 of them count) */
		c->pa[i] += c->u[i]; c->pb[i] += c->v[i];
		if (x2 > own) c->s[i] += sqrt(x2 - own) * m;
	}
	for (g = 0; g < GROUPS; g++)
	{
		double gu = 0, gv = 0;
		for (k = 0; k < LOUD; k++) { gu += c->loud_u[g][k]; gv += c->loud_v[g][k]; }
		c->gu[c->pieces % PIECES][g] = gu; c->gv[c->pieces % PIECES][g] = gv;
	}
	c->total += PIECE;
	c->pieces++;
	c->n = 0;
	memset(c->u, 0, sizeof(c->u)); memset(c->v, 0, sizeof(c->v)); memset(c->xr, 0, sizeof(c->xr)); memset(c->xi, 0, sizeof(c->xi));
	memset(c->loud_h, 0, sizeof(c->loud_h)); memset(c->loud_u, 0, sizeof(c->loud_u)); memset(c->loud_v, 0, sizeof(c->loud_v));
}

void compare_feed(struct compare *c, const float *a, uint64_t ia, const float *b, uint64_t ib, unsigned size)
{
	int i, g, k;
	/* both in one transform: a real, b imaginary */
	for (i = 0; i < CMP_N; i++)
	{
		const float *p = a + 2 * ((ia + (uint64_t) i) % size), *q = b + 2 * ((ib + (uint64_t) i) % size);
		c->re[i] = 0.5f * (p[0] + p[1]) * c->win[i];
		c->im[i] = 0.5f * (q[0] + q[1]) * c->win[i];
	}
	fft(c->re, c->im, CMP_N, 0);
	for (i = 1; i < BINS; i++)
	{
		float r1 = c->re[i], i1 = c->im[i], r2 = c->re[CMP_N - i], i2 = c->im[CMP_N - i];
		float ar = 0.5f * (r1 + r2), ai = 0.5f * (i1 - i2), br = 0.5f * (i1 + i2), bi = 0.5f * (r2 - r1);
		float u = ar * ar + ai * ai, v = br * br + bi * bi, h = u * v;
		c->u[i] += u; c->v[i] += v;
		c->xr[i] += ar * br + ai * bi; c->xi[i] += ai * br - ar * bi;
		g = (i - 8) / GROUP;
		if (i < 8 || g >= GROUPS || h <= c->loud_h[g][LOUD - 1]) continue;
		for (k = LOUD - 1; k > 0 && c->loud_h[g][k - 1] < h; k--) { c->loud_h[g][k] = c->loud_h[g][k - 1]; c->loud_u[g][k] = c->loud_u[g][k - 1]; c->loud_v[g][k] = c->loud_v[g][k - 1]; }
		c->loud_h[g][k] = h; c->loud_u[g][k] = u; c->loud_v[g][k] = v;
	}
	if (++c->n == PIECE) piece_done(c);
}

int compare_result(struct compare *c, float *snr_a, float *snr_b)
{
	int np = c->pieces < PIECES ? c->pieces : PIECES, keep = np / 4 > 3 ? np / 4 : 3, i, g, k, j;
	double lg[GROUPS], sm[GROUPS], prog = 0, na = 0, nb = 0, plain = 0;
	*snr_a = *snr_b = 0;
	if (!np) return -1;
	/* the level of b against a, by group: from the loudest pieces, smoothed over five groups */
	for (g = 0; g < GROUPS; g++)
	{
		char used[PIECES] = { 0 };
		double u = 1e-30, v = 1e-30;
		for (k = 0; k < keep && k < np; k++)
		{
			int best = -1;
			for (j = 0; j < np; j++) if (!used[j] && (best < 0 || c->gu[j][g] + c->gv[j][g] > c->gu[best][g] + c->gv[best][g])) best = j;
			used[best] = 1; u += c->gu[best][g]; v += c->gv[best][g];
		}
		lg[g] = 0.5 * log(v / u);
	}
	for (g = 0; g < GROUPS; g++)
	{
		sm[g] = 0;
		for (k = -2; k <= 2; k++) { int q = g + k < 0 ? 0 : (g + k >= GROUPS ? GROUPS - 1 : g + k); sm[g] += lg[q] / 5; }
	}
	for (i = FIRST; i < BINS; i++)
	{
		double pos = (i - 14.0) / GROUP, fr, gain, w = c->weight[i], p, a, b;
		int lo = pos < 0 ? 0 : (int) pos;
		if (lo > GROUPS - 2) lo = GROUPS - 2;
		fr = pos - lo; if (fr < 0) fr = 0; if (fr > 1) fr = 1;
		gain = exp(sm[lo] + fr * (sm[lo + 1] - sm[lo]));
		p = c->s[i] / gain;												/* the programme, at a's level */
		a = c->pa[i] - p; if (a < 1e-3 * c->pa[i]) a = 1e-3 * c->pa[i];		/* -30 dB: the gain is not known better than that */
		b = c->pb[i] - c->s[i] * gain; if (b < 1e-3 * c->pb[i]) b = 1e-3 * c->pb[i];
		prog += w * p; na += w * a; nb += w * b / (gain * gain);
		plain += p;
	}
	if (na <= 0 || nb <= 0 || prog <= 0) return -1;
	*snr_a = (float) (10 * log10(prog / na));
	*snr_b = (float) (10 * log10(prog / nb));
	/* Hann window: mean square = 2 sum |X|^2 / (N^2 3/8) */
	if (plain / c->total * 2 / (0.375 * CMP_N * (double) CMP_N) < MIN_LEVEL) return -1;
	return *snr_a < MIN_SNR && *snr_b < MIN_SNR ? -1 : 0;
}
