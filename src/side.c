#include <math.h>
#include <string.h>
#include "side.h"
#include "fft.h"

#ifdef SIDE_TUNE
float side_keep = 0.985f, side_smooth = 0.10f;
#define KEEP side_keep
#define SMOOTH side_smooth
#else
#define KEEP			0.985f		/* decision-directed: share of the last block's estimate (0.96 follows a little better, but leaves single tones in the silence) */
#define SMOOTH			0.10f		/* noise level: about 50 ms */
#endif
#define SPLIT_BIN		21			/* 2 kHz, for the status */
#define FADE			(1.0f / 1024.0f)

void side_strength(struct side *s, int strength)
{
	s->over = strength > 1 ? 0.6f : 1.0f;
	s->floor = strength > 1 ? 0.18f : 0.056f;		/* -15, -25 dB */
}

void side_init(struct side *s)
{
	int k;
	memset(s, 0, sizeof(*s));
	for (k = 0; k < SIDE_N; k++) s->win[k] = sinf((float) M_PI * (float) k / SIDE_N);		/* squared: Hann, adds up to 1 */
	side_strength(s, 1);
}

static void block(struct side *s)
{
	float re[SIDE_N], im[SIDE_N], raw[SIDE_BINS + 4], x_re[SIDE_BINS], x_im[SIDE_BINS], sm = s->blocks < 10 ? 1.0f / (float) (s->blocks + 1) : SMOOTH;
	float kept[2] = { 0, 0 }, all[2] = { 0, 0 };
	int k;
	memmove(s->out, s->out + SIDE_HOP, SIDE_HOP * sizeof(float));
	memset(s->out + SIDE_HOP, 0, SIDE_HOP * sizeof(float));
	if (s->blocks < 1000) s->blocks++;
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
		float q = (raw[k] + raw[k + 4]) / 9 + (raw[k + 1] + raw[k + 3]) * 2 / 9 + raw[k + 2] / 3, p = x_re[k] * x_re[k] + x_im[k] * x_im[k], n, x, g;
		s->noise[k] += sm * (q - s->noise[k]);
		n = s->over * s->noise[k] + 1e-20f;
		x = p / n - 1;
		x = KEEP * s->power[k] / n + (1 - KEEP) * (x > 0 ? x : 0);
		g = x / (1 + x);
		s->power[k] = g * g * p;
		if (g < s->floor) g = s->floor;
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

void side_process(struct side *s, float *sum, float *old, const float *dif, const float *quad, int n, int on)
{
	int i;
	if (!on && s->mix <= 0) s->blocks = 0;
	for (i = 0; i < n; i++)
	{
		int p = s->pos;
		float l = sum[i], o = old[i], to = on && s->blocks > 4 ? 1.0f : 0.0f;
		if (s->mix < to) { s->mix += FADE; if (s->mix > 1) s->mix = 1; }
		else if (s->mix > to) { s->mix -= FADE; if (s->mix < 0) s->mix = 0; }
		if (s->cap < s->cap_to) { s->cap += FADE / 16; if (s->cap > s->cap_to) s->cap = s->cap_to; }
		else if (s->cap > s->cap_to) { s->cap -= FADE / 16; if (s->cap < s->cap_to) s->cap = s->cap_to; }
		sum[i] = s->sum[p];
		old[i] = s->old[p] + s->mix * (s->cap * s->out[p % SIDE_HOP] - s->old[p]);
		s->sum[p] = l; s->old[p] = o; s->dif[p] = dif[i]; s->quad[p] = quad[i];
		s->pos = (p + 1) % SIDE_N;
		if (s->pos % SIDE_HOP == 0 && (on || s->mix > 0)) block(s);
	}
}

void side_kept(const struct side *s, float *lo, float *hi)
{
	float g[2];
	int k;
	for (k = 0; k < 2; k++) { g[k] = s->all[k] > 1e-12f ? s->kept[k] / s->all[k] : 1; g[k] = s->cap * (g[k] <= 0 ? 0 : g[k] >= 1 ? 1 : sqrtf(g[k])); }
	*lo = g[0]; *hi = g[1];
}
