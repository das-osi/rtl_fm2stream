#include <math.h>
#include <stdlib.h>
#include <string.h>
#include "channel.h"
#include "fir.h"

#include "spectrum.h"

const int chan_if_bandwidths[CHAN_IF_CHOICES] = { 250, 200, 150, 110, 80, 60, 40 };
static float u8_table[256];
static float if_h2[CHAN_IF_CHOICES][SPEC_N];		/* |H(f)|^2 of each IF filter per spectrum bin */
static float decim_eq[SPEC_N];						/* 1/|H(f)|^2 of the stage-1 filter: the spectrum is taken after it */
static int if_h2_ready;

/* dot product with four accumulators: vectorises well and keeps rounding error low */
static inline float dot(const float *h, const float *x, int n)
{
	float a0 = 0, a1 = 0, a2 = 0, a3 = 0;
	int k;
	for (k = 0; k < n; k += 4)
	{
		a0 += h[k] * x[k];
		a1 += h[k + 1] * x[k + 1];
		a2 += h[k + 2] * x[k + 2];
		a3 += h[k + 3] * x[k + 3];
	}
	return (a0 + a1) + (a2 + a3);
}

void channel_init(struct channel *c, int if_bw_khz, int shift_hz)
{
	int i;
	for (i = 0; i < 256; i++) u8_table[i] = (i - 127.5f) / 128.0f;
	memset(c, 0, sizeof(*c));
	c->shift_hz = shift_hz;
	c->osc_re = 1;
	c->w_re = cos(2 * M_PI * shift_hz / 1536000.0);
	c->w_im = sin(2 * M_PI * shift_hz / 1536000.0);
	/* anti-alias filter for the decimation to 384 kHz: flat to 130 kHz, -58 dB at 250 kHz, -77 dB at 260 kHz */
	fir_lowpass_win(c->decim_h, CHAN_DECIM_TAPS, 190000, 1536000, FIR_BLACKMAN);
	if (channel_set_if_bandwidth(c, if_bw_khz) < 0) channel_set_if_bandwidth(c, 250);
}

int channel_valid_if_bandwidth(int if_bw_khz)
{
	return if_bw_khz == 40 || if_bw_khz == 60 || if_bw_khz == 80 || if_bw_khz == 110 || if_bw_khz == 150 || if_bw_khz == 200 || if_bw_khz == 250;
}

static void design_if(float *h, int if_bw_khz)
{
	/* -0.1 dB at the nominal band edge, -50 dB 20 kHz beyond it */
	fir_lowpass(h, CHAN_IF_TAPS, if_bw_khz * 500.0 + 10000.0, CHAN_RATE);
}

int channel_set_if_bandwidth(struct channel *c, int if_bw_khz)
{
	if (!channel_valid_if_bandwidth(if_bw_khz)) return -1;
	if (if_bw_khz == c->if_bw_khz) return 0;
	memcpy(c->if_h_old, c->if_h, sizeof(c->if_h));
	design_if(c->if_h, if_bw_khz);
	c->xfade = c->if_bw_khz ? 1 : 0;		/* no fade at the very first setting */
	c->if_bw_khz = if_bw_khz;
	return 0;
}

void channel_if_input(const struct channel *c, const float **re, const float **im, int *n)
{
	*re = c->mid_re + CHAN_IF_TAPS;
	*im = c->mid_im + CHAN_IF_TAPS;
	*n = c->out_len;
}

static void prepare_if_h2(void)
{
	int b, k, n;
	float h[CHAN_IF_TAPS], d[CHAN_DECIM_TAPS];
	if (if_h2_ready) return;
	fir_lowpass_win(d, CHAN_DECIM_TAPS, 190000, 1536000, FIR_BLACKMAN);
	for (k = 0; k < SPEC_N; k++)
	{
		double w = 2 * M_PI * (k - SPEC_N / 2) * SPEC_BIN_HZ / 1536000.0, re = 0, im = 0, h2;
		for (n = 0; n < CHAN_DECIM_TAPS; n++) { re += d[n] * cos(w * n); im -= d[n] * sin(w * n); }
		h2 = re * re + im * im;
		decim_eq[k] = (float) (h2 > 1e-3 ? 1.0 / h2 : 1e3);	/* at most +30 dB of correction */
	}
	for (b = 0; b < CHAN_IF_CHOICES; b++)
	{
		design_if(h, chan_if_bandwidths[b]);
		for (k = 0; k < SPEC_N; k++)
		{
			double w = 2 * M_PI * (k - SPEC_N / 2) / SPEC_N, re = 0, im = 0;
			for (n = 0; n < CHAN_IF_TAPS; n++) { re += h[n] * cos(w * n); im -= h[n] * sin(w * n); }
			if_h2[b][k] = (float) (re * re + im * im);
		}
	}
	if_h2_ready = 1;
}

static int cmp_float(const void *a, const void *b)
{
	float x = *(const float *) a, y = *(const float *) b;
	return x < y ? -1 : x > y;
}

int channel_auto_if(const float *power, float margin_db, int *nb_khz, float *nb_db)
{
	float sorted[SPEC_N], excess[SPEC_N], noise, wanted = 0, best = 0, margin = powf(10.0f, -margin_db / 10.0f);
	int k, b, best_k = SPEC_N / 2;

	prepare_if_h2();
	memcpy(sorted, power, sizeof(sorted));
	qsort(sorted, SPEC_N, sizeof(float), cmp_float);
	noise = sorted[SPEC_N / 5];						/* 20th percentile: the floor between stations */
	for (k = 0; k < SPEC_N; k++)
	{
		int f = (k - SPEC_N / 2) * SPEC_BIN_HZ;
		excess[k] = power[k] > noise ? (power[k] - noise) * decim_eq[k] : 0;	/* what reaches the IF filter, as it was on the air */
		if (f >= -50000 && f <= 50000) wanted += excess[k];
		else if ((f <= -75000 || f >= 75000) && excess[k] > best) { best = excess[k]; best_k = k; }	/* own sidebands stay below -25 dB out here */
	}
	if (nb_khz || nb_db)
	{
		/* the neighbour: its bins within +-50 kHz of the peak; the centroid locates its carrier far more
		 * steadily than the peak bin, which wanders over the whole hump of a modulated signal */
		float nb = 0, moment = 0;
		for (k = 0; k < SPEC_N; k++)
			if (abs(k - best_k) * SPEC_BIN_HZ <= 50000 && abs(k - SPEC_N / 2) * SPEC_BIN_HZ > 50000)
			{
				nb += excess[k];
				moment += excess[k] * (float) (k - SPEC_N / 2);
			}
		if (nb_khz) *nb_khz = nb > 0 ? (int) lrintf(moment / nb * SPEC_BIN_HZ / 1000.0f) : (best_k - SPEC_N / 2) * SPEC_BIN_HZ / 1000;
		if (nb_db) *nb_db = 10.0f * log10f((nb + 1e-20f) / (wanted + 1e-20f));
	}
	if (wanted <= 0) return chan_if_bandwidths[0];
	for (b = 0; b < CHAN_IF_CHOICES; b++)
	{
		float interf = 0;
		for (k = 0; k < SPEC_N; k++)
			if (abs(k - SPEC_N / 2) * SPEC_BIN_HZ >= 60000) interf += excess[k] * if_h2[b][k];
		if (interf < wanted * margin) return chan_if_bandwidths[b];
	}
	return chan_if_bandwidths[CHAN_IF_CHOICES - 1];
}

void channel_process(struct channel *c, const uint8_t *iq, size_t pairs)
{
	float *in_re = c->in_re + CHAN_DECIM_TAPS, *in_im = c->in_im + CHAN_DECIM_TAPS;	/* new samples after the history */
	float *mid_re = c->mid_re + CHAN_IF_TAPS, *mid_im = c->mid_im + CHAN_IF_TAPS;
	size_t i, nout;

	if (pairs > CHAN_MAX_IN) pairs = CHAN_MAX_IN;
	pairs -= pairs % CHAN_DECIM;

	/* u8 -> float, and rotate by +fs/4 (multiply by j^n) to bring the station from -fs/4 to DC;
	 * four samples per step so the j^n pattern (1, j, -1, -j) is fixed and the loop is branch free */
	if (!c->shift_hz)
	{
		/* station at the tuner's centre: no shift, but the converter's DC offset (-0.13 LSB on I and Q
		 * with an RTL2832) would sit on the carrier, so the long-term mean is taken out. It must be
		 * slow, ~10 s: in a quiet passage the station's own carrier is a line within a few Hz of DC,
		 * and an estimate that follows it (0.1 s was tried) notches it out, which put junk only
		 * 20..25 dB below a quiet tone into the audio when the tuning error was under 10 Hz. */
		float sr = 0, si = 0, dr = c->dc_re, di = c->dc_im;
		for (i = 0; i < pairs; i++)
		{
			float re = u8_table[iq[2 * i]], im = u8_table[iq[2 * i + 1]];
			sr += re; si += im;
			in_re[i] = re - dr; in_im[i] = im - di;
		}
		if (pairs) { c->dc_re += 0.001f * (sr / (float) pairs - c->dc_re); c->dc_im += 0.001f * (si / (float) pairs - c->dc_im); }
	}
	else if (c->shift_hz == 1536000 / 4)
	for (i = 0; i < pairs; i += 4)
	{
		const uint8_t *p = iq + 2 * i;
		in_re[i] = u8_table[p[0]];      in_im[i] = u8_table[p[1]];
		in_re[i + 1] = -u8_table[p[3]]; in_im[i + 1] = u8_table[p[2]];
		in_re[i + 2] = -u8_table[p[4]]; in_im[i + 2] = -u8_table[p[5]];
		in_re[i + 3] = u8_table[p[7]];  in_im[i + 3] = -u8_table[p[6]];
	}
	else if (c->shift_hz == -1536000 / 4)		/* tuned below the station: by -fs/4, (-j)^n = 1, -j, -1, j */
	for (i = 0; i < pairs; i += 4)
	{
		const uint8_t *p = iq + 2 * i;
		in_re[i] = u8_table[p[0]];      in_im[i] = u8_table[p[1]];
		in_re[i + 1] = u8_table[p[3]];  in_im[i + 1] = -u8_table[p[2]];
		in_re[i + 2] = -u8_table[p[4]]; in_im[i + 2] = -u8_table[p[5]];
		in_re[i + 3] = -u8_table[p[7]]; in_im[i + 3] = u8_table[p[6]];
	}
	else
	{
		/* any other offset: multiply by a complex oscillator, advanced by one rotation per sample (in
		   float inside the block, the phase carried in double between blocks and put back on the unit
		   circle, so it neither drifts nor jumps) */
		float orr = (float) c->osc_re, oi = (float) c->osc_im, wr = (float) c->w_re, wi = (float) c->w_im;
		double m;
		for (i = 0; i < pairs; i++)
		{
			float re = u8_table[iq[2 * i]], im = u8_table[iq[2 * i + 1]], t;
			in_re[i] = re * orr - im * oi;
			in_im[i] = re * oi + im * orr;
			t = orr * wr - oi * wi;
			oi = orr * wi + oi * wr;
			orr = t;
		}
		m = sqrt((double) orr * orr + (double) oi * oi);
		c->osc_re = orr / m;
		c->osc_im = oi / m;
	}

	/* decimating FIR: one output per CHAN_DECIM inputs; the window ends at the newest sample of each group */
	nout = pairs / CHAN_DECIM;
	for (i = 0; i < nout; i++)
	{
		ptrdiff_t start = (ptrdiff_t) (i * CHAN_DECIM + CHAN_DECIM) - CHAN_DECIM_TAPS;	/* may reach into the history */
		mid_re[i] = dot(c->decim_h, in_re + start, CHAN_DECIM_TAPS);
		mid_im[i] = dot(c->decim_h, in_im + start, CHAN_DECIM_TAPS);
	}
	memmove(c->in_re, in_re + pairs - CHAN_DECIM_TAPS, CHAN_DECIM_TAPS * sizeof(float));
	memmove(c->in_im, in_im + pairs - CHAN_DECIM_TAPS, CHAN_DECIM_TAPS * sizeof(float));

	/* IF filter; after a bandwidth change the old and new filters are cross-faded over this block */
	if (c->xfade)
	{
		float step = 1.0f / (float) (nout > 0 ? nout : 1), a = 0;
		for (i = 0; i < nout; i++, a += step)
		{
			ptrdiff_t start = (ptrdiff_t) i + 1 - CHAN_IF_TAPS;
			c->out_re[i] = (1 - a) * dot(c->if_h_old, mid_re + start, CHAN_IF_TAPS) + a * dot(c->if_h, mid_re + start, CHAN_IF_TAPS);
			c->out_im[i] = (1 - a) * dot(c->if_h_old, mid_im + start, CHAN_IF_TAPS) + a * dot(c->if_h, mid_im + start, CHAN_IF_TAPS);
		}
		c->xfade = 0;
	}
	else
	{
		for (i = 0; i < nout; i++)
		{
			ptrdiff_t start = (ptrdiff_t) i + 1 - CHAN_IF_TAPS;
			c->out_re[i] = dot(c->if_h, mid_re + start, CHAN_IF_TAPS);
			c->out_im[i] = dot(c->if_h, mid_im + start, CHAN_IF_TAPS);
		}
	}
	memmove(c->mid_re, mid_re + nout - CHAN_IF_TAPS, CHAN_IF_TAPS * sizeof(float));
	memmove(c->mid_im, mid_im + nout - CHAN_IF_TAPS, CHAN_IF_TAPS * sizeof(float));
	c->out_len = (int) nout;

	/* envelope ripple and level */
	{
		const float a = 0.279f;		/* one pole, 20 kHz at 384 kHz */
		float env = c->env;
		double sum = 0, sq = 0;
		for (i = 0; i < nout; i++)
		{
			float p = c->out_re[i] * c->out_re[i] + c->out_im[i] * c->out_im[i];
			env += a * (p - env);
			sum += env;
			sq += (double) env * env;
		}
		c->env = env;
		if (nout > 0)
		{
			double mean = sum / nout, var = sq / nout - mean * mean;
			c->level_db = (float) (10 * log10(mean + 1e-20));
			c->am_percent = mean > 0 && var > 0 ? (float) (100 * sqrt(var) / mean) : 0;
		}
	}
}
