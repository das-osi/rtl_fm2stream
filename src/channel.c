#include <math.h>
#include <stdlib.h>
#include <string.h>
#include <pthread.h>
#include "channel.h"
#include "fir.h"
#include "cancel.h"

#include "spectrum.h"

const int chan_if_bandwidths[CHAN_IF_CHOICES] = { 250, 200, 150, 110, 80, 60, 40 };
static float u8_table[256];			/* u8 sample -> float, built once (every station's thread reads it) */
static pthread_once_t u8_once = PTHREAD_ONCE_INIT;
static void u8_init(void) { int i; for (i = 0; i < 256; i++) u8_table[i] = (i - 127.5f) / 128.0f; }
static float if_h2[CHAN_IF_CHOICES][SPEC_N];		/* |H(f)|^2 of each IF filter per spectrum bin */
static float decim_eq[SPEC_N];						/* 1/|H(f)|^2 of the stage-1 filter: the spectrum is taken after it */
static pthread_once_t if_h2_once = PTHREAD_ONCE_INIT;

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

static void set_osc(struct channel *c, int hz)
{
	c->osc_re = 1; c->osc_im = 0;
	c->w_re = cos(2 * M_PI * hz / 1536000.0);
	c->w_im = sin(2 * M_PI * hz / 1536000.0);
}

void channel_init(struct channel *c, int if_bw_khz, int shift_hz)
{
	struct cancel *cancel = c->cancel;
	pthread_once(&u8_once, u8_init);
	memset(c, 0, sizeof(*c));
	c->cancel = cancel;							/* the memory for it, if there was any, is kept */
	c->shift_hz = shift_hz;
	set_osc(c, shift_hz);
	/* anti-alias filter for the decimation to 384 kHz: flat to 130 kHz, -58 dB at 250 kHz, -77 dB at 260 kHz */
	fir_lowpass_win(c->decim_h, CHAN_DECIM_TAPS, 190000, 1536000, FIR_BLACKMAN);
	if (channel_set_if_bandwidth(c, if_bw_khz) < 0) channel_set_if_bandwidth(c, 250);
}

int channel_set_cancel(struct channel *c, int side)
{
	if (side == c->cancel_side) return 0;
	if (side && !c->cancel)
	{
		c->cancel = malloc(sizeof(*c->cancel));
		if (!c->cancel) return -1;
	}
	if (side) cancel_init(c->cancel, side);
	c->cancel_side = side;
	set_osc(c, c->shift_hz - side * CN_MID_HZ);
	c->hold = CHAN_DECIM_TAPS / CHAN_DECIM + CHAN_IF_TAPS + (side ? CN_LATENCY : 0);
	return 0;
}

void channel_free(struct channel *c)
{
	free(c->cancel);
	c->cancel = NULL;
	c->cancel_side = 0;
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

int channel_valid_if_half(int khz)
{
	return khz == 20 || khz == 30 || khz == 40 || khz == 55 || khz == 75 || khz == 100 || khz == 125;
}

int channel_set_if_band(struct channel *c, int lo_khz, int hi_khz)
{
	size_t n;
	if (!channel_valid_if_half(lo_khz) || !channel_valid_if_half(hi_khz)) return -1;
	if (lo_khz == c->if_lo_khz && hi_khz == c->if_hi_khz) return 0;
	memcpy(c->if_h_old, c->if_h, sizeof(c->if_h));
	memcpy(c->tab_old_re, c->tab_re, sizeof(c->tab_re));
	memcpy(c->tab_old_im, c->tab_im, sizeof(c->tab_im));
	c->if_lo_old = c->if_lo_khz; c->if_hi_old = c->if_hi_khz;
	design_if(c->if_h, lo_khz + hi_khz);
	if (hi_khz != lo_khz)
	{
		double w = -2 * M_PI * (hi_khz - lo_khz) * 500.0 / CHAN_RATE;
		for (n = 0; n < CHAN_MAX_OUT + CHAN_IF_TAPS; n++) { c->tab_re[n] = (float) cos(w * (double) n); c->tab_im[n] = (float) sin(w * (double) n); }
	}
	c->xfade = c->if_bw_khz ? 1 : 0;		/* no fade at the very first setting */
	c->if_bw_khz = lo_khz + hi_khz;
	c->if_lo_khz = lo_khz; c->if_hi_khz = hi_khz;
	return 0;
}

int channel_set_if_bandwidth(struct channel *c, int if_bw_khz)
{
	if (!channel_valid_if_bandwidth(if_bw_khz)) return -1;
	return channel_set_if_band(c, if_bw_khz / 2, if_bw_khz / 2);
}

void channel_if_input(const struct channel *c, const float **re, const float **im, int *n)
{
	*re = c->mid_re + CHAN_IF_TAPS;
	*im = c->mid_im + CHAN_IF_TAPS;
	*n = c->out_len;
}

static void if_h2_init(void)
{
	int b, k, n;
	float h[CHAN_IF_TAPS], d[CHAN_DECIM_TAPS];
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
}
static void prepare_if_h2(void) { pthread_once(&if_h2_once, if_h2_init); }

static int cmp_float(const void *a, const void *b)
{
	float x = *(const float *) a, y = *(const float *) b;
	return x < y ? -1 : x > y;
}

/* the power above the floor per bin as it was on the air (the stage-1 filter taken out), and the wanted signal's share */
static float excess_of(const float *power, float *excess)
{
	float sorted[SPEC_N], noise, wanted = 0;
	int k;
	prepare_if_h2();
	memcpy(sorted, power, sizeof(sorted));
	qsort(sorted, SPEC_N, sizeof(float), cmp_float);
	noise = sorted[SPEC_N / 5];
	for (k = 0; k < SPEC_N; k++)
	{
		int f = (k - SPEC_N / 2) * SPEC_BIN_HZ;
		excess[k] = power[k] > noise ? (power[k] - noise) * decim_eq[k] : 0;
		if (f >= -50000 && f <= 50000) wanted += excess[k];
	}
	return wanted;
}

static int width_index(int bw_khz)
{
	int b;
	for (b = 0; b < CHAN_IF_CHOICES; b++) if (chan_if_bandwidths[b] == bw_khz) return b;
	return -1;
}

int channel_band_ok(const float *power, float margin_db, int lo_khz, int hi_khz, int known)
{
	float excess[SPEC_N], wanted = excess_of(power, excess), interf = 0;
	int k, blo = width_index(2 * lo_khz), bhi = width_index(2 * hi_khz);
	if (blo < 0 || bhi < 0) return 0;
	if (wanted <= 0) return 1;					/* as channel_auto_if: nothing to protect */
	for (k = 0; k < SPEC_N; k++)
	{
		int f = (k - SPEC_N / 2) * SPEC_BIN_HZ;
		if (f < 0 ? known & 1 : known & 2) continue;
		if (f <= -60000) interf += excess[k] * if_h2[blo][k];		/* a band's edge and skirt on each side are those of the */
		else if (f >= 60000) interf += excess[k] * if_h2[bhi][k];	/* symmetric filter of twice that half width */
	}
	return interf < wanted * powf(10.0f, -margin_db / 10.0f);
}

int channel_auto_if(const float *power, float margin_db, int known, int *nb_khz, float *nb_db)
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
			if (abs(k - SPEC_N / 2) * SPEC_BIN_HZ >= 60000 && !(k < SPEC_N / 2 ? known & 1 : known & 2)) interf += excess[k] * if_h2[b][k];
		if (interf < wanted * margin) return chan_if_bandwidths[b];
	}
	return chan_if_bandwidths[CHAN_IF_CHOICES - 1];
}

/*
 * The IF filter over the nout new samples of the stage-1 output (with its history in front). With a
 * rotation table the input is turned by it and each output back by the value at its newest input sample:
 * out[i] = sum h[k] x[i+1+k] e^-jw(i+1+k) e^jw(i+TAPS) = sum h[k] e^jw(TAPS-1-k) x[i+1+k], the filter with
 * its response moved up by w, whatever the phase the table starts with; so it starts anew in each block.
 */
static void if_filter(struct channel *c, const float *h, const float *tre, const float *tim, size_t nout, float *ore, float *oim)
{
	const float *xr = c->mid_re, *xi = c->mid_im;
	size_t i;
	if (tre)
	{
		for (i = 0; i < nout + CHAN_IF_TAPS; i++)
		{
			c->rot_re[i] = c->mid_re[i] * tre[i] - c->mid_im[i] * tim[i];
			c->rot_im[i] = c->mid_re[i] * tim[i] + c->mid_im[i] * tre[i];
		}
		xr = c->rot_re; xi = c->rot_im;
		for (i = 0; i < nout; i++)
		{
			float yr = dot(h, xr + i + 1, CHAN_IF_TAPS), yi = dot(h, xi + i + 1, CHAN_IF_TAPS);
			float cr = tre[i + CHAN_IF_TAPS], ci = tim[i + CHAN_IF_TAPS];		/* times its conjugate */
			ore[i] = yr * cr + yi * ci;
			oim[i] = yi * cr - yr * ci;
		}
		return;
	}
	for (i = 0; i < nout; i++)
	{
		ore[i] = dot(h, xr + i + 1, CHAN_IF_TAPS);
		oim[i] = dot(h, xi + i + 1, CHAN_IF_TAPS);
	}
}

/*
 * Any other offset: multiply by a complex oscillator, advanced by one rotation per sample (in float inside
 * the block, the phase carried in double between blocks and put back on the unit circle, so it neither
 * drifts nor jumps).
 */
static void oscillate(struct channel *c, float *re, float *im, size_t n)
{
	float orr = (float) c->osc_re, oi = (float) c->osc_im, wr = (float) c->w_re, wi = (float) c->w_im;
	double m;
	size_t i;
	for (i = 0; i < n; i++)
	{
		float x = re[i], y = im[i], t;
		re[i] = x * orr - y * oi;
		im[i] = x * oi + y * orr;
		t = orr * wr - oi * wi;
		oi = orr * wi + oi * wr;
		orr = t;
	}
	m = sqrt((double) orr * orr + (double) oi * oi);
	c->osc_re = orr / m;
	c->osc_im = oi / m;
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
		if (c->cancel_side) oscillate(c, in_re, in_im, pairs);
		if (pairs) { c->dc_re += 0.001f * (sr / (float) pairs - c->dc_re); c->dc_im += 0.001f * (si / (float) pairs - c->dc_im); }
	}
	else if (c->cancel_side)
	{
		for (i = 0; i < pairs; i++) { in_re[i] = u8_table[iq[2 * i]]; in_im[i] = u8_table[iq[2 * i + 1]]; }
		oscillate(c, in_re, in_im, pairs);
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
		for (i = 0; i < pairs; i++) { in_re[i] = u8_table[iq[2 * i]]; in_im[i] = u8_table[iq[2 * i + 1]]; }
		oscillate(c, in_re, in_im, pairs);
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

	if (c->cancel_side) cancel_process(c->cancel, mid_re, mid_im, (int) nout);

	/* IF filter; after a change of the band the old and new filters are cross-faded over this block */
	if (c->xfade)
	{
		float step = 1.0f / (float) (nout > 0 ? nout : 1), a = 0;
		if_filter(c, c->if_h_old, c->if_lo_old != c->if_hi_old ? c->tab_old_re : NULL, c->tab_old_im, nout, c->old_re, c->old_im);
		if_filter(c, c->if_h, c->if_lo_khz != c->if_hi_khz ? c->tab_re : NULL, c->tab_im, nout, c->out_re, c->out_im);
		for (i = 0; i < nout; i++, a += step)
		{
			c->out_re[i] = (1 - a) * c->old_re[i] + a * c->out_re[i];
			c->out_im[i] = (1 - a) * c->old_im[i] + a * c->out_im[i];
		}
		c->xfade = 0;
	}
	else if_filter(c, c->if_h, c->if_lo_khz != c->if_hi_khz ? c->tab_re : NULL, c->tab_im, nout, c->out_re, c->out_im);
	memmove(c->mid_re, mid_re + nout - CHAN_IF_TAPS, CHAN_IF_TAPS * sizeof(float));
	memmove(c->mid_im, mid_im + nout - CHAN_IF_TAPS, CHAN_IF_TAPS * sizeof(float));
	c->out_len = (int) nout;
	c->restart = c->hold > 0;
	if (c->hold > 0 && c->hold < (int) nout) for (i = 0; i < (size_t) c->hold; i++) { c->out_re[i] = c->out_re[c->hold]; c->out_im[i] = c->out_im[c->hold]; }
	c->hold = 0;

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
