#include <math.h>
#include <string.h>
#include "stereo.h"
#include "fir.h"

#define PI2				6.283185307179586f
#define BLEND_PILOT_MIN_DB	6.0f
#define FULL_DEVIATION	75000.0f
#define FULL_DB			-33.0f		/* up to this noise reading all of L-R that stands out of the noise stays, */
#define MONO_DB			-28.0f		/* and here all of it has gone to mono (clicks: a station near the FM threshold) */

static inline void resonate(float x, const struct cplx2 *w, struct cplx2 *z, float b, struct cplx2 y[3])
{
	struct cplx2 t;
	int k;
	t.re = z->re * w->re - z->im * w->im;
	t.im = z->re * w->im + z->im * w->re;
	*z = t;
	t.re = x * z->re;
	t.im = -x * z->im;
	for (k = 0; k < 3; k++)
	{
		y[k].re += b * (t.re - y[k].re);
		y[k].im += b * (t.im - y[k].im);
		t = y[k];
	}
}

void stereo_init(struct stereo *s, int deemphasis_us)
{
	float w;
	memset(s, 0, sizeof(*s));
	/* 16.6 kHz, 192 taps: -0.04 dB at 15 kHz, pilot -59 dB, anything folding back from above 24 kHz -59 dB or less
	   (128 taps at 16 kHz until 2026-12-14: -1.7 dB at 15 kHz, pilot -55, folding -57.5) */
	fir_lowpass(s->lpf_h, ST_TAPS, 16600, ST_IN_RATE);
	w = PI2 * 19000.0f / ST_IN_RATE; s->w19.re = cosf(w); s->w19.im = sinf(w);
	w = PI2 * 62000.0f / ST_IN_RATE; s->w62.re = cosf(w); s->w62.im = sinf(w);
	w = PI2 * 21200.0f / ST_IN_RATE; s->w21.re = cosf(w); s->w21.im = sinf(w);
	s->z19.re = s->z62.re = s->z21.re = 1.0f;
	s->a19 = 1.0f - expf(-PI2 * 300.0f / ST_IN_RATE);
	s->a62 = 1.0f - expf(-PI2 * 1000.0f / ST_IN_RATE);
	s->a21 = 1.0f - expf(-PI2 * 300.0f / ST_IN_RATE);		/* narrow: the pilot is only 2.2 kHz away (-52 dB after three poles) */
	s->p19_db = -20; s->n62_db = -60;
	/*
	 * de-emphasis 1/(1 + jw tau), 50 us Europe, 75 us Americas: the pole matched, exp(-T/tau), and a zero
	 * fitted so that the response stays within 0.06 dB of the analogue curve up to 15 kHz. The bare one-pole
	 * filter used until 2026-12-13 was 0.6 dB too bright at 10 kHz and 1.4 dB at 15 kHz (seen against an
	 * exact reference decoder on real stations, +1.0 dB at 12.5 kHz after the 16 kHz low-pass).
	 */
	s->de_p = expf(-1.0f / (ST_OUT_RATE * deemphasis_us * 1e-6f));
	s->de_z = deemphasis_us == 75 ? -0.1244f : -0.1236f;
	s->de_g = (1.0f - s->de_p) / (1.0f - s->de_z);
	/* 75 kHz deviation (2.45 rad/sample) maps to -0.2 dBFS, i.e. full mono modulation (90 %) to -1.1 dBFS */
	s->out_scale = 0.98f / (PI2 * FULL_DEVIATION / ST_IN_RATE);
	s->blend_enabled = 1;
	s->use_62k = 1;
	side_init(&s->side);
	s->neighbour_db = -99;
	/*
	 * A noise reading N means an unweighted signal-to-noise ratio of about -N - 3.6 dB in full stereo
	 * (each channel, 20 Hz..15 kHz, 50 us, against a 75 kHz deviation sine; measured with pilot-only
	 * synthetic signals from -62 to -45), mono is 20 dB better. ST_GOOD_DB, -45 (41 dB), is where car-radio
	 * tuners leave full stereo: Silicon Labs' blend patent takes -40 dB of audio noise at the
	 * last full-stereo level as its example, the Si47xx's default full-stereo threshold is an RF SNR
	 * of 27 dB (-46 here if that is per 200 kHz, CNR = -N - 19 measured on real stations, see
	 * DEVELOPMENT.md; nearer -44 if it is measured in a narrower bandwidth); their mono threshold, 14 dB
	 * of RF SNR, is ST_POOR_DB, -33.
	 */
}

/* once per block: readings -> quality, and what holds all of L-R back */
static void quality_update(struct stereo *s)
{
	float p19 = 10.0f * log10f((float) (s->p19_acc / s->acc_n) + 1e-20f);
	float n62 = 10.0f * log10f((float) (s->n62_acc / s->acc_n) + 1e-20f);
	float n21 = 10.0f * log10f((float) (s->n21_acc / s->acc_n) + 1e-20f);
	float target, m, mp_target = s->multipath >= 30 ? 0 : (30.0f - s->multipath) / 18.0f;
	s->p19_acc = s->n62_acc = s->n21_acc = 0;
	s->acc_n = 0;
	/* keep the oscillators on the unit circle */
	m = sqrtf(s->z19.re * s->z19.re + s->z19.im * s->z19.im); if (m > 0) { s->z19.re /= m; s->z19.im /= m; }
	m = sqrtf(s->z62.re * s->z62.re + s->z62.im * s->z62.im); if (m > 0) { s->z62.re /= m; s->z62.im /= m; }
	m = sqrtf(s->z21.re * s->z21.re + s->z21.im * s->z21.im); if (m > 0) { s->z21.re /= m; s->z21.im /= m; }

	/*
	 * Two probes of the receiver noise: the empty band at 62 kHz, and the
	 * guard band between the pilot and the L-R sidebands at 21.2 kHz (300 Hz
	 * wide). FM noise rises with frequency and the probe is narrower, so the
	 * 21.2 kHz reading sits 14.5 dB lower for the same noise (measured with
	 * pilot-only test signals); brought onto the 62 kHz scale, the lower of
	 * the two is the estimate. A neighbour 100 kHz away sweeps its
	 * splatter into the 62 kHz band with every loud passage but almost never
	 * down to 21 kHz, while multipath products hit 21 kHz and leave 62 kHz
	 * alone, so whichever probe is clean wins. Two neighbours together make
	 * products that sweep the whole MPX, so the minimum over the last 3 s
	 * then removes what bursts remain, and the gain itself moves slowly.
	 */
	s->n62_raw_db = n62;
	s->n21_raw_db = n21;
	n21 += 14.5f;
	s->n21_db = s->warm < 3 ? n21 : s->n21_db + 0.2f * (n21 - s->n21_db);
	if (n21 < n62 || !s->use_62k) n62 = n21;		/* with a narrow IF the 62 kHz band is filtered and reads too low */
	s->block_db = n62;							/* this block's reading, before the 3 s floor: AF compares frequencies by it */
	s->blocks++;
	if (s->warm < 3) { int k; for (k = 0; k < 36; k++) s->n62_hist[k] = n62; }
	s->n62_hist[s->n62_pos] = n62;
	s->n62_pos = (s->n62_pos + 1) % 36;
	{
		int k;
		float lo = s->n62_hist[0];
		for (k = 1; k < 36; k++) if (s->n62_hist[k] < lo) lo = s->n62_hist[k];
		n62 = lo;
	}
	if (s->warm < 3) { s->p19_db = p19; s->n62_db = n62; s->warm++; }
	else { s->p19_db += 0.5f * (p19 - s->p19_db); s->n62_db += 0.5f * (n62 - s->n62_db); }

	if (s->pilot && s->p19_db - s->n62_db < BLEND_PILOT_MIN_DB - 2) s->pilot = 0;
	if (!s->pilot && s->p19_db - s->n62_db > BLEND_PILOT_MIN_DB + 2) s->pilot = 1;

	/* what a neighbour lets into L-R comes in bursts, which the probes and their 3 s floor leave out on purpose */
	s->blend_db = s->neighbour_db < -90 ? s->n62_db : 10.0f * log10f(powf(10.0f, s->n62_db / 10.0f) + powf(10.0f, s->neighbour_db / 10.0f));

	if (!s->pilot || s->force_mono) target = 0;
	else if (!s->blend_enabled) target = 1;
	else
	{
		/* multipath wrecks the subcarrier first: measured with synthetic echoes, a reading of 5 % still
		 * gives 30 dB of separation, 20 % only 17 dB with -35 dB THD+N, so to mono from 12 to 30 % */
		target = (ST_POOR_DB - s->blend_db) / (ST_POOR_DB - ST_GOOD_DB);
		if (target > 1) target = 1;
		if (target < 0) target = 0;
		if (mp_target < target) target = mp_target;
	}
	/* a dead band of +-1.2 dB so the quality does not creep with every wobble of the estimate */
	if (s->warm > 3 && fabsf(target - s->target) < 1.2f / (ST_POOR_DB - ST_GOOD_DB) && target > 0.001f && target < 0.999f) target = s->target;
	s->target = target;
	if (s->warm <= 3) s->gain = target;
	else if (target < s->gain) s->gain += 0.1f * (target - s->gain);	/* down in ~1 s: the 3 s floor lags anyway */
	else s->gain += 0.03f * (target - s->gain);							/* up again in ~3 s */

	/* L-R sees the noise itself, neighbours and echoes included (side.h), so only these hold it back as a whole */
	if (!s->pilot || s->force_mono) target = 0;
	else if (!s->blend_enabled) target = 1;
	else
	{
		target = (MONO_DB - s->n62_db) / (MONO_DB - FULL_DB);
		if (mp_target < target) target = mp_target;
		target = target < 0 ? 0 : target > 1 ? 1 : target;
	}
	if (s->warm <= 3) s->side.cap = target;
	s->side.cap_to = target;
}

void stereo_now(const struct stereo *s, float *lo, float *hi)
{
	if (s->blend_enabled) side_kept(&s->side, lo, hi);
	else *lo = *hi = s->side.cap;
}

int stereo_process(struct stereo *s, const float *mpx, int n, float *out)
{
	float *sum = s->sum_buf + ST_TAPS, *dif = s->dif_buf + ST_TAPS, *quad = s->quad_buf + ST_TAPS;
	float ls[ST_MAX_IN / ST_DECIM + 1], ds[ST_MAX_IN / ST_DECIM + 1], qs[ST_MAX_IN / ST_DECIM + 1];
	float mix = s->sum_mix, mix_step = n > 0 ? (s->sum_to - s->sum_mix) / (float) n : 0;
	const float *clean = s->sum_mpx ? s->sum_mpx : mpx;
	int i, k, nout = 0;

	if (n > ST_MAX_IN) n = ST_MAX_IN;
	ls[0] = ds[0] = qs[0] = 0;
	for (i = 0; i < n; i++)
	{
		float x = mpx[i];
		struct cplx2 c;
		float mag2, sub38, cos38;

		resonate(x, &s->w19, &s->z19, s->a19, s->y19);
		resonate(x, &s->w62, &s->z62, s->a62, s->y62);
		resonate(x, &s->w21, &s->z21, s->a21, s->y21);
		s->p19_acc += s->y19[2].re * s->y19[2].re + s->y19[2].im * s->y19[2].im;
		s->n62_acc += s->y62[2].re * s->y62[2].re + s->y62[2].im * s->y62[2].im;
		s->n21_acc += s->y21[2].re * s->y21[2].re + s->y21[2].im * s->y21[2].im;
		s->acc_n++;

		/*
		 * pilot phasor c = z19 * y19, pilot = cos(phi). ITU-R BS.450 puts the subcarrier in phase with the
		 * pilot's second harmonic in sine terms (pilot sin wt, subcarrier sin 2wt, both crossing zero upwards
		 * together), i.e. cos(2 phi + 90 deg) = -sin(2 phi) = -Im(c^2)/|c|^2. (cos(2 phi) until 2026-12-13:
		 * 90 degrees off, so real stations lost their L-R programme and kept only its noise; the synthetic
		 * test signals had the same mistake, so the tests passed.)
		 */
		c.re = s->z19.re * s->y19[2].re - s->z19.im * s->y19[2].im;
		c.im = s->z19.re * s->y19[2].im + s->z19.im * s->y19[2].re;
		mag2 = c.re * c.re + c.im * c.im;
		sub38 = mag2 > 1e-12f ? -2.0f * c.re * c.im / mag2 : 0;
		cos38 = mag2 > 1e-12f ? (c.re * c.re - c.im * c.im) / mag2 : 0;

		sum[i] = x + mix * (clean[i] - x);
		mix += mix_step;
		dif[i] = 2.0f * x * sub38;
		quad[i] = 2.0f * x * cos38;

		if (++s->decim_phase == ST_DECIM)
		{
			float l = 0, d = 0, q = 0;
			const float *ps = sum + i, *pd = dif + i, *pq = quad + i;
			s->decim_phase = 0;
			for (k = 0; k < ST_TAPS; k++)
			{
				l += s->lpf_h[k] * ps[-k];
				d += s->lpf_h[k] * pd[-k];
			}
			if (s->blend_enabled) for (k = 0; k < ST_TAPS; k++) q += s->lpf_h[k] * pq[-k];
			ls[nout] = l;
			qs[nout] = q;
			ds[nout++] = d;
		}
	}
	side_process(&s->side, ls, ds, qs, nout, s->blend_enabled);
	for (i = 0; i < nout; i++)
	{
		float left = ls[i] + ds[i], right = ls[i] - ds[i];
		s->de_l = s->de_g * (left - s->de_z * s->de_xl) + s->de_p * s->de_l; s->de_xl = left;
		s->de_r = s->de_g * (right - s->de_z * s->de_xr) + s->de_p * s->de_r; s->de_xr = right;
		out[2 * i] = s->de_l * s->out_scale;
		out[2 * i + 1] = s->de_r * s->out_scale;
	}
	memmove(s->sum_buf, sum + n - ST_TAPS, ST_TAPS * sizeof(float));
	memmove(s->dif_buf, dif + n - ST_TAPS, ST_TAPS * sizeof(float));
	memmove(s->quad_buf, quad + n - ST_TAPS, ST_TAPS * sizeof(float));

	s->sum_mix = s->sum_to;
	if (s->acc_n >= 16384) quality_update(s);	/* about every 85 ms */
	return nout;
}
