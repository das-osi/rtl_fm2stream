#include <math.h>
#include <stdlib.h>
#include <string.h>
#include "cancel.h"
#include "fir.h"

#define RATE			384000
#define FIT_KEEP		0.5		/* of the fit's sums from block to block (10.7 ms each) */
#define FIT_RUN			512		/* samples summed in float at a time */
#define FIT_EVERY		2		/* only every second of these runs: the same within 0.2 dB */
#define FIT_HOLD		0.1		/* holds the outer taps towards 0, as a share of the limiter's power. Without it they are free where a quiet neighbour
								   (speech and its pauses) has no sidebands, and take out the station, which is in the limiter's output too:
								   101.0 beside 100.4 at +21 dB came to 0 dB of programme over the rest, where a mere filter gives 20 */

/*
 * The limiter's band-pass: the wider, the better the phase follows the neighbour's peaks, and the more of the station gets in.
 * +-75 kHz at first and +-100 with the station taken out; with real stations 90 and 115 are 1..2 dB worse even at +28 dB.
 */
void cancel_init(struct cancel *c, int side)
{
	int i;
	memset(c, 0, sizeof(*c));
	c->side = side;
	fir_sym_lowpass(c->h_first, 75000, RATE);
	fir_sym_lowpass(c->h_later, 100000, RATE);
	fir_sym_lowpass(c->h_station, 60000, RATE);
	for (i = 0; i < CN_ROT + CN_MAX + CN_HIST; i++)
	{
		double w = 2 * M_PI * CN_MID_HZ * (i % CN_ROT) / RATE * side;
		c->rot_re[i] = (float) cos(w); c->rot_im[i] = (float) sin(w);
		c->rot2_re[i] = (float) cos(2 * w); c->rot2_im[i] = (float) sin(2 * w);
	}
}

/* the taps from the sums: a Hermitian Toeplitz system, by elimination */
static void solve(const struct cancel_stage *s, float *h_re, float *h_im)
{
	double a[CN_FIT][CN_FIT + 1][2];
	int i, j, k;
	for (i = 0; i < CN_FIT; i++)
	{
		for (j = 0; j < CN_FIT; j++)
		{
			a[i][j][0] = s->r_re[abs(j - i)];
			a[i][j][1] = j < i ? -s->r_im[i - j] : s->r_im[j - i];
		}
		a[i][i][0] = a[i][i][0] * (i == CN_FIT / 2 ? 1 : 1 + FIT_HOLD) + 1e-9;
		a[i][CN_FIT][0] = s->p_re[i]; a[i][CN_FIT][1] = s->p_im[i];
	}
	for (k = 0; k < CN_FIT; k++)
	{
		double pr = a[k][k][0], pi = a[k][k][1], m = pr * pr + pi * pi;
		for (i = 0; i < CN_FIT; i++) if (i != k)
		{
			double fr = (a[i][k][0] * pr + a[i][k][1] * pi) / m, fi = (a[i][k][1] * pr - a[i][k][0] * pi) / m;
			for (j = k; j <= CN_FIT; j++)
			{
				double x = a[k][j][0], y = a[k][j][1];
				a[i][j][0] -= fr * x - fi * y;
				a[i][j][1] -= fr * y + fi * x;
			}
		}
	}
	for (k = 0; k < CN_FIT; k++)
	{
		double pr = a[k][k][0], pi = a[k][k][1], m = pr * pr + pi * pi, x = a[k][CN_FIT][0], y = a[k][CN_FIT][1];
		h_re[k] = (float) ((x * pr + y * pi) / m);
		h_im[k] = (float) ((y * pr - x * pi) / m);
	}
}

/* correlates the limiter's output with itself and with the input, delayed as it is */
static void fit(struct cancel_stage *s, int n, double keep, float *h_re, float *h_im)
{
	const float *lr = s->l_re + CN_HIST, *li = s->l_im + CN_HIST;
	const float *tr = s->t_re + CN_HIST - CN_DELAY - CN_FIT / 2, *ti = s->t_im + CN_HIST - CN_DELAY - CN_FIT / 2;
	int i, k, a, b;
	for (k = 0; k < CN_FIT; k++)
	{
		double r0 = 0, r1 = 0, p0 = 0, p1 = 0;
		for (a = 0; a < n; a = b + (FIT_EVERY - 1) * FIT_RUN)
		{
			float fr0 = 0, fr1 = 0, fp0 = 0, fp1 = 0;
			b = a + FIT_RUN < n ? a + FIT_RUN : n;
			for (i = a; i < b; i++)
			{
				float x = lr[i - k], y = li[i - k];
				fr0 += lr[i] * x + li[i] * y;
				fr1 += lr[i] * y - li[i] * x;
				fp0 += x * tr[i] + y * ti[i];
				fp1 += x * ti[i] - y * tr[i];
			}
			r0 += fr0; r1 += fr1; p0 += fp0; p1 += fp1;
		}
		s->r_re[k] = keep * s->r_re[k] + r0; s->r_im[k] = keep * s->r_im[k] + r1;
		s->p_re[k] = keep * s->p_re[k] + p0; s->p_im[k] = keep * s->p_im[k] + p1;
	}
	solve(s, h_re, h_im);
}

static void keep_history(float *x, int n) { memmove(x, x + n, CN_HIST * sizeof(float)); }

void cancel_process(struct cancel *c, float *re, float *im, int n)
{
	const int d = CN_DELAY + CN_FIT / 2;
	float w_re[CN_MAX], w_im[CN_MAX];			/* the station as found by the stage before, the neighbour at DC */
	float h_re[CN_FIT], h_im[CN_FIT];
	int i, k, m;

	if (n > CN_MAX) n = CN_MAX;
	/* the neighbour to DC */
	{
		const float *cr = c->rot_re + c->phase, *ci = c->rot_im + c->phase;
		float *zr = c->s[0].z_re + CN_HIST, *zi = c->s[0].z_im + CN_HIST;
		for (i = 0; i < n; i++)
		{
			zr[i] = re[i] * cr[i] + im[i] * ci[i];
			zi[i] = im[i] * cr[i] - re[i] * ci[i];
		}
	}
	for (m = 0; m < CN_STAGES; m++)
	{
		struct cancel_stage *s = &c->s[m];
		float *zr = s->z_re + CN_HIST, *zi = s->z_im + CN_HIST, *tr = s->t_re + CN_HIST, *ti = s->t_im + CN_HIST;
		float *lr = s->l_re + CN_HIST, *li = s->l_im + CN_HIST, *er = s->e_re + CN_HIST, *ei = s->e_im + CN_HIST;
		const float *cr = c->rot2_re + c->phase, *ci = c->rot2_im + c->phase;

		if (m) for (i = 0; i < n; i++) { tr[i] = zr[i] - w_re[i]; ti[i] = zi[i] - w_im[i]; }
		else { memcpy(tr, zr, (size_t) n * sizeof(float)); memcpy(ti, zi, (size_t) n * sizeof(float)); }
		fir_sym(m ? c->h_later : c->h_first, tr, n, lr);
		fir_sym(m ? c->h_later : c->h_first, ti, n, li);
		for (i = 0; i < n; i++)
		{
			float g = 1.0f / sqrtf(lr[i] * lr[i] + li[i] * li[i] + 1e-20f);
			lr[i] *= g; li[i] *= g;
		}
		fit(s, n, c->started ? FIT_KEEP : 0, h_re, h_im);

		/* the rest, turned to have the station at DC */
		for (i = 0; i < n; i++)
		{
			float x = zr[i - d], y = zi[i - d];
			for (k = 0; k < CN_FIT; k++)
			{
				x -= h_re[k] * lr[i - k] - h_im[k] * li[i - k];
				y -= h_re[k] * li[i - k] + h_im[k] * lr[i - k];
			}
			er[i] = x * cr[i] - y * ci[i];
			ei[i] = x * ci[i] + y * cr[i];
		}
		if (m == CN_STAGES - 1)
		{
			memcpy(re, er, (size_t) n * sizeof(float));
			memcpy(im, ei, (size_t) n * sizeof(float));
		}
		else
		{
			/* the station out of it, for the next stage, whose input is as late as that is */
			struct cancel_stage *next = &c->s[m + 1];
			const int back = (c->phase + CN_ROT - CN_DELAY) % CN_ROT;		/* the filter is that late */
			const float *br = c->rot2_re + back, *bi = c->rot2_im + back;
			float a_re[CN_MAX], a_im[CN_MAX], power = 0;
			fir_sym(c->h_station, er, n, a_re);
			fir_sym(c->h_station, ei, n, a_im);
			for (i = 0; i < n; i++) power += a_re[i] * a_re[i] + a_im[i] * a_im[i];
			power /= (float) n;
			s->power = c->started ? s->power + 0.2f * (power - s->power) : power;
			for (i = 0; i < n; i++)
			{
				float p = a_re[i] * a_re[i] + a_im[i] * a_im[i], g = p > s->power ? sqrtf(s->power / p) : 1.0f;
				float x = a_re[i] * g, y = a_im[i] * g;
				w_re[i] = x * br[i] + y * bi[i];
				w_im[i] = y * br[i] - x * bi[i];
			}
			memcpy(next->z_re + CN_HIST, zr - d - CN_DELAY, (size_t) n * sizeof(float));
			memcpy(next->z_im + CN_HIST, zi - d - CN_DELAY, (size_t) n * sizeof(float));
		}
		keep_history(s->t_re, n); keep_history(s->t_im, n);
		keep_history(s->l_re, n); keep_history(s->l_im, n);
		keep_history(s->e_re, n); keep_history(s->e_im, n);
		keep_history(s->z_re, n); keep_history(s->z_im, n);
	}
	c->phase = (c->phase + n) % CN_ROT;
	c->started = 1;
}
