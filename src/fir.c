#include <math.h>
#include <string.h>
#include "fir.h"

static double hamming(int i, int taps) { return 0.54 - 0.46 * cos(2 * M_PI * i / (taps - 1)); }
static double blackman(int i, int taps)
{
	return 0.42 - 0.5 * cos(2 * M_PI * i / (taps - 1)) + 0.08 * cos(4 * M_PI * i / (taps - 1));
}

void fir_lowpass_win(float *h, int taps, double cutoff_hz, double rate, enum fir_window win)
{
	double fc = cutoff_hz / rate, sum = 0;
	int i;
	for (i = 0; i < taps; i++)
	{
		double n = i - (taps - 1) / 2.0;
		double v = (n == 0) ? 2 * fc : sin(2 * M_PI * fc * n) / (M_PI * n);
		h[i] = (float) (v * (win == FIR_BLACKMAN ? blackman(i, taps) : hamming(i, taps)));
		sum += h[i];
	}
	for (i = 0; i < taps; i++) h[i] = (float) (h[i] / sum);
}

void fir_lowpass(float *h, int taps, double cutoff_hz, double rate)
{
	fir_lowpass_win(h, taps, cutoff_hz, rate, FIR_HAMMING);
}

void fir_bandpass(float *h, int taps, double lo_hz, double hi_hz, double rate)
{
	double fl = lo_hz / rate, fh = hi_hz / rate, fc = (lo_hz + hi_hz) / 2, gain_re = 0, gain_im = 0;
	int i;
	for (i = 0; i < taps; i++)
	{
		double n = i - (taps - 1) / 2.0;
		double v = (n == 0) ? 2 * (fh - fl) : (sin(2 * M_PI * fh * n) - sin(2 * M_PI * fl * n)) / (M_PI * n);
		h[i] = (float) (v * hamming(i, taps));
	}
	/* normalise the gain at the band centre */
	for (i = 0; i < taps; i++)
	{
		gain_re += h[i] * cos(2 * M_PI * fc * i / rate);
		gain_im += h[i] * sin(2 * M_PI * fc * i / rate);
	}
	{
		double g = sqrt(gain_re * gain_re + gain_im * gain_im);
		for (i = 0; i < taps; i++) h[i] = (float) (h[i] / g);
	}
}

void fir_sym_lowpass(float *h, double cutoff_hz, double rate)
{
	float full[2 * FIR_SYM_DELAY + 1];
	fir_lowpass(full, 2 * FIR_SYM_DELAY + 1, cutoff_hz, rate);
	memcpy(h, full, (FIR_SYM_DELAY + 1) * sizeof(float));
}

typedef float v4 __attribute__((vector_size(16)));
static inline v4 load4(const float *p) { v4 v; memcpy(&v, p, sizeof(v)); return v; }

void fir_sym(const float *restrict h, const float *restrict x, int n, float *restrict out)
{
	int i, k;
	for (i = 0; i + 16 <= n; i += 16)
	{
		const float *p = x + i - 2 * FIR_SYM_DELAY, *q = x + i, *m = x + i - FIR_SYM_DELAY;
		float c = h[FIR_SYM_DELAY];
		v4 a0 = load4(m) * c, a1 = load4(m + 4) * c, a2 = load4(m + 8) * c, a3 = load4(m + 12) * c;
		for (k = 0; k < FIR_SYM_DELAY; k++, p++, q--)
		{
			c = h[k];
			a0 += (load4(p) + load4(q)) * c;
			a1 += (load4(p + 4) + load4(q + 4)) * c;
			a2 += (load4(p + 8) + load4(q + 8)) * c;
			a3 += (load4(p + 12) + load4(q + 12)) * c;
		}
		memcpy(out + i, &a0, sizeof(a0)); memcpy(out + i + 4, &a1, sizeof(a1));
		memcpy(out + i + 8, &a2, sizeof(a2)); memcpy(out + i + 12, &a3, sizeof(a3));
	}
	for (; i < n; i++)
	{
		float a = h[FIR_SYM_DELAY] * x[i - FIR_SYM_DELAY];
		for (k = 0; k < FIR_SYM_DELAY; k++) a += h[k] * (x[i - 2 * FIR_SYM_DELAY + k] + x[i - k]);
		out[i] = a;
	}
}
