#include <math.h>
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
