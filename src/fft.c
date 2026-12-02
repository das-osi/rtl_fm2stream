#include <math.h>
#include "fft.h"

void fft(float *re, float *im, int n, int inverse)
{
	int i, j, len;
	/* bit reversal */
	for (i = 1, j = 0; i < n; i++)
	{
		int bit = n >> 1;
		for (; j & bit; bit >>= 1) j ^= bit;
		j ^= bit;
		if (i < j)
		{
			float t = re[i]; re[i] = re[j]; re[j] = t;
			t = im[i]; im[i] = im[j]; im[j] = t;
		}
	}
	for (len = 2; len <= n; len <<= 1)
	{
		double ang = (inverse ? 2.0 : -2.0) * M_PI / len;
		double wr = cos(ang), wi = sin(ang);
		int half = len >> 1, start, k;
		for (start = 0; start < n; start += len)
		{
			double cr = 1.0, ci = 0.0, t;		/* twiddle recurrence in double: 16k steps would drift in float */
			for (k = 0; k < half; k++)
			{
				int a = start + k, b = a + half;
				float fr = (float) cr, fi = (float) ci;
				float tr = re[b] * fr - im[b] * fi, ti = re[b] * fi + im[b] * fr;
				re[b] = re[a] - tr; im[b] = im[a] - ti;
				re[a] += tr; im[a] += ti;
				t = cr * wr - ci * wi; ci = cr * wi + ci * wr; cr = t;
			}
		}
	}
}
