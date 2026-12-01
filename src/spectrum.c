#include <math.h>
#include <string.h>
#include "spectrum.h"

void spectrum_init(struct spectrum *s)
{
	int i, j, bit;
	memset(s, 0, sizeof(*s));
	for (i = 0; i < SPEC_N; i++) s->win[i] = (float) (0.5 - 0.5 * cos(2 * M_PI * i / SPEC_N));
	for (i = 0; i < SPEC_N / 2; i++)
	{
		s->tw_re[i] = (float) cos(-2 * M_PI * i / SPEC_N);
		s->tw_im[i] = (float) sin(-2 * M_PI * i / SPEC_N);
	}
	for (i = 0; i < SPEC_N; i++)
	{
		for (j = 0, bit = 0; bit < 8; bit++) j |= ((i >> bit) & 1) << (7 - bit);
		s->rev[i] = (unsigned short) j;
	}
}

void spectrum_feed(struct spectrum *s, const float *re, const float *im, int n)
{
	float xr[SPEC_N], xi[SPEC_N];
	int i, len, half, start, k;

	if (n < SPEC_N) return;
	for (i = 0; i < SPEC_N; i++)
	{
		xr[s->rev[i]] = re[i] * s->win[i];
		xi[s->rev[i]] = im[i] * s->win[i];
	}
	/* iterative radix-2 decimation in time */
	for (len = 2; len <= SPEC_N; len *= 2)
	{
		int step = SPEC_N / len;
		half = len / 2;
		for (start = 0; start < SPEC_N; start += len)
		{
			for (k = 0; k < half; k++)
			{
				float wr = s->tw_re[k * step], wi = s->tw_im[k * step];
				int a = start + k, b = a + half;
				float tr = xr[b] * wr - xi[b] * wi, ti = xr[b] * wi + xi[b] * wr;
				xr[b] = xr[a] - tr; xi[b] = xi[a] - ti;
				xr[a] += tr;        xi[a] += ti;
			}
		}
	}
	for (i = 0; i < SPEC_N; i++) s->acc[i] += xr[i] * xr[i] + xi[i] * xi[i];
	s->blocks++;
}

int spectrum_read(struct spectrum *s, float *power)
{
	int i, n = s->blocks;
	double scale = n > 0 ? 1.0 / (n * (double) SPEC_N * SPEC_N * 0.375) : 0;	/* Hann window power 0.375 */
	for (i = 0; i < SPEC_N; i++) power[(i + SPEC_N / 2) % SPEC_N] = (float) (s->acc[i] * scale);
	memset(s->acc, 0, sizeof(s->acc));
	s->blocks = 0;
	return n;
}
