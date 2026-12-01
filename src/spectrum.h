/*
 * Coarse power spectrum of the complex IF signal (384 kHz): 256-point FFTs
 * with a Hann window, power averaged over the samples fed since the last
 * read. Bin k covers (k - 128) * 1.5 kHz after the shift in spectrum_read().
 * Used to find adjacent-channel stations for the automatic IF bandwidth.
 */
#ifndef SPECTRUM_H
#define SPECTRUM_H

#define SPEC_N			256
#define SPEC_RATE		384000
#define SPEC_BIN_HZ		(SPEC_RATE / SPEC_N)		/* 1500 */

struct spectrum
{
	float win[SPEC_N];
	float tw_re[SPEC_N / 2], tw_im[SPEC_N / 2];
	unsigned short rev[SPEC_N];
	double acc[SPEC_N];
	int blocks;
};

void spectrum_init(struct spectrum *s);
/* one FFT of the first SPEC_N samples of the block (n >= SPEC_N) */
void spectrum_feed(struct spectrum *s, const float *re, const float *im, int n);
/* average power per bin, centred (bin SPEC_N/2 = 0 Hz); returns the number of blocks averaged and resets */
int spectrum_read(struct spectrum *s, float *power);
#endif
