#include <string.h>
#include "channel.h"
#include "fir.h"

static float u8_table[256];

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

void channel_init(struct channel *c, int if_bw_khz)
{
	int i;
	for (i = 0; i < 256; i++) u8_table[i] = (i - 127.5f) / 128.0f;
	memset(c, 0, sizeof(*c));
	/* anti-alias filter for the decimation to 384 kHz: flat to 130 kHz, -58 dB at 250 kHz, -77 dB at 260 kHz */
	fir_lowpass_win(c->decim_h, CHAN_DECIM_TAPS, 190000, 1536000, FIR_BLACKMAN);
	if (channel_set_if_bandwidth(c, if_bw_khz) < 0) channel_set_if_bandwidth(c, 250);
}

int channel_valid_if_bandwidth(int if_bw_khz)
{
	return if_bw_khz == 80 || if_bw_khz == 110 || if_bw_khz == 150 || if_bw_khz == 200 || if_bw_khz == 250;
}

int channel_set_if_bandwidth(struct channel *c, int if_bw_khz)
{
	if (!channel_valid_if_bandwidth(if_bw_khz)) return -1;
	/* -0.1 dB at the nominal band edge, -50 dB 20 kHz beyond it */
	fir_lowpass(c->if_h, CHAN_IF_TAPS, if_bw_khz * 500.0 + 10000.0, CHAN_RATE);
	c->if_bw_khz = if_bw_khz;
	return 0;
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
	for (i = 0; i < pairs; i += 4)
	{
		const uint8_t *p = iq + 2 * i;
		in_re[i] = u8_table[p[0]];      in_im[i] = u8_table[p[1]];
		in_re[i + 1] = -u8_table[p[3]]; in_im[i + 1] = u8_table[p[2]];
		in_re[i + 2] = -u8_table[p[4]]; in_im[i + 2] = -u8_table[p[5]];
		in_re[i + 3] = u8_table[p[7]];  in_im[i + 3] = -u8_table[p[6]];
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

	/* IF filter */
	for (i = 0; i < nout; i++)
	{
		ptrdiff_t start = (ptrdiff_t) i + 1 - CHAN_IF_TAPS;
		c->out_re[i] = dot(c->if_h, mid_re + start, CHAN_IF_TAPS);
		c->out_im[i] = dot(c->if_h, mid_im + start, CHAN_IF_TAPS);
	}
	memmove(c->mid_re, mid_re + nout - CHAN_IF_TAPS, CHAN_IF_TAPS * sizeof(float));
	memmove(c->mid_im, mid_im + nout - CHAN_IF_TAPS, CHAN_IF_TAPS * sizeof(float));
	c->out_len = (int) nout;
}
