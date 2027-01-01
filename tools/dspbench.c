/*
 * DSP benchmark: runs an rtl_sdr recording through the station pipeline stage
 * by stage and prints the CPU time each stage needs per second of signal.
 *
 *   gcc -O3 -ffast-math -std=gnu11 -Isrc tools/dspbench.c src/channel.c src/cancel.c src/demod.c \
 *       src/stereo.c src/side.c src/fft.c src/agc.c src/rds.c src/fir.c src/flacenc.c src/log.c \
 *       $(pkg-config --cflags --libs flac) -lm -o dspbench
 *   ./dspbench recording.bin [seconds] [shift Hz: 0, +-384000 (sign flips) or any (oscillator); default 384000]
 *              [IF band LO,HI kHz below/above the carrier, e.g. 100,20; default 125,125]
 */
#define _POSIX_C_SOURCE 200809L
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <time.h>
#include "channel.h"
#include "demod.h"
#include "stereo.h"
#include "agc.h"
#include "rds.h"
#include "flacenc.h"

static double cpu_s(void)
{
	struct timespec t;
	clock_gettime(CLOCK_THREAD_CPUTIME_ID, &t);
	return t.tv_sec + t.tv_nsec * 1e-9;
}

static int noop_start(struct source *s, iq_callback_t cb, void *ctx) { return 0; }
static void noop_stop(struct source *s) {}
static int noop_set(struct source *s, uint32_t hz) { return 0; }
static int noop_gain(struct source *s, int g) { return 0; }
static void noop_close(struct source *s) {}
static const struct source_ops noop_ops = { noop_start, noop_stop, noop_set, noop_gain, noop_close };
static size_t flac_bytes;
static void flac_out(const uint8_t *data, size_t len, int is_header, void *ctx) { flac_bytes += len; }

int main(int argc, char **argv)
{
	static struct channel chan;
	static struct demod dem;
	static struct stereo st;
	static struct agc agc;
	static float mpx[MPX_MAX_OUT], audio[2 * (MPX_MAX_OUT / ST_DECIM)];
	static int32_t pcm[2 * (MPX_MAX_OUT / ST_DECIM)];
	struct source src;
	struct rds_state *rds;
	struct flacenc *enc;
	uint8_t *chunk = malloc(SOURCE_CHUNK_BYTES);
	FILE *f;
	double secs = argc > 2 ? atof(argv[2]) : 10, t[7] = { 0 }, t0, t1;
	long chunks = 0, max_chunks;
	const char *names[7] = { "agc", "channel (decimate + IF)", "demod (atan2 + mpx decim)", "rds", "stereo", "float->int", "flac" };
	int i;

	if (argc < 2 || !(f = fopen(argv[1], "rb"))) { fprintf(stderr, "usage: dspbench recording.bin [seconds] [shift Hz] [IF band lo,hi kHz]\n"); return 1; }
	memset(&src, 0, sizeof(src));
	src.ops = &noop_ops;
	src.gain_count = 1; src.gains[0] = 280;
	agc_init(&agc, &src, 1, 280, 402, 1);
	channel_init(&chan, 250, argc > 3 ? atoi(argv[3]) : 1536000 / 4);
	if (argc > 4) { int lo, hi; if (sscanf(argv[4], "%d,%d", &lo, &hi) != 2 || channel_set_if_band(&chan, lo, hi)) { fprintf(stderr, "bad IF band\n"); return 1; } chan.xfade = 0; }
	demod_init(&dem);
	stereo_init(&st, 50);
	rds = rds_create(MPX_RATE);
	enc = flacenc_create(2, 2048, flac_out, NULL);
	max_chunks = (long) (secs * SOURCE_RATE * 2 / SOURCE_CHUNK_BYTES);

	while (chunks < max_chunks)
	{
		int n_mpx, n_audio;
		if (fread(chunk, 1, SOURCE_CHUNK_BYTES, f) != SOURCE_CHUNK_BYTES) { rewind(f); continue; }
		t0 = cpu_s();
		agc_process(&agc, chunk, SOURCE_CHUNK_BYTES);				t1 = cpu_s(); t[0] += t1 - t0; t0 = t1;
		channel_process(&chan, chunk, SOURCE_CHUNK_BYTES / 2);		t1 = cpu_s(); t[1] += t1 - t0; t0 = t1;
		n_mpx = demod_process(&dem, chan.out_re, chan.out_im, chan.out_len, mpx);
																	t1 = cpu_s(); t[2] += t1 - t0; t0 = t1;
		rds_process(rds, mpx, n_mpx);								t1 = cpu_s(); t[3] += t1 - t0; t0 = t1;
		n_audio = stereo_process(&st, mpx, n_mpx, audio);			t1 = cpu_s(); t[4] += t1 - t0; t0 = t1;
		for (i = 0; i < 2 * n_audio; i++)
		{
			float v = audio[i] * 32767.0f;
			pcm[i] = v > 32767.0f ? 32767 : (v < -32768.0f ? -32768 : (int32_t) v);
		}
																	t1 = cpu_s(); t[5] += t1 - t0; t0 = t1;
		flacenc_process(enc, pcm, n_audio);							t1 = cpu_s(); t[6] += t1 - t0;
		chunks++;
	}
	{
		double signal_s = chunks * (SOURCE_CHUNK_BYTES / 2.0) / SOURCE_RATE, total = 0;
		struct rds_info info;
		printf("%.1f s of signal, %ld chunks\n", signal_s, chunks);
		for (i = 0; i < 7; i++)
		{
			printf("  %-28s %6.1f ms/s  (%4.1f %% of one core)\n", names[i], 1000 * t[i] / signal_s, 100 * t[i] / signal_s);
			total += t[i];
		}
		printf("  %-28s %6.1f ms/s  (%4.1f %% of one core)\n", "total", 1000 * total / signal_s, 100 * total / signal_s);
		rds_get(rds, &info);
		printf("pilot %+.1f dB noise %.1f dB stereo %.0f %%  RDS PI %04X PS '%s'  flac %.0f kbit/s\n", st.p19_db - st.n62_db, st.n62_db,
				100 * st.gain, info.pi, info.ps, 8.0 * flac_bytes / signal_s / 1000);
	}
	return 0;
}
