/*
 * RDS block error bench: runs a recording through the receiver chain (channel, demod, RDS) and counts
 * the blocks the decoder accepts, as received or corrected, against the blocks actually sent, so that
 * false corrections show up.
 *
 *   gcc -O2 -DRDS_TEST_HOOK -Isrc tools/rdsbench.c src/channel.c src/cancel.c src/demod.c src/rds.c src/fir.c src/log.c -lm -lpthread -o rdsbench
 *   python3 tools/synth_af.py weak.bin --noise 1.0 --groups weak.txt
 *   ./rdsbench weak.bin weak.txt [passes]
 *
 * A block counts as right when its data word is one the transmitter sent at that place in a group
 * (the synthetic transmitter repeats a few dozen groups); a garbage word passes that by chance with
 * a probability of well under 1 %.
 */
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <stdint.h>
#include "channel.h"
#include "demod.h"
#include "rds.h"
#include "source.h"

static uint16_t sent[4][128];
static int nsent[4];
static long cnt[4][2];				/* [how: bad, ok, corrected, soft-corrected][right] */

void rds_test_block(int idx, uint16_t data, int how)
{
	int i, right = 0;
	if (how) for (i = 0; i < nsent[idx]; i++) if (sent[idx][i] == data) { right = 1; break; }
	cnt[how][right]++;
}

int main(int argc, char **argv)
{
	static struct channel chan;
	static struct demod dem;
	static float mpx[MPX_MAX_OUT];
	struct rds_state *rds;
	uint8_t *chunk = malloc(SOURCE_CHUNK_BYTES);
	FILE *f, *g;
	unsigned w[4];
	int passes = argc > 3 ? atoi(argv[3]) : 1, p, i, j, npis = 0, pi_changes = 0;
	uint16_t pis[8], pi_shown = 0;

	if (argc < 3 || !(f = fopen(argv[1], "rb")) || !(g = fopen(argv[2], "r"))) { fprintf(stderr, "usage: rdsbench recording.bin groups.txt [passes]\n"); return 1; }
	while (fscanf(g, "%x %x %x %x", &w[0], &w[1], &w[2], &w[3]) == 4)
		for (i = 0; i < 4; i++)
		{
			for (j = 0; j < nsent[i] && sent[i][j] != w[i]; j++) ;
			if (j == nsent[i] && nsent[i] < 128) sent[i][nsent[i]++] = (uint16_t) w[i];
		}
	channel_init(&chan, 250, 1536000 / 4);
	demod_init(&dem);
	rds = rds_create(MPX_RATE);
	for (p = 0; p < passes; p++)
	{
		rewind(f);
		while (fread(chunk, 1, SOURCE_CHUNK_BYTES, f) == SOURCE_CHUNK_BYTES)
		{
			int n_mpx;
			struct rds_info info;
			channel_process(&chan, chunk, SOURCE_CHUNK_BYTES / 2);
			n_mpx = demod_process(&dem, chan.out_re, chan.out_im, chan.out_len, mpx);
			rds_process(rds, mpx, n_mpx);
			rds_get(rds, &info);			/* the PI as the status would show it, and how often it changes */
			if (info.pi && info.pi != pi_shown)
			{
				for (i = 0; i < npis && pis[i] != info.pi; i++) ;
				if (i == npis && npis < 8) pis[npis++] = info.pi;
				pi_changes++;
				pi_shown = info.pi;
			}
		}
	}
	{
		struct rds_info info;
		rds_get(rds, &info);
		printf("ok %ld (wrong %ld)  corrected %ld (wrong %ld)  soft %ld (wrong %ld)  bad %ld  | right %ld, wrong %ld | PI %04X PS '%s' | PI shown:",
				cnt[1][1] + cnt[1][0], cnt[1][0], cnt[2][1] + cnt[2][0], cnt[2][0], cnt[3][1] + cnt[3][0], cnt[3][0], cnt[0][0] + cnt[0][1],
				cnt[1][1] + cnt[2][1] + cnt[3][1], cnt[1][0] + cnt[2][0] + cnt[3][0], info.pi, info.ps);
		for (i = 0; i < npis; i++) printf(" %04X", pis[i]);
		printf(", %d changes\n", pi_changes);
	}
	return 0;
}
