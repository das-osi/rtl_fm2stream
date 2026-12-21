/*
 * RDS decoder, see rds.h.
 *
 * Signal path (all per MPX sample, cheap):
 *   pilot resonator  : mix by a 19 kHz phasor, 3 one-pole low-passes (300 Hz)
 *   carrier          : (phasor * pilot baseband)^3 is a 57 kHz reference locked
 *                      to the pilot, which is how the transmitter derives it
 *   RDS baseband     : mix by the conjugate carrier, 3 one-pole low-passes (3 kHz each)
 *   decimate by DEC  : symbol processing at ~24 kHz
 * Symbol processing:
 *   BPSK phase       : second-moment estimate (angle of mean z^2 / 2), projection
 *   matched filter   : biphase pulse = difference of two half-symbol sums
 *   timing           : early/late gate, plus a periodic energy search over the
 *                      symbol period to escape the half-symbol lock biphase allows
 *   differential decode -> bits
 * Bits: syndrome of every 26-bit window; sync when two consecutive blocks carry
 * consecutive offset words; groups parsed once all four blocks check out.
 */
#include <math.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <time.h>
#include <pthread.h>

#include "rds.h"
#include "log.h"

#define BAUD			1187.5
#define PI2				6.283185307179586f

/* loop parameters (overridable for experiments) */
#ifndef RDS_LP_HZ
#define RDS_LP_HZ		3000.0f		/* RDS baseband one-pole cutoff, three stages */
#endif
#ifndef RDS_MU
#define RDS_MU			0.25		/* early/late timing gain, in decimated samples */
#endif
#ifndef RDS_PH_BLOCK
#define RDS_PH_BLOCK	8192		/* decimated samples per phase estimate update (~340 ms) */
#endif
#ifndef RDS_ACQ_RATIO
#define RDS_ACQ_RATIO	1.3f		/* re-centre timing when another phase has this much more energy */
#endif
#define RDS_REL_AVG		256.0f		/* symbols in the running mean of the matched filter's magnitude */

/* offset words and their syndromes */
enum { OFF_A, OFF_B, OFF_C, OFF_Cp, OFF_D, OFF_NONE };
static const uint16_t offset_word[5] = { 0x0FC, 0x198, 0x168, 0x350, 0x1B4 };
static uint16_t offset_syndrome[5];
/* hard-decision correction (only for comparison now, RDS_HARD=2): syndrome -> error pattern for single
 * bit errors and bursts of two. The code could correct bursts of five, but then four in ten garbage
 * blocks would be "corrected" into valid ones; with two it is one in twenty. */
static uint32_t fec_table[1024];
static int fec_enabled = 1;
#ifdef RDS_TEST_HOOK
void rds_test_block(int idx, uint16_t data, int how);	/* tools/rdsbench.c: how 0 bad, 1 ok, 2 corrected, 3 corrected by soft decisions */
#define TEST_BLOCK(i, d, h) rds_test_block(i, d, h)
#else
#define TEST_BLOCK(i, d, h) ((void) 0)
#endif

static const char *pty_names[32] = {
	"None", "News", "Current affairs", "Information", "Sport", "Education", "Drama", "Culture",
	"Science", "Varied", "Pop music", "Rock music", "Easy listening", "Light classical",
	"Serious classical", "Other music", "Weather", "Finance", "Children's programmes",
	"Social affairs", "Religion", "Phone-in", "Travel", "Leisure", "Jazz music", "Country music",
	"National music", "Oldies music", "Folk music", "Documentary", "Alarm test", "Alarm"
};

/* RDS character table (EN 50067 Annex E, G0 set), codes 0x80..0xFF as Unicode */
static const uint16_t rds_charset_high[128] = {
	0x00E1, 0x00E0, 0x00E9, 0x00E8, 0x00ED, 0x00EC, 0x00F3, 0x00F2, 0x00FA, 0x00F9, 0x00D1, 0x00C7, 0x015E, 0x00DF, 0x00A1, 0x0132,
	0x00E2, 0x00E4, 0x00EA, 0x00EB, 0x00EE, 0x00EF, 0x00F4, 0x00F6, 0x00FB, 0x00FC, 0x00F1, 0x00E7, 0x015F, 0x011F, 0x0131, 0x0133,
	0x00AA, 0x03B1, 0x00A9, 0x2030, 0x01E6, 0x011B, 0x0148, 0x0151, 0x03C0, 0x20AC, 0x00A3, 0x0024, 0x2190, 0x2191, 0x2192, 0x2193,
	0x00BA, 0x00B9, 0x00B2, 0x00B3, 0x00B1, 0x0130, 0x0144, 0x0171, 0x00B5, 0x00BF, 0x00F7, 0x00B0, 0x00BC, 0x00BD, 0x00BE, 0x00A7,
	0x00C1, 0x00C0, 0x00C9, 0x00C8, 0x00CD, 0x00CC, 0x00D3, 0x00D2, 0x00DA, 0x00D9, 0x0158, 0x010C, 0x0160, 0x017D, 0x00D0, 0x013F,
	0x00C2, 0x00C4, 0x00CA, 0x00CB, 0x00CE, 0x00CF, 0x00D4, 0x00D6, 0x00DB, 0x00DC, 0x0159, 0x010D, 0x0161, 0x017E, 0x0111, 0x0140,
	0x00C3, 0x00C5, 0x00C6, 0x0152, 0x0177, 0x00DD, 0x00D5, 0x00D8, 0x00DE, 0x014A, 0x0154, 0x0106, 0x015A, 0x0179, 0x0166, 0x00F0,
	0x00E3, 0x00E5, 0x00E6, 0x0153, 0x0175, 0x00FD, 0x00F5, 0x00F8, 0x00FE, 0x014B, 0x0155, 0x0107, 0x015B, 0x017A, 0x0167, 0x0020
};

struct cplx { float re, im; };

struct rds_state
{
	int rate;
	/* pilot resonator */
	struct cplx w19, z19, y19[3];
	float a19;
	/* RDS mixer and low-pass */
	struct cplx y57[3];
	float a57;
	/* decimation */
	int dec, dec_cnt;
	double fs2, spb;
	/* phase estimate */
	double q_re, q_im;
	float cth, sth;
	int ph_cnt;
	/* matched filter: ring of the last 2*half decimated samples */
	int half;
	float *dr;
	int dr_pos;
	float s1, s2;
	float mr[8];				/* recent matched filter outputs */
	int64_t n2;					/* decimated sample counter (24000 a second: 32 bits would last a day) */
	double t_next;				/* next decision instant (in decimated samples) */
	int prev_sym;
	/* soft decisions: |matched filter| of the last 32 symbols (rel[sym_n & 31]) and its running mean */
	float rel[32];
	unsigned sym_n;
	float rel_avg;
	/* timing acquisition: energy per phase bin over the symbol period */
	float acq[64];
	int acq_bins, acq_syms;
	/* bit level */
	uint32_t bits;				/* last 26 bits */
	int nbits;					/* bits since last block boundary */
	int synced;
	int expect;					/* offset expected next */
	int last_off;				/* offset of the last matching block while searching */
	int since_match;
	int bad_run;
	uint16_t block[4];
	int block_ok[4];
	int block_off[4];
	int block_fixed[4];			/* the block was repaired */
	uint16_t pi_last;			/* block A of the last complete group */
	/* programme data */
	char ps_raw[RDS_PS_LEN];
	int ps_mask;
	char ps_pending[RDS_PS_LEN];	/* segments of the cycle being received */
	int ps_next;					/* segment expected next; a name is taken only from four segments received in order */
	char rt_raw[RDS_RT_LEN];
	int rt_mask, rt_flag, rt_len;
	char ptyn_raw[RDS_PS_LEN];
	int ptyn_mask, ptyn_flag;
	int af_expect;					/* AFs announced by the last method-A header, 0 = none */
	int af_lfmf;					/* the next AF code is an LF/MF frequency (after code 250) */
	/* exposed */
	volatile int reset_req;
	pthread_mutex_t m;
	struct rds_info info;
};

static void rds_reset_internal(struct rds_state *s);

/* ---- block CRC: g(x) = x^10 + x^8 + x^7 + x^5 + x^4 + x^3 + 1 ---- */

static uint16_t syndrome26(uint32_t block)
{
	uint32_t reg = 0;
	int i;
	for (i = 25; i >= 0; i--)
	{
		uint32_t msb = (reg >> 9) & 1;
		reg = ((reg << 1) | ((block >> i) & 1)) & 0x3FF;
		if (msb) reg ^= 0x1B9;
	}
	return (uint16_t) reg;
}

static int match_offset(uint16_t syn)
{
	int i;
	for (i = 0; i < 5; i++)
		if (syn == offset_syndrome[i]) return i;
	return OFF_NONE;
}

/* which offset must follow the given one */
static int next_offset(int off)
{
	switch (off)
	{
	case OFF_A: return OFF_B;
	case OFF_B: return OFF_C;		/* C or C' are both accepted there */
	case OFF_C: case OFF_Cp: return OFF_D;
	default: return OFF_A;
	}
}

/* position of a block with the given offset inside its group */
static int block_index(int off)
{
	switch (off)
	{
	case OFF_A: return 0;
	case OFF_B: return 1;
	case OFF_C: case OFF_Cp: return 2;
	default: return 3;
	}
}

static int offset_fits(int got, int expect)
{
	if (expect == OFF_C) return got == OFF_C || got == OFF_Cp;
	return got == expect;
}

/* ---- text ---- */

static int put_utf8(char *out, unsigned cp)
{
	if (cp < 0x80) { out[0] = (char) cp; return 1; }
	if (cp < 0x800) { out[0] = (char) (0xC0 | (cp >> 6)); out[1] = (char) (0x80 | (cp & 0x3F)); return 2; }
	out[0] = (char) (0xE0 | (cp >> 12)); out[1] = (char) (0x80 | ((cp >> 6) & 0x3F)); out[2] = (char) (0x80 | (cp & 0x3F));
	return 3;
}

/* convert RDS text to UTF-8, drop trailing spaces */
static void rds_to_utf8(const char *in, int len, char *out)
{
	int i = 0, o = 0, end = len;
	while (end > 0 && ((unsigned char) in[end - 1] == ' ' || (unsigned char) in[end - 1] == 0)) end--;
	while (i < end && in[i] == ' ') i++;
	for (; i < end; i++)
	{
		unsigned c = (unsigned char) in[i];
		if (c < 0x20) c = ' ';
		else if (c == 0x7F) c = ' ';
		else if (c >= 0x80) c = rds_charset_high[c - 0x80];
		o += put_utf8(out + o, c);
	}
	out[o] = 0;
}

const char *rds_pty_name(int pty)
{
	return (pty >= 0 && pty < 32) ? pty_names[pty] : "";
}

/* ---- group handling ---- */

/* publish the PS name, and the RadioText only when a complete new text is in (with_rt):
 * stations rotate several texts, and the old one stays up until the next is complete */
static void publish_text(struct rds_state *s, int with_rt)
{
	char ps[RDS_PS_LEN * 3 + 1] = "", rt[RDS_RT_LEN * 3 + 1] = "";
	int changed = 0;

	if (s->ps_mask == 0xF) rds_to_utf8(s->ps_raw, RDS_PS_LEN, ps);
	if (with_rt && s->rt_len > 0) rds_to_utf8(s->rt_raw, s->rt_len, rt);

	pthread_mutex_lock(&s->m);
	if (strcmp(ps, s->info.ps)) { strcpy(s->info.ps, ps); changed = 1; }
	if (with_rt && strcmp(rt, s->info.rt)) { strcpy(s->info.rt, rt); changed = 1; }
	if (changed) s->info.seq++;
	pthread_mutex_unlock(&s->m);
}

/* alternative frequency codes (method A): 1..204 = 87.6 + (code-1)*0.1 MHz, 224..249 = "n AFs follow",
 * 250 = the next code is an LF/MF frequency (not kept: an FM receiver cannot use it) */
static void add_af(struct rds_state *s, int code)
{
	int khz, i;
	if (s->af_lfmf) { s->af_lfmf = 0; return; }
	if (code == 250) { s->af_lfmf = 1; return; }
	if (code >= 224 && code <= 249) { s->af_expect = code - 224; s->info.af_total = s->af_expect; return; }
	if (code < 1 || code > 204) return;
	khz = 87600 + (code - 1) * 100;
	for (i = 0; i < s->info.af_count; i++) if (s->info.af_khz[i] == khz) { if (s->info.af_seen[i] < 1000) s->info.af_seen[i]++; return; }
	if (s->info.af_count < RDS_MAX_AF) { s->info.af_seen[s->info.af_count] = 1; s->info.af_khz[s->info.af_count++] = khz; }
}

/* modified Julian day -> calendar date (RDS clock time, group 4A) */
static void mjd_to_date(int mjd, int *year, int *month, int *day)
{
	int y = (int) ((mjd - 15078.2) / 365.25);
	int m = (int) ((mjd - 14956.1 - (int) (y * 365.25)) / 30.6001);
	int d = mjd - 14956 - (int) (y * 365.25) - (int) (m * 30.6001);
	int k = (m == 14 || m == 15) ? 1 : 0;
	*year = 1900 + y + k;
	*month = m - 1 - k * 12;
	*day = d;
}

static void handle_group(struct rds_state *s)
{
	uint16_t a = s->block[0], b = s->block[1], c = s->block[2], d = s->block[3];
	int gtype = b >> 12, version = (b >> 11) & 1;
	int i;

	pthread_mutex_lock(&s->m);
	s->info.groups++;
	s->info.group_count[gtype][version]++;
	/* a repaired block A gives the PI only when the group before had the same: a false repair would
	   otherwise show another programme for a moment (AF checks read the PI) */
	if (!s->block_fixed[0] || a == s->pi_last) s->info.pi = a;
	s->pi_last = a;
	s->info.tp = (b >> 10) & 1;
	s->info.pty = (b >> 5) & 0x1F;
	pthread_mutex_unlock(&s->m);

	if (gtype == 0)
	{
		int seg = b & 3;
		pthread_mutex_lock(&s->m);
		s->info.ta = (b >> 4) & 1;
		s->info.ms = (b >> 3) & 1;
		if (version == 0) { s->af_lfmf = 0; add_af(s, c >> 8); add_af(s, c & 0xFF); }
		pthread_mutex_unlock(&s->m);
		/* stations with a dynamic PS change the text every few seconds; taking the segments as they
		 * come would mix two texts, so a name is accepted only from segments 0,1,2,3 received in order */
		if (seg != s->ps_next) s->ps_next = seg == 0 ? 0 : -1;
		if (seg == s->ps_next)
		{
			s->ps_pending[2 * seg] = (char) (d >> 8);
			s->ps_pending[2 * seg + 1] = (char) (d & 0xFF);
			if (++s->ps_next == 4)
			{
				memcpy(s->ps_raw, s->ps_pending, RDS_PS_LEN);
				s->ps_mask = 0xF;
				s->ps_next = 0;
				publish_text(s, 0);
			}
		}
	}
	else if (gtype == 1 && version == 0)
	{
		/* 1A: block C variant 0 carries the extended country code in its low byte */
		LOGD("RDS 1A: C=%04X variant %d", c, (c >> 12) & 7);
		if (((c >> 12) & 7) == 0)
		{
			pthread_mutex_lock(&s->m);
			s->info.ecc = c & 0xFF;
			pthread_mutex_unlock(&s->m);
		}
	}
	else if (gtype == 4 && version == 0)
	{
		/* 4A clock time: MJD = 2 bits of B + 15 bits of C, hour = 1 bit of C + 4 bits of D, minute 6 bits, offset sign + 5 half hours */
		int mjd = ((b & 3) << 15) | (c >> 1);
		int hour = ((c & 1) << 4) | (d >> 12);
		int minute = (d >> 6) & 0x3F;
		int offset = (d & 0x1F) * 30 * ((d >> 5) & 1 ? -1 : 1);
		if (mjd >= 51544 && mjd <= 88127 && hour < 24 && minute < 60)		/* 2000-01-01 .. 2100-02-28, where the date formula holds */
		{
			int year, month, day;
			struct timespec now;
			/* the transmitted time is UTC; apply the offset to show the local time the station means */
			long t = (long) hour * 60 + minute + offset;
			int dayshift = t < 0 ? -1 : (t >= 1440 ? 1 : 0);
			t -= dayshift * 1440;
			mjd_to_date(mjd + dayshift, &year, &month, &day);
			clock_gettime(CLOCK_MONOTONIC, &now);
			pthread_mutex_lock(&s->m);
			s->info.ct_valid = 1;
			s->info.ct_year = year; s->info.ct_month = month; s->info.ct_day = day;
			s->info.ct_hour = (int) (t / 60); s->info.ct_min = (int) (t % 60);
			s->info.ct_offset_min = offset;
			s->info.ct_received_at = now.tv_sec + now.tv_nsec * 1e-9;
			pthread_mutex_unlock(&s->m);
		}
	}
	else if (gtype == 10 && version == 0)
	{
		/* 10A programme type name: two segments of four characters, A/B flag like RadioText */
		int flag = (b >> 4) & 1, seg = b & 1;
		if (flag != s->ptyn_flag) { s->ptyn_flag = flag; s->ptyn_mask = 0; memset(s->ptyn_raw, ' ', sizeof(s->ptyn_raw)); }
		s->ptyn_raw[seg * 4] = (char) (c >> 8); s->ptyn_raw[seg * 4 + 1] = (char) (c & 0xFF);
		s->ptyn_raw[seg * 4 + 2] = (char) (d >> 8); s->ptyn_raw[seg * 4 + 3] = (char) (d & 0xFF);
		s->ptyn_mask |= 1 << seg;
		if (s->ptyn_mask == 3)
		{
			char ptyn[RDS_PS_LEN * 3 + 1];
			rds_to_utf8(s->ptyn_raw, RDS_PS_LEN, ptyn);
			pthread_mutex_lock(&s->m);
			strcpy(s->info.ptyn, ptyn);
			pthread_mutex_unlock(&s->m);
		}
	}
	else if (gtype == 2)
	{
		int flag = (b >> 4) & 1, seg = b & 0xF, pos, nchars, k;
		uint16_t chars[2];
		if (flag != s->rt_flag || s->rt_flag < 0)
		{
			/* new text: start over */
			s->rt_flag = flag;
			s->rt_mask = 0;
			s->rt_len = 0;
			memset(s->rt_raw, ' ', sizeof(s->rt_raw));
		}
		if (version == 0) { chars[0] = c; chars[1] = d; nchars = 4; pos = seg * 4; }
		else { chars[0] = d; chars[1] = 0; nchars = 2; pos = seg * 2; }
		for (k = 0; k < nchars; k++)
		{
			char ch = (char) ((k & 1) ? (chars[k / 2] & 0xFF) : (chars[k / 2] >> 8));
			s->rt_raw[pos + k] = ch;
		}
		s->rt_mask |= 1 << seg;
		/* complete? either every segment seen, or a CR terminator with everything before it seen */
		{
			int total = 16, end = -1, complete;		/* 16 segments: of 4 characters in 2A (64), of 2 in 2B (32) */
			for (i = 0; i < total * (version == 0 ? 4 : 2); i++)
				if (s->rt_raw[i] == 0x0D) { end = i; break; }
			if (end >= 0)
			{
				int need = end / (version == 0 ? 4 : 2) + 1;
				complete = ((s->rt_mask + 1) & s->rt_mask) == 0 && s->rt_mask >= (1 << need) - 1;
				if (complete) { s->rt_len = end; publish_text(s, 1); }
			}
			else
			{
				complete = s->rt_mask == (1 << total) - 1;
				if (complete) { s->rt_len = total * (version == 0 ? 4 : 2); publish_text(s, 1); }
			}
		}
	}
}

/* ---- bit level ---- */

/*
 * Soft-decision correction: a data bit is the change between two biphase symbols, so a wrong symbol
 * k (0 = the previous block's last) flips data bits k-1 and k. The six symbols the matched filter was
 * least sure of (each below 0.6 of the running mean magnitude) are tried flipped, in every combination
 * (63), and the cheapest one (sum of their magnitudes, at most 1.0 of the mean) that gives the expected
 * offset's syndrome is taken. Only in sync, where the offset is known. If the last symbol was wrong,
 * the next block's first bit is taken against the corrected one.
 *
 * Measured with tools/rdsbench.c on tools/synth_af.py signals (three files each, two passes), blocks
 * right / wrong, against the hard-decision table (single bits and bursts of two) used before:
 *   noise reading -33.5 dB: 1109 / 33 before, 1556 / 14 now
 *   -33.1 dB:                 562 / 39 before,  943 / 17 now
 *   -31.9 dB:                 183 / 20 before,  371 / 17 now
 * Strong signals are unchanged. Seven or eight symbols, or a higher cost limit, get up to a quarter
 * more blocks right with up to twice as many wrong; keeping the hard table behind the soft one gets
 * 4..20 % more, but one in nine of those wrong.
 * Experiment knobs (environment): RDS_SOFT_L (0: off), RDS_SOFT_COST, RDS_SOFT_EACH, RDS_HARD (0 none,
 * 1 single bits, 2 the old table, after the soft attempt).
 */
static int soft_l = 6, hard_mode = 0;
static float soft_cost = 1.0f, soft_each = 0.6f;

static uint16_t synflip[27];		/* symbol k flipped: its syndrome, and the data bits it changes */
static uint32_t patflip[27];

static uint32_t soft_fix(struct rds_state *s, uint16_t syn, int *off, int *flip_last)
{
	int k, j, idx[8], n = 0, mask, best_mask = 0, targets[2], nt = 1, t;
	float rn[27], best = 1e9f;
	if (soft_l <= 0 || s->rel_avg <= 0) return 0;
	for (k = 0; k < 27; k++) rn[k] = s->rel[(s->sym_n - 27 + k) & 31] / s->rel_avg;
	/* the soft_l least sure symbols */
	for (k = 0; k < 27; k++)
	{
		if (rn[k] >= soft_each) continue;
		if (n < soft_l) j = n++;
		else if (rn[k] < rn[idx[soft_l - 1]]) j = soft_l - 1;
		else continue;
		for (; j > 0 && rn[idx[j - 1]] > rn[k]; j--) idx[j] = idx[j - 1];
		idx[j] = k;
	}
	targets[0] = *off;
	if (*off == OFF_C) { targets[1] = OFF_Cp; nt = 2; }
	for (mask = 1; mask < (1 << n); mask++)
	{
		uint16_t sc = syn;
		float cost = 0;
		for (j = 0; j < n; j++) if (mask >> j & 1) { sc ^= synflip[idx[j]]; cost += rn[idx[j]]; }
		for (t = 0; t < nt; t++)
			if (sc == offset_syndrome[targets[t]] && cost < best) { best = cost; best_mask = mask; *off = targets[t]; }
	}
	if (!best_mask || best > soft_cost) return 0;
	{
		uint32_t pat = 0;
		*flip_last = 0;
		for (j = 0; j < n; j++) if (best_mask >> j & 1) { pat ^= patflip[idx[j]]; if (idx[j] == 26) *flip_last = 1; }
		return pat;
	}
}

static void feed_bit(struct rds_state *s, int bit)
{
	uint16_t syn;
	int off;

	s->bits = ((s->bits << 1) | (bit & 1)) & 0x3FFFFFF;
	s->nbits++;

	if (!s->synced)
	{
		s->since_match++;
		syn = syndrome26(s->bits);
		off = match_offset(syn);
		if (off != OFF_NONE)
		{
			if (s->last_off != OFF_NONE && s->since_match == 26 && offset_fits(off, next_offset(s->last_off)))
			{
				/* two consecutive blocks with consecutive offsets: in sync */
				s->synced = 1;
				s->bad_run = 0;
				s->nbits = 0;
				s->expect = next_offset(off);
				memset(s->block_ok, 0, sizeof(s->block_ok));
				/* keep the block we just completed */
				{
					int idx = block_index(off);
					s->block[idx] = (uint16_t) (s->bits >> 10);
					s->block_ok[idx] = 1;
					s->block_off[idx] = off;
					s->block_fixed[idx] = 0;
				}
				pthread_mutex_lock(&s->m);
				s->info.synced = 1;
				pthread_mutex_unlock(&s->m);
			}
			s->last_off = off;
			s->since_match = 0;
		}
		return;
	}

	if (s->nbits < 26) return;
	s->nbits = 0;

	syn = syndrome26(s->bits);
	off = match_offset(syn);
	{
		int idx = block_index(s->expect), soft = 0;
		uint32_t fix = 0;
		if (!offset_fits(off, s->expect) && fec_enabled)
		{
			int soff = s->expect, flip_last = 0;
			fix = soft_fix(s, syn, &soff, &flip_last);
			if (fix) { off = soff; soft = 1; if (flip_last) s->prev_sym ^= 1; }
			else if (hard_mode)
			{
				/* the syndrome is linear: syndrome(received) ^ syndrome(offset word) = syndrome(error pattern) */
				fix = fec_table[syn ^ offset_syndrome[s->expect]];
				if (fix && hard_mode == 1 && (fix & (fix - 1))) fix = 0;
				if (!fix && s->expect == OFF_C) { fix = fec_table[syn ^ offset_syndrome[OFF_Cp]]; if (fix && hard_mode == 1 && (fix & (fix - 1))) fix = 0; if (fix) off = OFF_Cp; }
				else if (fix) off = s->expect;
			}
		}
		if (fix)
		{
			/* corrected: use the data, but do not let it prop up the block synchronisation */
			s->block[idx] = (uint16_t) ((s->bits ^ fix) >> 10);
			s->block_ok[idx] = 1;
			s->block_off[idx] = off;
			s->block_fixed[idx] = 1;
			TEST_BLOCK(idx, s->block[idx], 2 + soft);
			(void) soft;
			pthread_mutex_lock(&s->m);
			s->info.blocks_corrected++;
			pthread_mutex_unlock(&s->m);
		}
		else if (offset_fits(off, s->expect))
		{
			s->block[idx] = (uint16_t) (s->bits >> 10);
			s->block_ok[idx] = 1;
			s->block_off[idx] = off;
			s->block_fixed[idx] = 0;
			TEST_BLOCK(idx, s->block[idx], 1);
			if (s->bad_run > 0) s->bad_run--;
			pthread_mutex_lock(&s->m);
			s->info.blocks_ok++;
			pthread_mutex_unlock(&s->m);
		}
		else
		{
			s->block_ok[idx] = 0;
			TEST_BLOCK(idx, 0, 0);
			s->bad_run += 2;
			pthread_mutex_lock(&s->m);
			s->info.blocks_bad++;
			pthread_mutex_unlock(&s->m);
		}
		if (idx == 3)
		{
			if (s->block_ok[0] && s->block_ok[1] && s->block_ok[2] && s->block_ok[3])
				handle_group(s);
			memset(s->block_ok, 0, sizeof(s->block_ok));
		}
		s->expect = next_offset(s->expect);
	}

	if (s->bad_run > 24)
	{
		/* lost it: search again */
		s->synced = 0;
		s->last_off = OFF_NONE;
		s->since_match = 0;
		pthread_mutex_lock(&s->m);
		s->info.synced = 0;
		pthread_mutex_unlock(&s->m);
	}
}

/* ---- symbol level ---- */

static void symbol_sample(struct rds_state *s, float d)
{
	float m, late, early, mid, err;
	int i, bin;

	/* sliding half-symbol sums */
	{
		int pos_old = s->dr_pos;						/* oldest sample (leaving the second half) */
		int pos_mid = (s->dr_pos + s->half) % (2 * s->half);	/* sample moving from first half to second */
		float leaving_second = s->dr[pos_old];
		float moving = s->dr[pos_mid];
		s->s2 += moving - leaving_second;
		s->s1 += d - moving;
		s->dr[pos_old] = d;
		s->dr_pos = (s->dr_pos + 1) % (2 * s->half);
	}
	m = s->s1 - s->s2;
	for (i = 7; i > 0; i--) s->mr[i] = s->mr[i - 1];
	s->mr[0] = m;
	s->n2++;

	/* timing acquisition statistics */
	bin = (int) (fmod((double) s->n2 - s->t_next, s->spb) + s->spb) % s->acq_bins;
	if (bin < 0) bin += s->acq_bins;
	if (bin >= s->acq_bins) bin = s->acq_bins - 1;
	s->acq[bin] += fabsf(m);

	if ((double) s->n2 >= s->t_next + 2.0)
	{
		late = fabsf(s->mr[0]);
		mid = s->mr[2];
		early = fabsf(s->mr[4]);
		err = (late - early) / (late + early + 1e-6f);
		s->t_next += s->spb + RDS_MU * err;
		{
			int sym = mid > 0, bit = sym ^ s->prev_sym;
			float r = fabsf(mid);
			s->rel[s->sym_n++ & 31] = r;
			s->rel_avg = s->rel_avg > 0 ? s->rel_avg + (r - s->rel_avg) * (1.0f / RDS_REL_AVG) : r;
			s->prev_sym = sym;				/* (before feed_bit, which may correct it) */
			feed_bit(s, bit);
		}
		if (++s->acq_syms >= 256)
		{
			/* re-centre on the phase with the most matched-filter energy */
			int best = 0;
			for (i = 1; i < s->acq_bins; i++) if (s->acq[i] > s->acq[best]) best = i;
			if (s->acq[best] > RDS_ACQ_RATIO * s->acq[0])
			{
				double shift = best;
				if (shift > s->spb / 2) shift -= s->spb;
				s->t_next += shift;
			}
			memset(s->acq, 0, sizeof(s->acq));
			s->acq_syms = 0;
		}
	}
}

/* ---- public ---- */

/* the tables every decoder shares, built once (decoders are created in several threads: stations, scans) */
static pthread_once_t tables_once = PTHREAD_ONCE_INIT;
static void tables_init(void)
{
	int i, pos;
	for (i = 0; i < 5; i++) offset_syndrome[i] = syndrome26(offset_word[i]);
	fec_enabled = getenv("RDS_NO_FEC") == NULL;
	if (getenv("RDS_SOFT_L")) soft_l = atoi(getenv("RDS_SOFT_L"));
	if (getenv("RDS_SOFT_COST")) soft_cost = (float) atof(getenv("RDS_SOFT_COST"));
	if (getenv("RDS_SOFT_EACH")) soft_each = (float) atof(getenv("RDS_SOFT_EACH"));
	if (getenv("RDS_HARD")) hard_mode = atoi(getenv("RDS_HARD"));
	if (soft_l > 8) soft_l = 8;
	for (pos = 0; pos < 26; pos++)
	{
		uint32_t e1 = 1u << pos, e2 = pos < 25 ? 3u << pos : 0;
		fec_table[syndrome26(e1)] = e1;
		if (e2 && !fec_table[syndrome26(e2)]) fec_table[syndrome26(e2)] = e2;
	}
	fec_table[0] = 0;
	for (i = 0; i < 27; i++)
	{
		patflip[i] = (i >= 1 ? 1u << (26 - i) : 0) | (i <= 25 ? 1u << (25 - i) : 0);
		synflip[i] = syndrome26(patflip[i]);
	}
}

struct rds_state *rds_create(int mpx_rate)
{
	struct rds_state *s = calloc(1, sizeof(*s));
	float w;

	if (!s) return NULL;
	pthread_once(&tables_once, tables_init);

	s->rate = mpx_rate;
	w = PI2 * 19000.0f / (float) mpx_rate;
	s->w19.re = cosf(w); s->w19.im = sinf(w);
	s->a19 = expf(-PI2 * 300.0f / (float) mpx_rate);
	s->a57 = expf(-PI2 * RDS_LP_HZ / (float) mpx_rate);
	s->dec = mpx_rate / 24000;
	if (s->dec < 1) s->dec = 1;
	s->fs2 = (double) mpx_rate / s->dec;
	s->spb = s->fs2 / BAUD;
	s->half = (int) (s->spb / 2 + 0.5);
	s->dr = calloc(2 * s->half, sizeof(float));
	s->acq_bins = (int) s->spb;
	if (s->acq_bins > 64) s->acq_bins = 64;
	pthread_mutex_init(&s->m, NULL);
	s->info.pty = s->info.tp = s->info.ta = s->info.ms = -1;
	s->info.ecc = -1;
	rds_reset_internal(s);
	return s;
}

void rds_destroy(struct rds_state *s)
{
	if (!s) return;
	pthread_mutex_destroy(&s->m);
	free(s->dr);
	free(s);
}

void rds_reset(struct rds_state *s)
{
	/* the decoder state belongs to the processing thread; only clear what is published */
	s->reset_req = 1;
	pthread_mutex_lock(&s->m);
	{
		unsigned seq = s->info.seq;
		memset(&s->info, 0, sizeof(s->info));
		s->info.pty = s->info.tp = s->info.ta = s->info.ms = -1;
		s->info.ecc = -1;
		s->info.seq = seq + 1;
	}
	pthread_mutex_unlock(&s->m);
}

static void rds_reset_internal(struct rds_state *s)
{
	s->z19.re = 1; s->z19.im = 0;
	memset(s->y19, 0, sizeof(s->y19));
	memset(s->y57, 0, sizeof(s->y57));
	s->dec_cnt = 0;
	s->q_re = s->q_im = 0;
	s->cth = 1; s->sth = 0;
	s->ph_cnt = 0;
	memset(s->dr, 0, 2 * s->half * sizeof(float));
	s->dr_pos = 0;
	s->s1 = s->s2 = 0;
	memset(s->mr, 0, sizeof(s->mr));
	s->n2 = 0;
	s->t_next = s->spb;
	s->prev_sym = 0;
	s->sym_n = 0;
	s->rel_avg = 0;
	memset(s->acq, 0, sizeof(s->acq));
	s->acq_syms = 0;
	s->bits = 0;
	s->nbits = 0;
	s->synced = 0;
	s->expect = OFF_A;
	s->last_off = OFF_NONE;
	s->since_match = 0;
	s->bad_run = 0;
	memset(s->block_ok, 0, sizeof(s->block_ok));
	memset(s->block_fixed, 0, sizeof(s->block_fixed));
	s->pi_last = 0;
	memset(s->ps_raw, ' ', sizeof(s->ps_raw));
	s->ps_mask = 0;
	s->ps_next = 0;
	memset(s->rt_raw, ' ', sizeof(s->rt_raw));
	s->rt_mask = 0;
	s->rt_flag = -1;
	s->rt_len = 0;
	memset(s->ptyn_raw, ' ', sizeof(s->ptyn_raw));
	s->ptyn_mask = 0;
	s->ptyn_flag = -1;
	s->af_expect = 0;
	s->af_lfmf = 0;
	s->reset_req = 0;
}

/* PI country nibble x ECC -> country (IEC 62106 annex D; the European entries) */
const char *rds_country(uint16_t pi, int ecc)
{
	static const struct { int ecc; const char *names[16]; } table[] = {
		{ 0xE0, { "", "DE", "DZ", "AD", "IL", "IT", "BE", "RU", "PS", "AL", "AT", "HU", "MT", "DE", "", "EG" } },
		{ 0xE1, { "", "GR", "CY", "SM", "CH", "JO", "FI", "LU", "BG", "DK", "GI", "IQ", "GB", "LY", "RO", "FR" } },
		{ 0xE2, { "", "MA", "CZ", "PL", "VA", "SK", "SY", "TN", "", "LI", "IS", "MC", "LT", "RS", "ES", "NO" } },
		{ 0xE3, { "", "ME", "IE", "TR", "MK", "", "", "", "NL", "LV", "LB", "AZ", "HR", "KZ", "SE", "BY" } },
		{ 0xE4, { "", "MD", "EE", "KG", "", "", "UA", "KS", "PT", "SI", "AM", "", "GE", "", "", "BA" } },
	};
	size_t i;
	for (i = 0; i < sizeof(table) / sizeof(table[0]); i++)
		if (table[i].ecc == ecc) return table[i].names[pi >> 12];
	return "";
}

void rds_process(struct rds_state *s, const float *mpx, int n)
{
	int i, k;
	struct cplx z, w = s->w19;
	float a19 = s->a19, b19 = 1.0f - a19, a57 = s->a57, b57 = 1.0f - a57;

	if (s->reset_req) rds_reset_internal(s);
	z = s->z19;

	for (i = 0; i < n; i++)
	{
		float x = mpx[i];
		struct cplx t, c, r;

		/* advance the 19 kHz phasor and mix the pilot down */
		t.re = z.re * w.re - z.im * w.im;
		t.im = z.re * w.im + z.im * w.re;
		z = t;
		t.re = x * z.re;
		t.im = -x * z.im;
		for (k = 0; k < 3; k++)
		{
			s->y19[k].re += b19 * (t.re - s->y19[k].re);
			s->y19[k].im += b19 * (t.im - s->y19[k].im);
			t = s->y19[k];
		}
		/* pilot phase = phasor phase + baseband phase; cube for 57 kHz */
		c.re = z.re * t.re - z.im * t.im;
		c.im = z.re * t.im + z.im * t.re;
		t.re = c.re * c.re - c.im * c.im;
		t.im = 2 * c.re * c.im;
		r.re = t.re * c.re - t.im * c.im;		/* c^3 */
		r.im = t.re * c.im + t.im * c.re;
		/* mix RDS down with conj(c^3) and low-pass */
		t.re = x * r.re;
		t.im = -x * r.im;
		for (k = 0; k < 3; k++)
		{
			s->y57[k].re += b57 * (t.re - s->y57[k].re);
			s->y57[k].im += b57 * (t.im - s->y57[k].im);
			t = s->y57[k];
		}

		if (++s->dec_cnt < s->dec) continue;
		s->dec_cnt = 0;

		/* phase estimate from the second moment, updated in blocks */
		s->q_re += (double) (t.re * t.re - t.im * t.im);
		s->q_im += (double) (2 * t.re * t.im);
		if (++s->ph_cnt >= RDS_PH_BLOCK)
		{
			double th = 0.5 * atan2(s->q_im, s->q_re);
			s->cth = (float) cos(th);
			s->sth = (float) sin(th);
			s->q_re *= 0.5; s->q_im *= 0.5;
			s->ph_cnt = 0;
		}
		symbol_sample(s, t.re * s->cth + t.im * s->sth);
	}

	/* keep the phasor on the unit circle */
	{
		float mag = sqrtf(z.re * z.re + z.im * z.im);
		if (mag > 0) { z.re /= mag; z.im /= mag; }
	}
	s->z19 = z;
}

void rds_get(struct rds_state *s, struct rds_info *out)
{
	pthread_mutex_lock(&s->m);
	*out = s->info;
	pthread_mutex_unlock(&s->m);
}
