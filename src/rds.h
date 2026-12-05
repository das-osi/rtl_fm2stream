/*
 * RDS (Radio Data System) decoder working on the demodulated FM multiplex.
 *
 * Feed it the MPX samples as they come out of the FM demodulator (float,
 * rate_out Hz). It locks the 57 kHz subcarrier to the 19 kHz pilot, recovers
 * the 1187.5 baud biphase symbols, synchronises to the 26-bit blocks and
 * decodes PI, PTY, TP/TA, the programme service name (groups 0A/0B) and
 * RadioText (groups 2A/2B).
 *
 * rds_process() is meant to be called from the demodulator thread; rds_get()
 * may be called from any thread.
 */
#ifndef RDS_H
#define RDS_H

#include <stdint.h>

#define RDS_PS_LEN		8
#define RDS_RT_LEN		64
#define RDS_MAX_AF		25

struct rds_info
{
	int synced;					/* block synchronisation achieved */
	uint16_t pi;				/* programme identification, 0 = unknown */
	int pty;					/* programme type 0..31, -1 = unknown */
	int tp, ta, ms;				/* traffic programme / announcement, music/speech; -1 = unknown */
	char ps[RDS_PS_LEN * 3 + 1];	/* programme service name, UTF-8, "" = unknown */
	char rt[RDS_RT_LEN * 3 + 1];	/* RadioText, UTF-8, "" = unknown */
	unsigned groups;			/* groups with all four blocks valid */
	unsigned blocks_ok, blocks_bad;
	unsigned blocks_corrected;	/* repaired by flipping the least sure symbols */
	unsigned seq;				/* incremented whenever ps or rt change */
	/* extras */
	unsigned group_count[16][2];	/* [type][version A=0/B=1] */
	int ecc;					/* extended country code, -1 = unknown */
	char ptyn[RDS_PS_LEN * 3 + 1];	/* programme type name (group 10A), UTF-8 */
	int af_count;				/* alternative frequencies (group 0A), kHz; 0 = none known */
	int af_khz[RDS_MAX_AF];
	int af_seen[RDS_MAX_AF];	/* how often each was received: one bad block can invent an AF */
	int af_total;				/* number announced by the station, 0 = unknown */
	int ct_valid;				/* clock time (group 4A) received */
	int ct_year, ct_month, ct_day, ct_hour, ct_min, ct_offset_min;	/* as transmitted: local time and its UTC offset */
	double ct_received_at;		/* CLOCK_MONOTONIC seconds when the last CT came in */
};

struct rds_state;

struct rds_state *rds_create(int mpx_rate);
void rds_destroy(struct rds_state *s);
void rds_reset(struct rds_state *s);					/* e.g. after retuning */
void rds_process(struct rds_state *s, const float *mpx, int n);
void rds_get(struct rds_state *s, struct rds_info *out);
const char *rds_pty_name(int pty);
/* country from the PI code's first nibble and the ECC (IEC 62106 annex D, Europe), "" if unknown */
const char *rds_country(uint16_t pi, int ecc);

#endif
