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
	unsigned seq;				/* incremented whenever ps or rt change */
};

struct rds_state;

struct rds_state *rds_create(int mpx_rate);
void rds_destroy(struct rds_state *s);
void rds_reset(struct rds_state *s);					/* e.g. after retuning */
void rds_process(struct rds_state *s, const float *mpx, int n);
void rds_get(struct rds_state *s, struct rds_info *out);
const char *rds_pty_name(int pty);

#endif
