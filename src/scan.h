/*
 * Band scan on a free receiver (or a seek: from a station to the next one up or down): the power of every 100 kHz channel between
 * two frequencies from a few 1.5 MHz captures (some 8 s for the whole FM
 * band). Stations are the channels that stand out by their level, and those
 * with a stereo pilot of their own: weak ones, or beside a stronger one.
 * Optionally all stations of a capture are then received side by side for
 * up to 6 s, for their noise reading and RDS (1..2 min for the band).
 *
 * scan_start() runs the scan on its own thread and returns at once; the
 * HTTP thread collects the JSON result with scan_take_result() after being
 * woken with http_wake().
 */
#ifndef SCAN_H
#define SCAN_H
#include <stdint.h>
#include "station.h"

struct scan_params
{
	uint32_t from_hz, to_hz;	/* channel raster: 100 kHz steps from from_hz */
	int identify;				/* receive every found station for its RDS/pilot/noise */
	int gain_tenth_db;			/* tuner gain for the level measurement */
	int seek_dir;				/* seek instead of a scan: +1 up, -1 down, from start_hz to the next station */
	uint32_t start_hz;
	int cancel;					/* a stronger neighbour 100 kHz away would be taken out (the server's setting) */
};

int scan_start(const struct scan_params *p);		/* 0 started, -1 already running, -2 no free receiver */
int scan_running(void);								/* 0 = idle, 1 = a band scan runs, 2 = a seek runs (until its result has been taken) */
char *scan_take_result(void);						/* malloc'd JSON once finished, else NULL; the caller frees it */
char *scan_last(void);								/* malloc'd copy of the last finished scan's JSON, NULL = none yet */
struct jbuf;
void scan_progress_json(struct jbuf *j);			/* {running, phase, done, total, mhz, ...} for the status */
#endif
