/*
 * Band scan on a free receiver (or a seek: from a station to the next one up or down): the power of every 100 kHz channel between
 * two frequencies from a few 1.5 MHz captures (about 4 s for the whole FM
 * band), the channels that stand out as stations, and optionally each
 * station tuned for a moment to read its pilot, noise and RDS (2..3 s per
 * station).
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
	int identify;				/* tune every found station for its RDS/pilot/noise */
	int gain_tenth_db;			/* tuner gain for the level measurement */
	struct station_config cfg;	/* for the identification stations */
	int seek_dir;				/* seek instead of a scan: +1 up, -1 down, from start_hz to the next station */
	uint32_t start_hz;
};

int scan_start(const struct scan_params *p);		/* 0 started, -1 already running, -2 no free receiver */
int scan_running(void);								/* 0 = idle, 1 = a band scan runs, 2 = a seek runs (until its result has been taken) */
char *scan_take_result(void);						/* malloc'd JSON once finished, else NULL; the caller frees it */
char *scan_last(void);								/* malloc'd copy of the last finished scan's JSON, NULL = none yet */
struct jbuf;
void scan_progress_json(struct jbuf *j);			/* {running, phase, done, total, mhz, ...} for the status */
#endif
