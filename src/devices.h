/*
 * Registry of receivers: RTL-SDR sticks, or replay files when given.
 *
 * Sticks are only enumerated at start-up and opened when a station needs
 * one; a stick is closed again as soon as its station stops, so other
 * programs can use whatever rtl_fm2stream is not using at the moment. A
 * request for a new station tries the sticks that are not held here, and is
 * refused when none can be opened (all busy here or elsewhere).
 */
#ifndef DEVICES_H
#define DEVICES_H
#include "source.h"

#define MAX_DEVICES 8

struct rx;

struct device
{
	struct source src;			/* valid while open (src.ops != NULL) */
	struct rx *rx;				/* the receiver chain its samples go to (set under that station's lock), NULL = none */
	int present;				/* enumerated at the last look */
	int in_use;					/* held by a station */
	int is_file;
	int index;					/* librtlsdr index at the last enumeration */
	char serial[64];
	char name[96];				/* "rtlsdr:0:12345678", also while closed */
	double avoid_until;			/* AF checks leave it alone until then (it stayed silent even after a USB reset) */
};

/*
 * Files replace sticks when given; stick_list = NULL for all sticks, or a comma separated list of
 * indices/serials. Files given as PATH@MHZ form a band instead: max_sticks receivers (default: one
 * per file) that can each tune to any of them.
 */
int devices_init(const char **file_sources, int n_files, int max_sticks, const char *stick_list);
struct device *device_acquire(void);		/* opens a free stick; NULL when none is free */
struct device *device_acquire_again(void);	/* the same, logging only at debug level (a waiting request trying again) */
struct device *device_try_acquire(void);	/* the same, logging only at debug level (AF checks look every few seconds) */
void device_release(struct device *d);		/* closes it */
void device_avoid(struct device *d, double seconds);	/* not for AF checks for a while (stations still try it) */
unsigned devices_released(void);			/* how many times a stick has been given back so far */
int devices_count(void);
struct device *devices_get(int i);
void devices_close(void);
#endif
