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

struct device
{
	struct source src;			/* valid while open (src.ops != NULL) */
	int present;				/* enumerated at the last look */
	int in_use;					/* held by a station */
	int is_file;
	int index;					/* librtlsdr index at the last enumeration */
	char serial[64];
	char name[96];				/* "rtlsdr:0:12345678", also while closed */
};

/* files replace sticks when given; stick_list = NULL for all sticks, or a comma separated list of indices/serials */
int devices_init(const char **file_sources, int n_files, int max_sticks, const char *stick_list);
struct device *device_acquire(void);		/* opens a free stick; NULL when none is free */
void device_release(struct device *d);		/* closes it */
int devices_count(void);
struct device *devices_get(int i);
void devices_close(void);
#endif
