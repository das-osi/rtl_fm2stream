/* registry of sticks (or replay files); a station holds one while it exists */
#ifndef DEVICES_H
#define DEVICES_H
#include "source.h"

#define MAX_DEVICES 8

struct device
{
	struct source src;
	int present;
	int in_use;
};

/* files replace sticks when given; stick_list = NULL for all sticks, or a comma separated list of indices/serials */
int devices_init(const char **file_sources, int n_files, int max_sticks, const char *stick_list);
struct device *device_acquire(void);		/* NULL when none is free */
void device_release(struct device *d);
int devices_count(void);
struct device *devices_get(int i);
void devices_close(void);
#endif
