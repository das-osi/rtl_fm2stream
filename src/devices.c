#include <stdlib.h>
#include <string.h>
#include <pthread.h>
#include "devices.h"
#include "log.h"

static struct device devs[MAX_DEVICES];
static int ndevs;
static pthread_mutex_t devs_m = PTHREAD_MUTEX_INITIALIZER;

#ifdef WITH_RTLSDR
/* is stick 'index' (with this serial) in the comma separated selection list? */
static int stick_selected(const char *list, int index, const char *serial)
{
	const char *p = list;
	if (!list || !*list) return 1;
	while (*p)
	{
		const char *end = strchr(p, ',');
		size_t len = end ? (size_t) (end - p) : strlen(p);
		char item[64];
		if (len >= sizeof(item)) len = sizeof(item) - 1;
		memcpy(item, p, len); item[len] = 0;
		if ((serial && *serial && !strcmp(item, serial)) || (item[0] >= '0' && item[0] <= '9' && atoi(item) == index && strlen(item) < 3)) return 1;
		if (!end) break;
		p = end + 1;
	}
	return 0;
}
#endif

int devices_init(const char **file_sources, int n_files, int max_sticks, const char *stick_list)
{
	int i;
	ndevs = 0;
	if (n_files > 0)
	{
		for (i = 0; i < n_files && ndevs < MAX_DEVICES; i++)
			if (source_file_open(&devs[ndevs].src, file_sources[i]) == 0) devs[ndevs++].present = 1;
	}
#ifdef WITH_RTLSDR
	else
	{
		int n = source_rtlsdr_count(), opened = 0;
		for (i = 0; i < n && ndevs < MAX_DEVICES && (max_sticks <= 0 || opened < max_sticks); i++)
		{
			char serial[256] = "";
			source_rtlsdr_serial(i, serial, sizeof(serial));
			if (!stick_selected(stick_list, i, serial)) { LOGI("rtlsdr:%d:%s not selected, left alone", i, serial); continue; }
			if (source_rtlsdr_open(&devs[ndevs].src, i) == 0) { devs[ndevs++].present = 1; opened++; }
		}
	}
#endif
	LOGI("%d source(s) available", ndevs);
	return ndevs;
}

struct device *device_acquire(void)
{
	struct device *d = NULL;
	int i;
	pthread_mutex_lock(&devs_m);
	for (i = 0; i < ndevs; i++)
		if (devs[i].present && !devs[i].in_use) { devs[i].in_use = 1; d = &devs[i]; break; }
	pthread_mutex_unlock(&devs_m);
	return d;
}

void device_release(struct device *d)
{
	pthread_mutex_lock(&devs_m);
	d->in_use = 0;
	pthread_mutex_unlock(&devs_m);
}

int devices_count(void) { return ndevs; }
struct device *devices_get(int i) { return (i >= 0 && i < ndevs) ? &devs[i] : NULL; }

void devices_close(void)
{
	int i;
	for (i = 0; i < ndevs; i++)
		if (devs[i].present && devs[i].src.ops) devs[i].src.ops->close(&devs[i].src);
	ndevs = 0;
}
