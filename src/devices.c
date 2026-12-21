#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <pthread.h>
#include <time.h>
#include "devices.h"
#include "log.h"

static struct device devs[MAX_DEVICES];
static int ndevs;
static int max_sticks;
static const char *selection;
static pthread_mutex_t devs_m = PTHREAD_MUTEX_INITIALIZER;
static unsigned released;			/* counts device_release(): someone waiting for a stick may try again */

static double mono_now(void) { struct timespec t; clock_gettime(CLOCK_MONOTONIC, &t); return t.tv_sec + t.tv_nsec * 1e-9; }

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

/* (re)enumerate the sticks: new ones are added, missing ones marked absent, indices refreshed; devs_m held */
static void enumerate_sticks(void)
{
	int n = source_rtlsdr_count(), i, k, same;
	for (k = 0; k < ndevs; k++) if (!devs[k].is_file) devs[k].present = 0;
	for (i = 0; i < n; i++)
	{
		char serial[256] = "";
		if (source_rtlsdr_serial(i, serial, sizeof(serial))) serial[0] = 0;
		serial[sizeof(devs[0].serial) - 1] = 0;		/* as long as it is kept, so that it matches itself next time */
		/* no serial: librtlsdr gives an empty one when it cannot read the stick's strings, as for a stick in
		   the middle of a USB reset; if a stick with a serial was at this index, it is that one (else such
		   a moment added a second entry "rtlsdr:1:" for it, which then stayed in the list) */
		if (!serial[0])
			for (k = 0; k < ndevs; k++)
				if (!devs[k].is_file && devs[k].index == i && devs[k].serial[0]) { snprintf(serial, sizeof(serial), "%s", devs[k].serial); break; }
		if (!stick_selected(selection, i, serial)) continue;
		/* its entry: by the serial, and since sticks may share one (many come with 00000001), one that no
		   stick has been found for in this look, if possible the one that was at this index */
		for (k = 0, same = ndevs; k < ndevs; k++)
		{
			if (devs[k].is_file || devs[k].present || strcmp(devs[k].serial, serial)) continue;
			if (devs[k].index == i) { same = k; break; }
			if (same == ndevs) same = k;
		}
		k = same;
		if (k == ndevs)
		{
			if (ndevs >= MAX_DEVICES) break;
			memset(&devs[k], 0, sizeof(devs[k]));
			snprintf(devs[k].serial, sizeof(devs[k].serial), "%.63s", serial);
			ndevs++;
		}
		devs[k].present = 1;
		devs[k].index = i;
		if (!devs[k].in_use) snprintf(devs[k].name, sizeof(devs[k].name), "rtlsdr:%d:%.63s", i, serial);
	}
}
#endif

int devices_init(const char **file_sources, int n_files, int max_sticks_arg, const char *stick_list)
{
	int i, band = 0;
	ndevs = 0;
	max_sticks = max_sticks_arg;
	selection = stick_list;
	for (i = 0; i < n_files; i++) if (strchr(file_sources[i], '@')) band++;
	if (band)
	{
		/* a band of recordings, each at its frequency: receivers that tune between them (AF tests) */
		int n = max_sticks > 0 ? max_sticks : n_files;
		for (i = 0; i < n_files; i++)
		{
			char path[512], *at;
			snprintf(path, sizeof(path), "%s", file_sources[i]);
			at = strrchr(path, '@');
			if (!at || atof(at + 1) < 64 || atof(at + 1) > 108) { LOGE("--file %s: in a band every file needs @MHZ", file_sources[i]); return 0; }
			*at = 0;
			if (source_file_band_add(path, (uint32_t) (atof(at + 1) * 1000 + 0.5) * 1000u)) return 0;
		}
		for (i = 0; i < n && ndevs < MAX_DEVICES; i++)
			if (source_file_band_open(&devs[ndevs].src, i) == 0)
			{
				devs[ndevs].present = devs[ndevs].is_file = 1;
				memcpy(devs[ndevs].name, devs[ndevs].src.name, sizeof(devs[ndevs].name));
				ndevs++;
			}
		LOGI("band of %d recording(s), %d receiver(s)", n_files, ndevs);
		return ndevs;
	}
	if (n_files > 0)
	{
		for (i = 0; i < n_files && ndevs < MAX_DEVICES; i++)
			if (source_file_open(&devs[ndevs].src, file_sources[i]) == 0)
			{
				devs[ndevs].present = devs[ndevs].is_file = 1;
				memcpy(devs[ndevs].name, devs[ndevs].src.name, sizeof(devs[ndevs].name));
				ndevs++;
			}
		LOGI("%d replay source(s)", ndevs);
	}
#ifdef WITH_RTLSDR
	else
	{
		enumerate_sticks();
		for (i = 0; i < ndevs; i++) LOGI("found %s", devs[i].name);
		if (ndevs == 0) LOGE("no RTL-SDR stick found%s", stick_list ? " matching -d" : "");
		else if (max_sticks > 0 && max_sticks < ndevs)
			LOGI("%d stick(s), at most %d in use at a time; each is opened when a station needs it and closed again afterwards", ndevs, max_sticks);
		else LOGI("%d stick(s); each is opened when a station needs it and closed again afterwards", ndevs);
	}
#endif
	return ndevs;
}

/* quiet: log at debug level only; af: an AF check, which leaves a stick that stayed silent alone */
static struct device *acquire(int quiet, int af)
{
	struct device *d = NULL;
	int i;
	pthread_mutex_lock(&devs_m);
	for (i = 0; i < ndevs && !d; i++)
		if (devs[i].is_file && !devs[i].in_use) { devs[i].in_use = 1; d = &devs[i]; }
#ifdef WITH_RTLSDR
	if (!d)
	{
		int in_use = 0, busy = 0, present = 0;
		enumerate_sticks();
		for (i = 0; i < ndevs; i++) if (!devs[i].is_file) { present += devs[i].present; in_use += devs[i].in_use; }
		if (max_sticks <= 0 || in_use < max_sticks)
		{
			for (i = 0; i < ndevs && !d; i++)
			{
				if (devs[i].is_file || !devs[i].present || devs[i].in_use) continue;
				if (af && devs[i].avoid_until > mono_now()) continue;		/* an AF check: not the stick that stayed silent */
				if (source_rtlsdr_open(&devs[i].src, devs[i].index, devs[i].serial) == 0)
				{
					devs[i].in_use = 1;
					memcpy(devs[i].name, devs[i].src.name, sizeof(devs[i].name));
					d = &devs[i];
				}
				else
				{
					if (quiet) LOGD("%s is busy (another program?)", devs[i].name);
					else LOGI("%s is busy (another program?)", devs[i].name);
					busy++;
				}
			}
		}
		if (!d && quiet) LOGD("no free stick: %d present, %d in use here, %d busy elsewhere%s", present, in_use, busy,
				max_sticks > 0 && in_use >= max_sticks ? ", --max-sticks reached" : "");
		else if (!d) LOGI("no free stick: %d present, %d in use here, %d busy elsewhere%s", present, in_use, busy,
				max_sticks > 0 && in_use >= max_sticks ? ", --max-sticks reached" : "");
	}
#endif
	pthread_mutex_unlock(&devs_m);
	return d;
}

void device_avoid(struct device *d, double seconds)
{
	pthread_mutex_lock(&devs_m);
	d->avoid_until = mono_now() + seconds;
	pthread_mutex_unlock(&devs_m);
}

struct device *device_acquire(void) { return acquire(0, 0); }
struct device *device_acquire_again(void) { return acquire(1, 0); }
struct device *device_try_acquire(void) { return acquire(1, 1); }

void device_release(struct device *d)
{
	pthread_mutex_lock(&devs_m);
	if (!d->is_file && d->src.ops)
	{
		d->src.ops->close(&d->src);
		memset(&d->src, 0, sizeof(d->src));
		snprintf(d->name, sizeof(d->name), "rtlsdr:%d:%.63s", d->index, d->serial);
		LOGI("%s closed", d->name);
	}
	d->in_use = 0;
	d->rx = NULL;
	__atomic_add_fetch(&released, 1, __ATOMIC_RELAXED);
	pthread_mutex_unlock(&devs_m);
}

unsigned devices_released(void) { return __atomic_load_n(&released, __ATOMIC_RELAXED); }

int devices_count(void) { return ndevs; }
struct device *devices_get(int i) { return (i >= 0 && i < ndevs) ? &devs[i] : NULL; }

void devices_close(void)
{
	int i;
	for (i = 0; i < ndevs; i++)
		if (devs[i].src.ops) devs[i].src.ops->close(&devs[i].src);
	ndevs = 0;
}
