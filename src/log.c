#include <stdio.h>
#include <stdarg.h>
#include <time.h>
#include <pthread.h>
#include "log.h"

static int log_level = LOG_INFO;
static pthread_mutex_t log_m = PTHREAD_MUTEX_INITIALIZER;

void log_set_level(int level) { log_level = level; }
int log_get_level(void) { return log_level; }

double now_s(void)
{
	struct timespec ts;
	clock_gettime(CLOCK_MONOTONIC, &ts);
	return ts.tv_sec + ts.tv_nsec * 1e-9;
}

void log_msg(int level, const char *fmt, ...)
{
	static const char *tag[] = { "E", "W", "I", "D" };
	va_list ap;
	struct timespec ts;
	struct tm tm;
	char stamp[32];

	if (level > log_level) return;
	clock_gettime(CLOCK_REALTIME, &ts);
	localtime_r(&ts.tv_sec, &tm);
	strftime(stamp, sizeof(stamp), "%H:%M:%S", &tm);
	pthread_mutex_lock(&log_m);
	fprintf(stderr, "%s.%03ld %s ", stamp, ts.tv_nsec / 1000000, tag[level]);
	va_start(ap, fmt);
	vfprintf(stderr, fmt, ap);
	va_end(ap);
	fputc('\n', stderr);
	pthread_mutex_unlock(&log_m);
}
