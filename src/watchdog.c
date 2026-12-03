#include <stdio.h>
#include <stdlib.h>
#include <stddef.h>
#include <string.h>
#include <time.h>
#include <unistd.h>
#include <sys/socket.h>
#include <sys/un.h>
#include "watchdog.h"
#include "log.h"

static int fd = -1;
static struct sockaddr_un addr;
static socklen_t addr_len;
static double interval_s, last_kick;

static double mono_s(void) { struct timespec t; clock_gettime(CLOCK_MONOTONIC, &t); return t.tv_sec + t.tv_nsec * 1e-9; }

static void notify(const char *msg)
{
	if (fd < 0) return;
	if (sendto(fd, msg, strlen(msg), MSG_NOSIGNAL, (struct sockaddr *) &addr, addr_len) < 0) LOGD("sd_notify %s failed", msg);
}

void watchdog_init(void)
{
	const char *path = getenv("NOTIFY_SOCKET"), *usec = getenv("WATCHDOG_USEC");
	size_t n;
	if (!path || !path[0] || (n = strlen(path)) >= sizeof(addr.sun_path)) return;
	fd = socket(AF_UNIX, SOCK_DGRAM | SOCK_CLOEXEC, 0);
	if (fd < 0) return;
	memset(&addr, 0, sizeof(addr));
	addr.sun_family = AF_UNIX;
	memcpy(addr.sun_path, path, n);
	if (path[0] == '@') addr.sun_path[0] = 0;		/* abstract socket */
	addr_len = (socklen_t) (offsetof(struct sockaddr_un, sun_path) + n);
	notify("READY=1");
	if (usec && atof(usec) > 0)
	{
		interval_s = atof(usec) / 1e6;
		LOGI("systemd watchdog: heartbeat every %.0f s or the service is restarted", interval_s);
		watchdog_kick();
	}
}

int watchdog_enabled(void) { return fd >= 0 && interval_s > 0; }

void watchdog_kick(void)
{
	double now;
	if (!watchdog_enabled()) return;
	now = mono_s();
	if (now - last_kick < interval_s / 3) return;
	last_kick = now;
	notify("WATCHDOG=1");
}
