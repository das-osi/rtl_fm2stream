/*
 * systemd's service watchdog (WatchdogSec= in the unit): the HTTP thread calls watchdog_kick()
 * on every turn of its loop while everything is alive; when the heartbeats stop, systemd kills
 * and restarts the service. Speaks the sd_notify protocol directly (a datagram to
 * $NOTIFY_SOCKET), so no libsystemd is needed; without systemd it does nothing.
 */
#ifndef WATCHDOG_H
#define WATCHDOG_H
void watchdog_init(void);		/* after start-up: READY=1, and how often systemd wants a heartbeat */
void watchdog_kick(void);		/* WATCHDOG=1, at most every third of the interval */
int watchdog_enabled(void);
#endif
