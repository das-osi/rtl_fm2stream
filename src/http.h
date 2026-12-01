/* HTTP server: streams, status API; owns all sockets and the station registry (single thread) */
#ifndef HTTP_H
#define HTTP_H
#include "station.h"
int http_start(const char *bind_addr, int port, const struct station_config *cfg);
void http_stop(void);
void http_wake(void);
#endif
