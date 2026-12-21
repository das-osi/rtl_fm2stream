/*
 * Clients and their send queues. A station pushes encoded bytes; every client
 * attached to it gets a reference to the same buffer (no copies), optionally
 * with ICY metadata blocks interleaved. The HTTP thread drains the queues.
 */
#ifndef BROADCAST_H
#define BROADCAST_H
#include <stdint.h>
#include <stddef.h>
#include <pthread.h>

#define ICY_METAINT			16384
#define ICY_TITLE_MIN_S		2.0
#define CLIENT_MAX_QUEUE	(512 * 1024)	/* bytes; a client further behind is dropped */

struct sbuf
{
	int refs;
	size_t len;
	uint8_t data[];
};
struct sbuf *sbuf_new(const void *data, size_t len);
void sbuf_ref(struct sbuf *b);
void sbuf_unref(struct sbuf *b);

struct qentry
{
	struct sbuf *buf;
	size_t off, len;
	struct qentry *next;
};

struct station;

struct client
{
	int fd;
	int state;						/* CL_REQUEST, CL_STREAM, CL_RESPONSE, CL_WAIT (scan), CL_WAIT_RX (receiver) */
	char req[8192];
	size_t req_len;
	struct station *station;
	int wants_icy;
	uint32_t icy_count;
	char icy_title[400];
	double icy_time;
	int synced;						/* streaming: has received a frame start */
	pthread_mutex_t qm;
	struct qentry *qhead, *qtail;
	size_t queued;
	int overflow;
	int close_after_flush;
	int waiting_scan;				/* a /api/scan request waiting for the result */
	double rx_wait_until;			/* a stream request waiting for a receiver to come free: until then, else 0 */
	char rec_id[32];				/* a recording: the stream is a download, /api/record/stop?id= ends it */
	double end_at;					/* the stream ends by itself at this time, 0 = never */
	int want_out;					/* EPOLLOUT armed */
	char peer[64];
	double connected_at;
	double active_at;				/* an answer: when some of it was last taken */
	uint64_t sent_bytes;
	struct client *next;			/* station list */
	struct client *gnext;			/* global list */
	int closed;						/* closed, freed once the HTTP thread is through its current batch of events */
	struct client *dead_next;		/* the closed ones waiting for that */
};

enum { CL_REQUEST, CL_STREAM, CL_RESPONSE, CL_WAIT, CL_WAIT_RX };

struct client *client_new(int fd, const char *peer);
void client_free(struct client *c);
/* queue a slice of a shared buffer (adds a reference); returns -1 on overflow */
int client_enqueue(struct client *c, struct sbuf *b, size_t off, size_t len);
int client_enqueue_bytes(struct client *c, const void *data, size_t len);
/* queue audio bytes, inserting ICY metadata when the client asked for it */
int client_enqueue_stream(struct client *c, struct sbuf *b, const char *title);
/* write as much as the socket takes; returns -1 when the connection is gone, 1 if data remains, 0 if drained */
int client_flush(struct client *c);
#endif
