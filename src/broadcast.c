#include <stdlib.h>
#include <string.h>
#include <stdio.h>
#include <errno.h>
#include <unistd.h>
#include <sys/socket.h>
#include "broadcast.h"
#include "log.h"

#if EAGAIN == EWOULDBLOCK
#define WOULD_BLOCK(e)	((e) == EAGAIN)
#else
#define WOULD_BLOCK(e)	((e) == EAGAIN || (e) == EWOULDBLOCK)
#endif

struct sbuf *sbuf_new(const void *data, size_t len)
{
	struct sbuf *b = malloc(sizeof(*b) + len);
	if (!b) return NULL;
	b->refs = 1;
	b->len = len;
	if (data) memcpy(b->data, data, len);
	return b;
}

void sbuf_ref(struct sbuf *b) { __atomic_add_fetch(&b->refs, 1, __ATOMIC_SEQ_CST); }
void sbuf_unref(struct sbuf *b) { if (__atomic_sub_fetch(&b->refs, 1, __ATOMIC_SEQ_CST) == 0) free(b); }

struct client *client_new(int fd, const char *peer)
{
	struct client *c = calloc(1, sizeof(*c));
	if (!c) return NULL;
	c->fd = fd;
	c->state = CL_REQUEST;
	pthread_mutex_init(&c->qm, NULL);
	snprintf(c->peer, sizeof(c->peer), "%s", peer);
	c->connected_at = now_s();
	return c;
}

void client_free(struct client *c)
{
	struct qentry *q = c->qhead;
	while (q)
	{
		struct qentry *n = q->next;
		sbuf_unref(q->buf);
		free(q);
		q = n;
	}
	pthread_mutex_destroy(&c->qm);
	if (c->fd >= 0) close(c->fd);
	free(c);
}

static int enqueue_locked(struct client *c, struct sbuf *b, size_t off, size_t len)
{
	struct qentry *q;
	if (c->queued + len > CLIENT_MAX_QUEUE) { c->overflow = 1; return -1; }
	q = malloc(sizeof(*q));
	if (!q) return -1;
	sbuf_ref(b);
	q->buf = b;
	q->off = off;
	q->len = len;
	q->next = NULL;
	if (c->qtail) c->qtail->next = q; else c->qhead = q;
	c->qtail = q;
	c->queued += len;
	return 0;
}

int client_enqueue(struct client *c, struct sbuf *b, size_t off, size_t len)
{
	int r;
	pthread_mutex_lock(&c->qm);
	r = enqueue_locked(c, b, off, len);
	pthread_mutex_unlock(&c->qm);
	return r;
}

int client_enqueue_bytes(struct client *c, const void *data, size_t len)
{
	struct sbuf *b = sbuf_new(data, len);
	int r;
	if (!b) return -1;
	r = client_enqueue(c, b, 0, len);
	sbuf_unref(b);
	return r;
}

/* ICY metadata block: length byte, then "StreamTitle='...';" padded to a multiple of 16, or a single 0 */
static struct sbuf *icy_meta_block(struct client *c, const char *title)
{
	char meta[1 + 16 * 255];
	size_t len, padded;
	double now = now_s();
	struct sbuf *b;

	if (!strcmp(title, c->icy_title) || (c->icy_title[0] && now - c->icy_time < ICY_TITLE_MIN_S))
	{
		meta[0] = 0;
		return sbuf_new(meta, 1);
	}
	len = (size_t) snprintf(meta + 1, sizeof(meta) - 1, "StreamTitle='%s';", title);
	if (len > sizeof(meta) - 1) len = sizeof(meta) - 1;
	padded = (len + 15) & ~(size_t) 15;
	memset(meta + 1 + len, 0, padded - len);
	meta[0] = (char) (padded / 16);
	snprintf(c->icy_title, sizeof(c->icy_title), "%s", title);
	c->icy_time = now;
	b = sbuf_new(meta, 1 + padded);
	return b;
}

int client_enqueue_stream(struct client *c, struct sbuf *b, const char *title)
{
	size_t off = 0, len = b->len;
	int r = 0;

	pthread_mutex_lock(&c->qm);
	if (!c->wants_icy)
	{
		r = enqueue_locked(c, b, 0, len);
	}
	else
	{
		while (len > 0 && r == 0)
		{
			size_t space = ICY_METAINT - c->icy_count;
			size_t n = len < space ? len : space;
			r = enqueue_locked(c, b, off, n);
			off += n;
			len -= n;
			c->icy_count += (uint32_t) n;
			if (r == 0 && c->icy_count >= ICY_METAINT)
			{
				struct sbuf *m = icy_meta_block(c, title);
				if (m) { r = enqueue_locked(c, m, 0, m->len); sbuf_unref(m); }
				c->icy_count = 0;
			}
		}
	}
	pthread_mutex_unlock(&c->qm);
	return r;
}

int client_flush(struct client *c)
{
	int result = 0;
	pthread_mutex_lock(&c->qm);
	while (c->qhead)
	{
		struct qentry *q = c->qhead;
		ssize_t n = send(c->fd, q->buf->data + q->off, q->len, MSG_NOSIGNAL | MSG_DONTWAIT);
		if (n < 0)
		{
			if (WOULD_BLOCK(errno)) { result = 1; break; }
			if (errno == EINTR) continue;
			result = -1;
			break;
		}
		c->sent_bytes += (uint64_t) n;
		if (n > 0) c->active_at = now_s();
		c->queued -= (size_t) n;
		q->off += (size_t) n;
		q->len -= (size_t) n;
		if (q->len == 0)
		{
			c->qhead = q->next;
			if (!c->qhead) c->qtail = NULL;
			sbuf_unref(q->buf);
			free(q);
		}
	}
	pthread_mutex_unlock(&c->qm);
	return result;
}
