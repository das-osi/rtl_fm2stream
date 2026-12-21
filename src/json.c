#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <math.h>
#include "json.h"

static void grow(struct jbuf *j, size_t more)
{
	if (j->len + more + 1 > j->cap)
	{
		j->cap = (j->cap + more + 1) * 2;
		j->p = realloc(j->p, j->cap);
	}
}

void jb_init(struct jbuf *j) { memset(j, 0, sizeof(*j)); grow(j, 1024); j->p[0] = 0; }
void jb_free(struct jbuf *j) { free(j->p); memset(j, 0, sizeof(*j)); }

void jb_raw(struct jbuf *j, const char *s)
{
	size_t n = strlen(s);
	grow(j, n);
	memcpy(j->p + j->len, s, n + 1);
	j->len += n;
}

static void comma(struct jbuf *j) { if (j->need_comma) jb_raw(j, ","); j->need_comma = 1; }

void jb_obj_begin(struct jbuf *j) { comma(j); jb_raw(j, "{"); j->need_comma = 0; }
void jb_obj_end(struct jbuf *j) { jb_raw(j, "}"); j->need_comma = 1; }
void jb_arr_begin(struct jbuf *j) { comma(j); jb_raw(j, "["); j->need_comma = 0; }
void jb_arr_end(struct jbuf *j) { jb_raw(j, "]"); j->need_comma = 1; }

void jb_str(struct jbuf *j, const char *s)
{
	comma(j);
	jb_raw(j, "\"");
	for (; *s; s++)
	{
		char esc[8];
		unsigned char c = (unsigned char) *s;
		if (c == '"' || c == '\\') { esc[0] = '\\'; esc[1] = (char) c; esc[2] = 0; }
		else if (c < 0x20) { snprintf(esc, sizeof(esc), "\\u%04x", c); }
		else { esc[0] = (char) c; esc[1] = 0; }
		jb_raw(j, esc);
	}
	jb_raw(j, "\"");
}

void jb_key(struct jbuf *j, const char *key) { jb_str(j, key); jb_raw(j, ":"); j->need_comma = 0; }

void jb_num(struct jbuf *j, double v)
{
	char tmp[32];
	comma(j);
	if (isfinite(v)) snprintf(tmp, sizeof(tmp), "%.3f", v); else snprintf(tmp, sizeof(tmp), "null");
	jb_raw(j, tmp);
}

void jb_int(struct jbuf *j, long long v) { char tmp[32]; comma(j); snprintf(tmp, sizeof(tmp), "%lld", v); jb_raw(j, tmp); }
void jb_bool(struct jbuf *j, int v) { comma(j); jb_raw(j, v ? "true" : "false"); }
