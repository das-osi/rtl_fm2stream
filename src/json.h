/* minimal JSON writer */
#ifndef JSON_H
#define JSON_H
#include <stddef.h>
struct jbuf { char *p; size_t len, cap; int need_comma; };
void jb_init(struct jbuf *j);
void jb_free(struct jbuf *j);
void jb_raw(struct jbuf *j, const char *s);
void jb_obj_begin(struct jbuf *j);
void jb_obj_end(struct jbuf *j);
void jb_arr_begin(struct jbuf *j);
void jb_arr_end(struct jbuf *j);
void jb_key(struct jbuf *j, const char *key);
void jb_str(struct jbuf *j, const char *s);
void jb_num(struct jbuf *j, double v);
void jb_int(struct jbuf *j, long long v);
void jb_bool(struct jbuf *j, int v);
#endif
