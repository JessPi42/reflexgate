#pragma once
#include <sys/iofunc.h>
typedef struct dispatch dispatch_t;
typedef struct dispatch_context dispatch_context_t;
typedef struct { dispatch_t* dpp; int chid; int mntid; int zero[2]; } name_attach_t;
dispatch_t *dispatch_create(void); dispatch_t *dispatch_create_channel(int, unsigned);
dispatch_context_t *dispatch_context_alloc(dispatch_t*); dispatch_context_t *dispatch_block(dispatch_context_t*);
int dispatch_handler(dispatch_context_t*);
name_attach_t *name_attach(dispatch_t*, const char*, unsigned); int name_detach(name_attach_t*, unsigned);
int name_open(const char*, int); int name_close(int);
