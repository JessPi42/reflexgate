#pragma once
#include <sys/dispatch.h>
typedef struct { unsigned flags; unsigned nparts_max; unsigned msg_max_size; } resmgr_attr_t;
enum _file_type { _FTYPE_ANY = 0 };
#define _RESMGR_CONNECT_NFUNCS 8
#define _RESMGR_IO_NFUNCS 30
#define _RESMGR_DEFAULT (-1)
int _resmgr_ptr(resmgr_context_t*, void*, size_t);
#define _RESMGR_PTR(c,p,n) _resmgr_ptr((c),(p),(n))
int resmgr_attach(dispatch_t*, resmgr_attr_t*, const char*, enum _file_type, unsigned, const resmgr_connect_funcs_t*, const resmgr_io_funcs_t*, iofunc_attr_t*);
