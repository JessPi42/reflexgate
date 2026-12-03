#pragma once
#include <sys/types.h>
#include <sys/stat.h>
#include <sys/iomsg.h>
#include <sys/neutrino.h>
typedef struct { int x; } iofunc_attr_t;
typedef struct { int x; } iofunc_ocb_t;
#define RESMGR_OCB_T iofunc_ocb_t
#define S_IFNAM 0x5000
typedef struct resmgr_context resmgr_context_t;
typedef struct { int (*devctl)(resmgr_context_t*, io_devctl_t*, RESMGR_OCB_T*); } resmgr_io_funcs_t;
typedef struct { int x; } resmgr_connect_funcs_t;
void iofunc_func_init(unsigned, resmgr_connect_funcs_t*, unsigned, resmgr_io_funcs_t*);
void iofunc_attr_init(iofunc_attr_t*, mode_t, iofunc_attr_t*, void*);
int iofunc_devctl_default(resmgr_context_t*, io_devctl_t*, iofunc_ocb_t*);
