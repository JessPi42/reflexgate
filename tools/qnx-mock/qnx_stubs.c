/* qnx_stubs.c - link-only stand-ins for the QNX 8.0 libc/libslog2 calls used
 * by ReflexGate. `make qnxcheck` links every QNX program against these on the
 * host to prove the Makefile source lists are complete (no undefined symbols
 * waiting for qcc). They are never executed. */
#include <stddef.h>
#include <stdint.h>
#include <time.h>
#include <devctl.h>
#include <sys/neutrino.h>
#include <sys/slog2.h>
#include <sys/iofunc.h>
#include <sys/dispatch.h>
#include <sys/resmgr.h>

int devctl(int fd, int d, void *p, size_t n, int *i) { (void)fd; (void)d; (void)p; (void)n; (void)i; return 0; }
int slog2_register(slog2_buffer_set_config_t *c, slog2_buffer_t *b, uint32_t f) { (void)c; (void)b; (void)f; return 0; }
int slog2c(slog2_buffer_t b, uint16_t c, uint8_t s, const char *m) { (void)b; (void)c; (void)s; (void)m; return 0; }
int slog2f(slog2_buffer_t b, uint16_t c, uint8_t s, const char *f, ...) { (void)b; (void)c; (void)s; (void)f; return 0; }
int ChannelCreate(unsigned f) { (void)f; return 1; }
int ChannelDestroy(int c) { (void)c; return 0; }
int ConnectDetach(int c) { (void)c; return 0; }
rcvid_t MsgReceive(int c, void *m, size_t n, struct _msg_info *i) { (void)c; (void)m; (void)n; (void)i; return -1; }
long MsgReply(rcvid_t r, long s, const void *m, size_t n) { (void)r; (void)s; (void)m; (void)n; return 0; }
int MsgError(rcvid_t r, int e) { (void)r; (void)e; return 0; }
long MsgSend(int c, const void *s, size_t sn, void *r, size_t rn) { (void)c; (void)s; (void)sn; (void)r; (void)rn; return -1; }
int TimerTimeout(clockid_t id, uint32_t f, const struct sigevent *e, const uint64_t *t, uint64_t *o) { (void)id; (void)f; (void)e; (void)t; (void)o; return 0; }
dispatch_t *dispatch_create(void) { return NULL; }
dispatch_t *dispatch_create_channel(int c, unsigned f) { (void)c; (void)f; return NULL; }
dispatch_context_t *dispatch_context_alloc(dispatch_t *d) { (void)d; return NULL; }
dispatch_context_t *dispatch_block(dispatch_context_t *c) { (void)c; return NULL; }
int dispatch_handler(dispatch_context_t *c) { (void)c; return 0; }
name_attach_t *name_attach(dispatch_t *d, const char *n, unsigned f) { (void)d; (void)n; (void)f; return NULL; }
int name_detach(name_attach_t *a, unsigned f) { (void)a; (void)f; return 0; }
int name_open(const char *n, int f) { (void)n; (void)f; return -1; }
int name_close(int c) { (void)c; return 0; }
void iofunc_func_init(unsigned a, resmgr_connect_funcs_t *c, unsigned b, resmgr_io_funcs_t *i) { (void)a; (void)c; (void)b; (void)i; }
void iofunc_attr_init(iofunc_attr_t *a, mode_t m, iofunc_attr_t *d, void *i) { (void)a; (void)m; (void)d; (void)i; }
int iofunc_devctl_default(resmgr_context_t *c, io_devctl_t *m, iofunc_ocb_t *o) { (void)c; (void)m; (void)o; return _RESMGR_DEFAULT; }
int _resmgr_ptr(resmgr_context_t *c, void *p, size_t n) { (void)c; (void)p; (void)n; return 0; }
int resmgr_attach(dispatch_t *d, resmgr_attr_t *a, const char *p, enum _file_type t, unsigned f,
                  const resmgr_connect_funcs_t *c, const resmgr_io_funcs_t *i, iofunc_attr_t *at)
{ (void)d; (void)a; (void)p; (void)t; (void)f; (void)c; (void)i; (void)at; return -1; }
