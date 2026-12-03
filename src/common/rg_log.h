/*
 * rg_log.h - logging: slog2 on QNX 8.0 (libslog2: slog2_register, slog2c,
 * slog2f - same calls the qnx-skeleton proved on target), stderr on the host.
 * Read on target with:  slog2info -b reflexgate_d   (or rg_policy_ai / _pd)
 */
#ifndef RG_LOG_H
#define RG_LOG_H
#include <stdio.h>
#include <string.h>

#ifdef __QNX__
#include <sys/slog2.h>
static slog2_buffer_t rg_slog;
static int            rg_slog_ok;
static int            rg_verbose;

static inline void rg_log_init(const char *name, int verbose)
{
    slog2_buffer_set_config_t cfg;
    memset(&cfg, 0, sizeof cfg);
    cfg.buffer_set_name = name;
    cfg.num_buffers     = 1;
    cfg.verbosity_level = SLOG2_INFO;
    cfg.buffer_config[0].buffer_name = "main";
    cfg.buffer_config[0].num_pages   = 8;
    rg_slog_ok = (slog2_register(&cfg, &rg_slog, 0) == 0);
    rg_verbose = verbose;
    if (!rg_slog_ok)
        fprintf(stderr, "%s: slog2_register failed (is slogger2 running?)\n", name);
}
#define RG_LOG_INFO    SLOG2_INFO
#define RG_LOG_WARN    SLOG2_WARNING
#define RG_LOG_ERR     SLOG2_ERROR
#define RG_LOGF(sev, ...) do {                                          \
        if (rg_slog_ok) slog2f(rg_slog, 0, (sev), __VA_ARGS__);         \
        if (rg_verbose) { fprintf(stderr, __VA_ARGS__); fputc('\n', stderr); } \
    } while (0)
#else  /* host */
static int rg_verbose;
static inline void rg_log_init(const char *name, int verbose) { (void)name; rg_verbose = verbose; }
#define RG_LOG_INFO 6
#define RG_LOG_WARN 4
#define RG_LOG_ERR  3
#define RG_LOGF(sev, ...) do {                                          \
        (void)(sev);                                                    \
        if (rg_verbose) { fprintf(stderr, __VA_ARGS__); fputc('\n', stderr); } \
    } while (0)
#endif
#endif
