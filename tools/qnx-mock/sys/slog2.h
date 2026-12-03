#pragma once
#include <stdint.h>
typedef void *slog2_buffer_t;
#define SLOG2_MAX_BUFFERS 4
enum { SLOG2_SHUTDOWN, SLOG2_CRITICAL, SLOG2_ERROR, SLOG2_WARNING, SLOG2_NOTICE, SLOG2_INFO, SLOG2_DEBUG1, SLOG2_DEBUG2 };
typedef struct { const char *buffer_name; int num_pages; } slog2_buffer_config_t;
typedef struct { int num_buffers; const char *buffer_set_name; uint8_t verbosity_level; slog2_buffer_config_t buffer_config[SLOG2_MAX_BUFFERS]; uint32_t max_retries; } slog2_buffer_set_config_t;
int slog2_register(slog2_buffer_set_config_t*, slog2_buffer_t*, uint32_t);
int slog2c(slog2_buffer_t, uint16_t, uint8_t, const char*);
int slog2f(slog2_buffer_t, uint16_t, uint8_t, const char*, ...) __attribute__((format(printf,4,5)));
