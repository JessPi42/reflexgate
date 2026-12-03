#pragma once
#include <stdint.h>
#define _IO_MAX 511
#define _IO_CONNECT 0x100
struct _io_devctl { uint16_t type; uint16_t combine_len; int32_t dcmd; uint32_t nbytes; int32_t zero; };
struct _io_devctl_reply { uint32_t zero; int32_t ret_val; uint32_t nbytes; int32_t zero2; };
typedef union { struct _io_devctl i; struct _io_devctl_reply o; } io_devctl_t;
#define _IO_INPUT_PAYLOAD(m) ((void*)((m)+1))
#define _IO_OUTPUT_PAYLOAD(m) ((void*)((m)+1))
