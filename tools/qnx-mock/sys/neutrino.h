#pragma once
#include <stdint.h>
#include <stddef.h>
#include <signal.h>
#include <time.h>
#include <errno.h>
#ifndef EOK
#define EOK 0
#endif
typedef long rcvid_t;
struct _pulse { uint16_t type; uint16_t subtype; int8_t code; uint8_t zero[3]; union sigval value; int32_t scoid; };
struct _msg_info { int x; };
#define _PULSE_CODE_DISCONNECT (-33)
#define _NTO_CHF_DISCONNECT 0x4
#define _NTO_TIMEOUT_SEND 1
#define _NTO_TIMEOUT_REPLY 2
#define _NTO_TIMEOUT_NANOSLEEP 4
int ChannelCreate(unsigned); int ChannelDestroy(int); int ConnectDetach(int);
rcvid_t MsgReceive(int, void*, size_t, struct _msg_info*);
long MsgReply(rcvid_t, long, const void*, size_t); int MsgError(rcvid_t, int);
long MsgSend(int, const void*, size_t, void*, size_t);
int TimerTimeout(clockid_t, uint32_t, const struct sigevent*, const uint64_t*, uint64_t*);
#define TIMER_TOLERANCE 0x40000000u
