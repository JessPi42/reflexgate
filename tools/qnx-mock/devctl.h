#pragma once
#include <stddef.h>
#define _DCMD_MISC 0x05
#define __DIOF(c,n,t) ((int)(0x40000000|(sizeof(t)<<16)|((c)<<8)|(n)))
#define __DIOTF(c,n,t) ((int)(0xC0000000|(sizeof(t)<<16)|((c)<<8)|(n)))
int devctl(int, int, void*, size_t, int*);
#define __DIOT(c,n,t) ((int)(0x80000000|(sizeof(t)<<16)|((c)<<8)|(n)))
#define __DION(c,n)   ((int)(((c)<<8)|(n)))
