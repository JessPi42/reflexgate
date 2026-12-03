# web/Makefile - builds the dashboard's telemetry bridge (rg_stream) from the
# unmodified ReflexGate sources one directory up. Drop the whole web/ folder
# into the repo root (next to src/, Makefile, ...).
#
#   make -C web host     # Linux/WSL2 host emulation  -> bin/host/rg_stream
#   make -C web qnx      # QNX 8.0 (needs qnxsdp-env)  -> bin/x86_64/rg_stream
#                        #   ARCH=aarch64le for Raspberry Pi
#   make -C web deploy   # scp rg_stream to the QNX VM (TARGET_* as in the top Makefile)
ROOT   := ..
ARCH   ?= x86_64
ifeq ($(ARCH),x86_64)
  QVARIANT := gcc_ntox86_64
else
  QVARIANT := gcc_ntoaarch64le
endif
QCC    ?= qcc
HOSTCC ?= gcc
C      := $(ROOT)/src/common
INC    := -I$(C) -I$(ROOT)/src/workers
SIM    := $(C)/rg_plant.c $(C)/rg_envelope.c
HBIN   := $(ROOT)/bin/host
QBIN   := $(ROOT)/bin/$(ARCH)

TARGET_USER ?= qnxuser
TARGET_HOST ?= 127.0.0.1
TARGET_PORT ?= 2223
TARGET_DIR  ?= /tmp/reflexgate
TARGET_SSH_OPTIONS ?= -o ConnectTimeout=8 -o Ciphers=aes256-ctr -o MACs=hmac-sha2-256

host: $(HBIN)/rg_stream
$(HBIN)/rg_stream: rg_stream.c $(C)/rg_client_host.c $(C)/rg_router.c $(C)/rg_envelope.c $(C)/rg_policy.c $(C)/rg_plant.c $(wildcard $(C)/*.h)
	mkdir -p $(HBIN)
	$(HOSTCC) -O2 -g -std=gnu11 -Wall -Wextra -Wshadow -Wformat=2 -D_GNU_SOURCE $(INC) -o $@ rg_stream.c \
	  $(C)/rg_client_host.c $(C)/rg_router.c $(C)/rg_envelope.c $(C)/rg_policy.c $(C)/rg_plant.c -lpthread -lm

qnx: $(QBIN)/rg_stream
$(QBIN)/rg_stream: rg_stream.c $(C)/rg_client_qnx.c $(SIM) $(wildcard $(C)/*.h)
	$(QCC) -V$(QVARIANT) -O2 -g -std=gnu11 -Wall -Wextra -D_QNX_SOURCE $(INC) -o $@ rg_stream.c \
	  $(C)/rg_client_qnx.c $(SIM) -V$(QVARIANT) -lm

deploy: qnx
	scp $(TARGET_SSH_OPTIONS) -P $(TARGET_PORT) $(QBIN)/rg_stream $(TARGET_USER)@$(TARGET_HOST):$(TARGET_DIR)/

clean:
	-$(RM) $(HBIN)/rg_stream $(QBIN)/rg_stream

.PHONY: host qnx deploy clean
