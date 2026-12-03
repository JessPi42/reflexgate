# ReflexGate - QNX 8.0 deadline-bounded AI safety shield (QNX Global Hackathon 2026)
#
#   QNX 8.0 target build (WSL2/Linux:  source ~/qnx800/qnxsdp-env.sh  first;
#                         Windows cmd: C:\Users\<you>\qnx800\qnxsdp-env.bat)
#     make                    # x86_64 QEMU/VirtualBox target  (qcc -Vgcc_ntox86_64)
#     make ARCH=aarch64le     # Raspberry Pi 4/5 QSTI          (qcc -Vgcc_ntoaarch64le)
#     make deploy             # scp binaries + scripts to the VM (see TARGET_* below)
#
#   Host build + verification (any Linux with gcc, no QNX SDP needed)
#     make host               # bin/host/{rg_sim_demo,rg_bench,rg_ctl,test_reflexgate}
#     make test               # run the unit/integration suite
#     make qnxcheck           # -Werror syntax/type check of every QNX-only TU
#                             #   against tools/qnx-mock stand-in headers
#     make verify             # host + test + qnxcheck
#
#   make secpol             # compile secpol/reflexgate.secpol with the QNX 8.0 secpolcompile
#   make clean | make policy (re-train + re-quantize the MLP, needs python3+numpy)

ARCH        ?= x86_64
ifeq ($(ARCH),x86_64)
  QVARIANT  := gcc_ntox86_64
else ifeq ($(ARCH),aarch64le)
  QVARIANT  := gcc_ntoaarch64le
else
  $(error ARCH must be x86_64 or aarch64le)
endif

QCC         ?= qcc
HOSTCC      ?= gcc
BIN         := bin/$(ARCH)
HBIN        := bin/host

WARN        := -Wall -Wextra
INC         := -Isrc/common -Isrc/workers
QCFLAGS     ?= -O2 -g
QCFLAGS     += -V$(QVARIANT) -std=gnu11 $(WARN) -D_QNX_SOURCE $(INC)
QLDFLAGS    += -V$(QVARIANT)
HCFLAGS     ?= -O2 -g
HCFLAGS     += -std=gnu11 $(WARN) -Wshadow -Wformat=2 -D_GNU_SOURCE $(INC)
HLDLIBS     := -lpthread -lm

C           := src/common
HDRS        := $(wildcard src/common/*.h) $(wildcard src/workers/*.h)
CORE        := $(C)/rg_router.c $(C)/rg_envelope.c
POLICY      := $(C)/rg_policy.c
SIM         := $(C)/rg_plant.c $(C)/rg_envelope.c

# ------------------------------------------------------------------ QNX 8.0
QPROGS := $(BIN)/reflexgate_d $(BIN)/rg_policy_ai $(BIN)/rg_policy_pd \
          $(BIN)/rg_sim_demo $(BIN)/rg_bench $(BIN)/rg_ctl

all: $(QPROGS)

$(BIN)/reflexgate_d: src/reflexgate_d/reflexgate_d.c $(CORE) $(HDRS)
	$(QCC) $(QCFLAGS) -o $@ src/reflexgate_d/reflexgate_d.c $(CORE) $(QLDFLAGS) -lslog2 -lm

$(BIN)/rg_policy_ai: src/workers/rg_policy_ai.c src/workers/rg_worker.c $(POLICY) $(HDRS)
	$(QCC) $(QCFLAGS) -o $@ src/workers/rg_policy_ai.c src/workers/rg_worker.c $(POLICY) $(QLDFLAGS) -lslog2 -lm

$(BIN)/rg_policy_pd: src/workers/rg_policy_pd.c src/workers/rg_worker.c $(POLICY) $(HDRS)
	$(QCC) $(QCFLAGS) -o $@ src/workers/rg_policy_pd.c src/workers/rg_worker.c $(POLICY) $(QLDFLAGS) -lslog2 -lm

$(BIN)/rg_sim_demo: src/tools/rg_sim_demo.c $(C)/rg_client_qnx.c $(SIM) $(HDRS)
	$(QCC) $(QCFLAGS) -o $@ src/tools/rg_sim_demo.c $(C)/rg_client_qnx.c $(SIM) $(QLDFLAGS) -lm

$(BIN)/rg_bench: src/tools/rg_bench.c $(C)/rg_client_qnx.c $(SIM) $(HDRS)
	$(QCC) $(QCFLAGS) -o $@ src/tools/rg_bench.c $(C)/rg_client_qnx.c $(SIM) $(QLDFLAGS) -lm

$(BIN)/rg_ctl: src/tools/rg_ctl.c $(C)/rg_client_qnx.c $(SIM) $(HDRS)
	$(QCC) $(QCFLAGS) -o $@ src/tools/rg_ctl.c $(C)/rg_client_qnx.c $(SIM) $(QLDFLAGS) -lm

# ------------------------------------------------------------------ host
HOSTLIB := $(C)/rg_client_host.c $(CORE) $(POLICY) $(C)/rg_plant.c
HPROGS  := $(HBIN)/rg_sim_demo $(HBIN)/rg_bench $(HBIN)/rg_ctl $(HBIN)/test_reflexgate

host: $(HPROGS)

$(HBIN):
	mkdir -p $@

$(HBIN)/%: src/tools/%.c $(HOSTLIB) $(HDRS) | $(HBIN)
	$(HOSTCC) $(HCFLAGS) -o $@ $< $(HOSTLIB) $(HLDLIBS)

$(HBIN)/test_reflexgate: tests/test_reflexgate.c $(HOSTLIB) $(HDRS) | $(HBIN)
	$(HOSTCC) $(HCFLAGS) -o $@ $< $(HOSTLIB) $(HLDLIBS)

test: $(HBIN)/test_reflexgate
	./$(HBIN)/test_reflexgate

# QNX 8.0 pre-flight without the SDP:
#  1. compile every QNX translation unit with -D__QNX__ -O2 -Werror against
#     stand-in headers that mirror the QNX 8.0 signatures used (tools/qnx-mock),
#     with and without fault injection compiled in
#  2. link each QNX program from exactly the source list the qcc rules use,
#     against link-only stubs, to prove there are no missing objects/symbols
QNX_TUS := src/reflexgate_d/reflexgate_d.c src/workers/rg_worker.c \
           src/workers/rg_policy_ai.c src/workers/rg_policy_pd.c \
           $(C)/rg_client_qnx.c src/tools/rg_sim_demo.c src/tools/rg_bench.c \
           src/tools/rg_ctl.c $(CORE) $(POLICY) $(C)/rg_plant.c
MOCKCC  := $(HOSTCC) -std=gnu11 $(WARN) -Werror -O2 -D__QNX__ -D_QNX_SOURCE \
           -D_GNU_SOURCE -Itools/qnx-mock $(INC)
MOCKBIN := bin/qnxcheck
qnxcheck:
	@mkdir -p $(MOCKBIN)
	@for f in $(QNX_TUS); do \
	  $(MOCKCC) -c -o /dev/null $$f || exit 1; \
	  $(MOCKCC) -DRG_NO_FAULT_INJECTION -c -o /dev/null $$f || exit 1; \
	  echo "  qnxcheck compile OK  $$f"; \
	done
	@$(MOCKCC) -o $(MOCKBIN)/reflexgate_d src/reflexgate_d/reflexgate_d.c $(CORE) tools/qnx-mock/qnx_stubs.c -lm
	@$(MOCKCC) -o $(MOCKBIN)/rg_policy_ai src/workers/rg_policy_ai.c src/workers/rg_worker.c $(POLICY) tools/qnx-mock/qnx_stubs.c -lm
	@$(MOCKCC) -o $(MOCKBIN)/rg_policy_pd src/workers/rg_policy_pd.c src/workers/rg_worker.c $(POLICY) tools/qnx-mock/qnx_stubs.c -lm
	@for t in rg_sim_demo rg_bench rg_ctl; do \
	  $(MOCKCC) -o $(MOCKBIN)/$$t src/tools/$$t.c $(C)/rg_client_qnx.c $(SIM) tools/qnx-mock/qnx_stubs.c -lpthread -lm || exit 1; \
	done
	@echo "  qnxcheck link OK     reflexgate_d rg_policy_ai rg_policy_pd rg_sim_demo rg_bench rg_ctl"

verify: host test qnxcheck

policy:
	python3 tools/train_policy.py

# ------------------------------------------------------------------ deploy
TARGET_USER ?= qnxuser
TARGET_HOST ?= 127.0.0.1
TARGET_PORT ?= 2223
TARGET_DIR  ?= /tmp/reflexgate
TARGET_SSH_OPTIONS ?= -o ConnectTimeout=8 -o Ciphers=aes256-ctr -o MACs=hmac-sha2-256

deploy: all
	ssh $(TARGET_SSH_OPTIONS) -p $(TARGET_PORT) $(TARGET_USER)@$(TARGET_HOST) "mkdir -p $(TARGET_DIR)"
	scp $(TARGET_SSH_OPTIONS) -P $(TARGET_PORT) $(QPROGS) scripts/rg_start.sh scripts/rg_stop.sh \
	    qplms/reflexgate.conf secpol/reflexgate.secpol \
	    secpol/qplms_base.secpol secpol/*.system.secpol \
	    $(TARGET_USER)@$(TARGET_HOST):$(TARGET_DIR)/

# ------------------------------------------------------------------ secpol
# Compile the security policy with the real QNX 8.0 secpolcompile (SDP on PATH).
#   make secpol                   # -> bin/secpol/reflexgate.bin  (immutable policy)
#   make secpol SECPOL_FLAGS=-m   # mutable: lets you re-push while developing
# Also compiles secpol/qplms_base.secpol + the project policy + secpol/reflexgate.system.secpol
# (with stub declarations of the target service types they reference) so every
# shipped .secpol file is checked by secpolcompile. Live enforcement needs a
# secpol image (mkqnximage --secpol=secure --policy=...); the Quick Start image
# boots with no policy. Evidence: docs/bench-logs/secpol_live_enforcement.txt,
# docs/bench-logs/qplms_secpol_combined.txt.
SECPOLCOMPILE ?= secpolcompile
SECPOL_FLAGS  ?=
SECPOL_BIN    := bin/secpol/reflexgate.bin
SECPOL_CHECK  := bin/secpol/reflexgate.merged-check.bin
SECPOL_PARTS  := secpol/qplms_base.secpol secpol/reflexgate.secpol secpol/reflexgate.system.secpol

secpol: $(SECPOL_BIN) $(SECPOL_CHECK)

$(SECPOL_BIN): secpol/reflexgate.secpol
	mkdir -p $(dir $@)
	$(SECPOLCOMPILE) $(SECPOL_FLAGS) -o $@ $<
	@echo "secpolcompile OK  $< -> $@"

$(SECPOL_CHECK): $(SECPOL_PARTS)
	mkdir -p $(dir $@)
	{ printf 'type slogger_t;\n'; cat $(SECPOL_PARTS); } > bin/secpol/reflexgate.merged-check.secpol
	$(SECPOLCOMPILE) $(SECPOL_FLAGS) -o $@ bin/secpol/reflexgate.merged-check.secpol
	@echo "secpolcompile OK  qplms_base + reflexgate + reflexgate.system (stub target types) -> $@"

clean:
	-$(RM) -r bin/secpol
	-$(RM) $(BIN)/reflexgate_d $(BIN)/rg_policy_ai $(BIN)/rg_policy_pd \
	       $(BIN)/rg_sim_demo $(BIN)/rg_bench $(BIN)/rg_ctl
	-$(RM) -r $(HBIN) $(MOCKBIN)

.PHONY: all host test qnxcheck verify policy secpol deploy clean
