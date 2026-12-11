CC_HOST ?= gcc
CFLAGS_HOST := -std=c11 -O2 -Wall -Wextra -Werror -Iinclude
LDFLAGS_HOST := -lm

QCC ?= qcc
QNX_ARCH ?= gcc_ntox86_64
CFLAGS_QNX := -V$(QNX_ARCH) -std=c11 -O2 -Wall -Wextra -Iinclude

HOST_DIR := build/host
QNX_DIR  := build/qnx

.PHONY: all host test qnx clean

all: host

$(HOST_DIR) $(QNX_DIR):
	@mkdir -p $@

host: $(HOST_DIR)/test_triplex $(HOST_DIR)/triplex-host-sim $(HOST_DIR)/triplex-tui $(HOST_DIR)/triplex-web

$(HOST_DIR)/test_triplex: tests/test_triplex.c src/triplex_core.c include/triplex.h | $(HOST_DIR)
	$(CC_HOST) $(CFLAGS_HOST) tests/test_triplex.c src/triplex_core.c -o $@ $(LDFLAGS_HOST)

$(HOST_DIR)/triplex-host-sim: src/host/host_sim.c src/triplex_core.c include/triplex.h | $(HOST_DIR)
	$(CC_HOST) $(CFLAGS_HOST) src/host/host_sim.c src/triplex_core.c -o $@ $(LDFLAGS_HOST)

$(HOST_DIR)/triplex-tui: src/triplex_tui.c src/triplex_core.c include/triplex.h | $(HOST_DIR)
	$(CC_HOST) $(CFLAGS_HOST) src/triplex_tui.c src/triplex_core.c -o $@ $(LDFLAGS_HOST)

$(HOST_DIR)/triplex-web: src/triplex_web.c include/triplex.h | $(HOST_DIR)
	$(CC_HOST) $(CFLAGS_HOST) src/triplex_web.c -o $@

test: host
	./$(HOST_DIR)/test_triplex

qnx: $(QNX_DIR)/drv-rcs $(QNX_DIR)/triplex-lane $(QNX_DIR)/triplex-mgr $(QNX_DIR)/seu-ray $(QNX_DIR)/triplex-tui $(QNX_DIR)/triplex-web

$(QNX_DIR)/drv-rcs: src/qnx/drv_rcs.c src/triplex_core.c include/triplex.h | $(QNX_DIR)
	$(QCC) $(CFLAGS_QNX) src/qnx/drv_rcs.c src/triplex_core.c -o $@ -lm -lsecpol -lpthread

$(QNX_DIR)/triplex-lane: src/qnx/lane_worker.c src/triplex_core.c include/triplex.h | $(QNX_DIR)
	$(QCC) $(CFLAGS_QNX) src/qnx/lane_worker.c src/triplex_core.c -o $@ -lm

$(QNX_DIR)/triplex-mgr: src/qnx/triplex_mgr.c src/triplex_core.c include/triplex.h | $(QNX_DIR)
	$(QCC) $(CFLAGS_QNX) src/qnx/triplex_mgr.c src/triplex_core.c -o $@ -lm -lsecpol -lpthread

$(QNX_DIR)/seu-ray: src/qnx/seu_ray.c include/triplex.h | $(QNX_DIR)
	$(QCC) $(CFLAGS_QNX) src/qnx/seu_ray.c -o $@

$(QNX_DIR)/triplex-tui: src/triplex_tui.c include/triplex.h | $(QNX_DIR)
	$(QCC) $(CFLAGS_QNX) src/triplex_tui.c -o $@

$(QNX_DIR)/triplex-web: src/triplex_web.c include/triplex.h | $(QNX_DIR)
	$(QCC) $(CFLAGS_QNX) src/triplex_web.c -o $@ -lsocket

clean:
	rm -rf build
