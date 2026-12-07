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


host: $(HOST_DIR)/test_triplex

$(HOST_DIR)/test_triplex: tests/test_triplex.c src/triplex_core.c include/triplex.h | $(HOST_DIR)
	$(CC_HOST) $(CFLAGS_HOST) tests/test_triplex.c src/triplex_core.c -o $@ $(LDFLAGS_HOST)

test: host
	./$(HOST_DIR)/test_triplex

clean:
	rm -rf build
