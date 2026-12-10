# Mini Rover STEVAL-ROBKIT1 - Verifica SIL di g0_deadline_check
# SPDX-License-Identifier: GPL-3.0-or-later

CC      ?= gcc
EC_DIR  := ../../../firmware/stm32_g0/EmbeddedCoder

# -ffp-contract=off: niente FMA sull'host, come sul Cortex-M0+
CFLAGS  := -std=c99 -Wall -Wextra -Werror -ffp-contract=off
CFLAGS  += -I. -I$(EC_DIR)/g0_deadline_check
LDFLAGS := -lm

UNAME_S := $(shell uname -s)
ifeq ($(UNAME_S),Darwin)
  SDK_PATH := $(wildcard /Library/Developer/CommandLineTools/SDKs/MacOSX.sdk)
  ifneq ($(SDK_PATH),)
    CFLAGS += -isysroot $(SDK_PATH)
  endif
endif

SRCS := test_g0_deadline_sil.c \
        $(EC_DIR)/g0_deadline_check/g0_deadline_check.c

TARGET := build/test_g0_deadline_sil

.PHONY: all test misra clean

all: $(TARGET)

$(TARGET): $(SRCS) sil_vectors.h
	@mkdir -p build
	$(CC) $(CFLAGS) $(SRCS) -o $(TARGET) $(LDFLAGS)

test: $(TARGET)
	./$(TARGET)

misra:
	cppcheck --addon=misra --std=c99 --enable=all --check-level=exhaustive \
		--error-exitcode=1 --inline-suppr \
		--suppress=missingIncludeSystem \
		--suppress=misra-c2012-21.6 \
		--suppress=misra-c2012-8.9:sil_vectors.h \
		-I. -I$(EC_DIR)/g0_deadline_check \
		test_g0_deadline_sil.c

clean:
	rm -rf build
