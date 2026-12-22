# Mini Rover STEVAL-ROBKIT1 - Verifica SIL di g4_supervisor (T32)
# SPDX-License-Identifier: GPL-3.0-or-later

CC       ?= gcc
CPPCHECK ?= cppcheck
EC_DIR   := ../../../firmware/stm32_g4/EmbeddedCoder/g4_supervisor

CFLAGS   := -std=c99 -Os -Wall -Wextra -Werror
CFLAGS   += -I. -I$(EC_DIR)

UNAME_S := $(shell uname -s)
ifeq ($(UNAME_S),Darwin)
  SDK_PATH := $(wildcard /Library/Developer/CommandLineTools/SDKs/MacOSX.sdk)
  ifneq ($(SDK_PATH),)
    CFLAGS += -isysroot $(SDK_PATH)
  endif
endif

SRCS   := test_g4_supervisor_sil.c $(EC_DIR)/g4_supervisor.c
TARGET := build/test_g4_supervisor_sil

.PHONY: all test misra clean

all: $(TARGET)

$(TARGET): $(SRCS) sil_vectors.h
	@mkdir -p build
	$(CC) $(CFLAGS) $(SRCS) -o $(TARGET)

test: $(TARGET)
	./$(TARGET)

misra:
	$(CPPCHECK) --addon=misra --std=c99 --enable=all --check-level=exhaustive \
		--error-exitcode=1 --inline-suppr \
		--suppress=missingIncludeSystem \
		--suppress=misra-c2012-21.6 \
		--suppress=misra-c2012-8.9:sil_vectors.h \
		-I. -I$(EC_DIR) \
		test_g4_supervisor_sil.c
	$(CPPCHECK) --addon=misra --std=c99 --enable=style \
		--error-exitcode=1 \
		--suppress=missingIncludeSystem \
		--suppress=variableScope \
		--suppress=misra-c2012-8.7 \
		-I$(EC_DIR) \
		$(EC_DIR)/g4_supervisor.c

clean:
	rm -rf build
