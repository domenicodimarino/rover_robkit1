# Makefile verifica SIL e controllo MISRA per rover_tof_zones (T24 - STM32H7)
# SPDX-License-Identifier: GPL-3.0-or-later

CC       ?= cc
CPPCHECK ?= cppcheck
EC_DIR   := ../../../firmware/stm32_h7/EmbeddedCoder/rover_tof_zones

CFLAGS   := -std=c99 -Wall -Wextra -Werror -O2 -g \
            -I. -I$(EC_DIR)

UNAME_S := $(shell uname -s)
ifeq ($(UNAME_S),Darwin)
  SDK_PATH := $(wildcard /Library/Developer/CommandLineTools/SDKs/MacOSX.sdk)
  ifneq ($(SDK_PATH),)
    CFLAGS += -isysroot $(SDK_PATH)
  endif
endif

SRCS     := test_tof_sil.c \
            $(EC_DIR)/rover_tof_zones.c

TARGET   := build/test_tof_sil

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
		--suppress=misra-c2012-2.5:$(EC_DIR)/rt_defines.h \
		-I. -I$(EC_DIR) \
		test_tof_sil.c

clean:
	rm -rf build
