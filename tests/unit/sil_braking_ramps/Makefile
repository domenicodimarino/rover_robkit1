# Makefile verifica SIL e controllo MISRA per rover_braking_ramps (T26)
# SPDX-License-Identifier: GPL-3.0-or-later

CC       ?= cc
CPPCHECK ?= cppcheck
EC_DIR   := ../../../firmware/stm32_g0/EmbeddedCoder/rover_braking_ramps

CFLAGS   := -std=c99 -Wall -Wextra -Werror -O2 -g \
            -I. -I$(EC_DIR)

UNAME_S := $(shell uname -s)
ifeq ($(UNAME_S),Darwin)
  SDK_PATH := $(wildcard /Library/Developer/CommandLineTools/SDKs/MacOSX.sdk)
  ifneq ($(SDK_PATH),)
    CFLAGS += -isysroot $(SDK_PATH)
  endif
endif

SRCS     := test_braking_sil.c \
            $(EC_DIR)/rover_braking_ramps.c

TARGET   := build/test_braking_sil

.PHONY: all test misra clean

all: $(TARGET)

$(TARGET): $(SRCS) sil_vectors.h
	@mkdir -p build
	$(CC) $(CFLAGS) $(SRCS) -o $(TARGET) -lm

test: $(TARGET)
	./$(TARGET)

misra:
	$(CPPCHECK) --addon=misra --std=c99 --enable=all --check-level=exhaustive \
		--error-exitcode=1 --inline-suppr \
		--suppress=missingIncludeSystem \
		--suppress=misra-c2012-21.6 \
		--suppress=misra-c2012-8.9:sil_vectors.h \
		-I. -I$(EC_DIR) \
		test_braking_sil.c
	$(CPPCHECK) --addon=misra --std=c99 --enable=style \
		--error-exitcode=1 \
		--suppress=missingIncludeSystem \
		--suppress=variableScope \
		--suppress=misra-c2012-8.7 \
		-I$(EC_DIR) \
		$(EC_DIR)/rover_braking_ramps.c

clean:
	rm -rf build
