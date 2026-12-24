# Mini Rover STEVAL-ROBKIT1 - Host Unit Tests (esp32_sim sim_protocol)
# SPDX-License-Identifier: GPL-3.0-or-later

CC      ?= gcc
CFLAGS  := -std=c99 -pedantic -Wall -Wextra -Werror -Wconversion -Wsign-conversion -Wshadow -Wstrict-prototypes
CFLAGS  += -I../../../firmware/common/inc -I../../../firmware/common/cantools -I../../../firmware/esp32_sim/main

UNAME_S := $(shell uname -s)
ifeq ($(UNAME_S),Darwin)
  SDK_PATH := $(wildcard /Library/Developer/CommandLineTools/SDKs/MacOSX.sdk)
  ifneq ($(SDK_PATH),)
    CFLAGS += -isysroot $(SDK_PATH)
  endif
endif

SRCS := test_sim_protocol.c \
        ../../../firmware/esp32_sim/main/sim_protocol.c \
        ../../../firmware/common/src/rover_msg.c \
        ../../../firmware/common/cantools/rover.c

MISRA_SRCS := ../../../firmware/esp32_sim/main/sim_protocol.c

TARGET := build/test_sim_protocol

.PHONY: all test misra clean

all: $(TARGET)

$(TARGET): $(SRCS)
	@mkdir -p build
	$(CC) $(CFLAGS) $(SRCS) -o $(TARGET)

test: $(TARGET)
	./$(TARGET)

misra:
	cppcheck --addon=misra --std=c99 --enable=all --check-level=exhaustive \
		--error-exitcode=1 --inline-suppr \
		--suppress=missingIncludeSystem \
		--suppress=unusedFunction \
		--suppress=staticFunction \
		--suppress=misra-c2012-2.3 --suppress=misra-c2012-2.4 \
		--suppress=misra-c2012-2.5 --suppress=misra-c2012-8.7 \
		-I../../../firmware/common/inc \
		-I../../../firmware/common/cantools \
		-I../../../firmware/esp32_sim/main \
		$(MISRA_SRCS)

clean:
	rm -rf build
