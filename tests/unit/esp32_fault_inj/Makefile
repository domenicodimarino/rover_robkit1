# Mini Rover STEVAL-ROBKIT1 - Host Unit Tests (bridge_fault_inj)
# SPDX-License-Identifier: GPL-3.0-or-later

CC      ?= gcc
CFLAGS  := -std=c99 -pedantic -Wall -Wextra -Werror -Wconversion -Wsign-conversion -Wshadow -Wstrict-prototypes
CFLAGS  += -I../../../firmware/common/inc -I../../../firmware/common/cantools -I../../../firmware/esp32/main

UNAME_S := $(shell uname -s)
ifeq ($(UNAME_S),Darwin)
  SDK_PATH := $(wildcard /Library/Developer/CommandLineTools/SDKs/MacOSX.sdk)
  ifneq ($(SDK_PATH),)
    CFLAGS += -isysroot $(SDK_PATH)
  endif
endif

SRCS := test_bridge_fault_inj.c \
        ../../../firmware/esp32/main/bridge_fault_inj.c \
        ../../../firmware/esp32/main/bridge_can_link.c \
        ../../../firmware/esp32/main/bridge_uart_link.c \
        ../../../firmware/esp32/main/bridge_arbiter.c \
        ../../../firmware/common/src/rover_msg.c \
        ../../../firmware/common/cantools/rover.c

MISRA_SRCS := ../../../firmware/esp32/main/bridge_fault_inj.c

TARGET := build/test_bridge_fault_inj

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
		-I../../../firmware/esp32/main \
		$(MISRA_SRCS)

clean:
	rm -rf build
