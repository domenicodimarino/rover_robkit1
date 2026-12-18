# Makefile unit test host e check MISRA dello strato h7_can (SPI5 + MCP2515) H7
# SPDX-License-Identifier: GPL-3.0-or-later

CC       ?= cc
CPPCHECK ?= cppcheck
INC      := -I../../../firmware/common/inc \
            -I../../../firmware/common/cantools \
            -I../../../firmware/stm32_h7/App/Inc -Ihal_stub
CFLAGS   := -std=c99 -pedantic -Wall -Wextra -Werror -Wconversion -Wsign-conversion -Wshadow -Wstrict-prototypes -O2 -g $(INC)

UNAME_S := $(shell uname -s)
ifeq ($(UNAME_S),Darwin)
  SDK_PATH := $(wildcard /Library/Developer/CommandLineTools/SDKs/MacOSX.sdk)
  ifneq ($(SDK_PATH),)
    CFLAGS += -isysroot $(SDK_PATH)
  endif
endif

SRCS   := test_h7_can_driver.c \
          ../../../firmware/stm32_h7/App/Src/h7_can.c \
          ../../../firmware/stm32_h7/App/Src/mcp2515.c \
          ../../../firmware/stm32_h7/App/Src/h7_can_link.c \
          ../../../firmware/common/src/rover_msg.c \
          ../../../firmware/common/cantools/rover.c
TARGET := build/test_h7_can_driver

.PHONY: all test misra clean

all: $(TARGET)

$(TARGET): $(SRCS) ../../../firmware/stm32_h7/App/Inc/h7_can.h
	@mkdir -p build
	$(CC) $(CFLAGS) $(SRCS) -o $(TARGET)

test: $(TARGET)
	./$(TARGET)

misra:
	$(CPPCHECK) --addon=misra --std=c99 --enable=all --check-level=exhaustive \
		--error-exitcode=1 --inline-suppr \
		--suppress=missingIncludeSystem \
		--suppress=unusedFunction --suppress=staticFunction --suppress=unmatchedSuppression \
		--suppress=misra-c2012-2.3 --suppress=misra-c2012-2.4 \
		--suppress=misra-c2012-2.5 --suppress=misra-c2012-8.7 \
		$(INC) \
		../../../firmware/stm32_h7/App/Src/h7_can.c

clean:
	rm -rf build
