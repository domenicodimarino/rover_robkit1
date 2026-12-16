# Makefile unit test host e check MISRA per link CAN STM32G4 (T30)
# SPDX-License-Identifier: GPL-3.0-or-later

CC       ?= cc
CPPCHECK ?= cppcheck
CFLAGS   := -std=c11 -Wall -Wextra -Werror -O2 -g \
            -I../../../firmware/common/inc \
            -I../../../firmware/common/cantools \
            -I../../../firmware/stm32_g4/App/Inc

UNAME_S := $(shell uname -s)
ifeq ($(UNAME_S),Darwin)
  SDK_PATH := $(wildcard /Library/Developer/CommandLineTools/SDKs/MacOSX.sdk)
  ifneq ($(SDK_PATH),)
    CFLAGS += -isysroot $(SDK_PATH)
  endif
endif

LINK_SRCS := ../../../firmware/stm32_g4/App/Src/g4_can_link.c \
             ../../../firmware/common/src/rover_msg.c

SRCS     := test_g4_can_link.c $(LINK_SRCS)
TARGET   := build/test_g4_can_link

.PHONY: all test misra clean

all: $(TARGET)

$(TARGET): $(SRCS)
	@mkdir -p build
	$(CC) $(CFLAGS) $(SRCS) -o $(TARGET)

test: $(TARGET)
	./$(TARGET)

misra:
	$(CPPCHECK) --addon=misra --check-level=exhaustive --std=c11 \
		--enable=style,warning,performance,portability \
		--error-exitcode=1 --inline-suppr \
		--suppress=missingIncludeSystem \
		--suppress=unusedFunction \
		--suppress=misra-c2012-2.3 \
		--suppress=misra-c2012-2.4 \
		--suppress=misra-c2012-2.5 \
		--suppress=misra-c2012-8.7 \
		-I../../../firmware/common/inc \
		-I../../../firmware/common/cantools \
		-I../../../firmware/stm32_g4/App/Inc \
		../../../firmware/stm32_g4/App/Src/g4_can_link.c

clean:
	rm -rf build
