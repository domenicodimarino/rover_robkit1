# Makefile unit test host e check MISRA per driver CAN STM32H7 MCP2515 (T30)
# SPDX-License-Identifier: GPL-3.0-or-later

CC       ?= cc
CPPCHECK ?= cppcheck
SYSROOT  := /Library/Developer/CommandLineTools/SDKs/MacOSX.sdk
CFLAGS   := -isysroot $(SYSROOT) -std=c11 -Wall -Wextra -Werror -O2 -g \
            -I../../../firmware/common/inc \
            -I../../../firmware/stm32_h7/App/Inc

H7_SRCS  := ../../../firmware/stm32_h7/App/Src/mcp2515.c \
            ../../../firmware/stm32_h7/App/Src/h7_can_link.c \
            ../../../firmware/stm32_h7/App/Src/h7_can.c

SRCS     := test_h7_can.c \
            $(H7_SRCS) \
            ../../../firmware/common/src/rover_msg.c

TARGET   := build/test_h7_can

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
		-UHAL_SPI_MODULE_ENABLED \
		-I../../../firmware/common/inc \
		-I../../../firmware/stm32_h7/App/Inc \
		$(H7_SRCS)

clean:
	rm -rf build
