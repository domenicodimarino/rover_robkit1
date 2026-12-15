# Makefile unit test host e check MISRA per UART di riserva G4 <-> H7 (T31)
# SPDX-License-Identifier: GPL-3.0-or-later

CC       ?= cc
CPPCHECK ?= cppcheck
CFLAGS   := -std=c99 -pedantic -Wall -Wextra -Werror -Wconversion -Wsign-conversion -Wshadow -Wstrict-prototypes -O2 -g \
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

SRCS_LINK := test_g4_uart_link.c \
             ../../../firmware/stm32_g4/App/Src/g4_uart_link.c \
             ../../../firmware/common/src/rover_msg.c \
             ../../../firmware/common/cantools/rover.c

SRCS_DRV  := test_g4_uart_backup.c \
             ../../../firmware/stm32_g4/App/Src/g4_uart_backup.c \
             ../../../firmware/stm32_g4/App/Src/g4_uart_link.c \
             ../../../firmware/common/src/rover_msg.c \
             ../../../firmware/common/cantools/rover.c

TARGET_LINK := build/test_g4_uart_link
TARGET_DRV  := build/test_g4_uart_backup

.PHONY: all test misra clean

all: $(TARGET_LINK) $(TARGET_DRV)

$(TARGET_LINK): $(SRCS_LINK)
	@mkdir -p build
	$(CC) $(CFLAGS) $(SRCS_LINK) -o $(TARGET_LINK)

$(TARGET_DRV): $(SRCS_DRV) hal_stub/stm32g4xx_hal.h hal_stub/usart.h
	@mkdir -p build
	$(CC) $(CFLAGS) -Ihal_stub $(SRCS_DRV) -o $(TARGET_DRV)

test: $(TARGET_LINK) $(TARGET_DRV)
	./$(TARGET_LINK)
	./$(TARGET_DRV)

misra:
	$(CPPCHECK) --addon=misra --std=c99 --enable=all --check-level=exhaustive \
		--error-exitcode=1 --inline-suppr \
		--suppress=missingIncludeSystem \
		--suppress=unusedFunction --suppress=staticFunction \
		--suppress=misra-c2012-2.3 --suppress=misra-c2012-2.4 \
		--suppress=misra-c2012-2.5 --suppress=misra-c2012-8.7 \
		--suppress=misra-c2012-21.1:hal_stub/stm32g4xx_hal.h \
		-I../../../firmware/common/inc \
		-I../../../firmware/common/cantools \
		-I../../../firmware/stm32_g4/App/Inc \
		-Ihal_stub \
		../../../firmware/stm32_g4/App/Src/g4_uart_link.c \
		../../../firmware/stm32_g4/App/Src/g4_uart_backup.c

clean:
	rm -rf build
