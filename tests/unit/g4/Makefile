# Makefile unit test host e check MISRA per STM32G4 (T06 + SIL T02 + RTSA T10 + T33)
# SPDX-License-Identifier: GPL-3.0-or-later

CC       ?= cc
CPPCHECK ?= cppcheck
CFLAGS   := -std=c11 -Wall -Wextra -Werror -O2 -g \
            -I../../../firmware/common/inc \
            -I../../../firmware/common/cantools \
            -I../../../firmware/stm32_g4/App/Inc \
            -I../../../firmware/stm32_g4/EmbeddedCoder/g4_safety_demo

UNAME_S := $(shell uname -s)
ifeq ($(UNAME_S),Darwin)
  SDK_PATH := $(wildcard /Library/Developer/CommandLineTools/SDKs/MacOSX.sdk)
  ifneq ($(SDK_PATH),)
    CFLAGS += -isysroot $(SDK_PATH)
  endif
endif

APP_PURE_SRCS := ../../../firmware/stm32_g4/App/Src/g4_sensors_math.c \
                 ../../../firmware/stm32_g4/App/Src/g4_mode.c \
                 ../../../firmware/stm32_g4/App/Src/g4_timing.c \
                 ../../../firmware/stm32_g4/App/Src/g4_can_link.c \
                 ../../../firmware/stm32_g4/App/Src/g4_sonar_sched.c \
                 ../../../firmware/stm32_g4/App/Src/g4_env_monitor.c

SRCS     := test_g4_host.c \
            $(APP_PURE_SRCS) \
            ../../../firmware/common/src/rover_msg.c \
            ../../../firmware/common/cantools/rover.c \
            ../../../firmware/stm32_g4/EmbeddedCoder/g4_safety_demo/g4_safety_demo.c

TARGET   := build/test_g4_host

.PHONY: all test misra clean

all: $(TARGET)

$(TARGET): $(SRCS)
	@mkdir -p build
	$(CC) $(CFLAGS) $(SRCS) -o $(TARGET)

test: $(TARGET)
	./$(TARGET)

misra:
	$(CPPCHECK) --addon=misra --std=c11 --enable=style,warning,performance,portability \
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
		$(APP_PURE_SRCS)

clean:
	rm -rf build
