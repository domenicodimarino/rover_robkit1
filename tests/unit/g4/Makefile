# Makefile unit test host e check MISRA per STM32G4 (T06 + SIL T02 + RTSA T10 + T33)
# SPDX-License-Identifier: GPL-3.0-or-later

CC       ?= cc
CPPCHECK ?= cppcheck
CFLAGS   := -std=c11 -Wall -Wextra -Werror -O2 -g \
            -I../../../firmware/common/inc \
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
                 ../../../firmware/stm32_g4/App/Src/g4_sonar_sched.c \
                 ../../../firmware/stm32_g4/App/Src/g4_env_monitor.c

SRCS     := test_g4_host.c \
            $(APP_PURE_SRCS) \
            ../../../firmware/stm32_g4/EmbeddedCoder/g4_safety_demo/g4_safety_demo.c

SR04_SRCS := test_sr04.c \
             ../../../firmware/stm32_g4/App/Src/sr04.c \
             ../../../firmware/stm32_g4/App/Src/g4_sonar_sched.c

BRIDGE_CFLAGS := $(CFLAGS) \
                 -I../../../firmware/common/cantools \
                 -I../../../firmware/stm32_g4/EmbeddedCoder/g4_supervisor

BRIDGE_SRCS := test_g4_app_bridge.c \
               ../../../firmware/stm32_g4/App/Src/g4_app_bridge.c \
               ../../../firmware/stm32_g4/App/Src/g4_can_link.c \
               ../../../firmware/stm32_g4/App/Src/g4_uart_link.c \
               ../../../firmware/stm32_g4/App/Src/g4_sonar_sched.c \
               ../../../firmware/stm32_g4/App/Src/g4_env_monitor.c \
               ../../../firmware/stm32_g4/App/Src/g4_sensors_math.c \
               ../../../firmware/stm32_g4/App/Src/g4_mode.c \
               ../../../firmware/common/src/rover_msg.c \
               ../../../firmware/common/cantools/rover.c \
               ../../../firmware/stm32_g4/EmbeddedCoder/g4_supervisor/g4_supervisor.c

TARGET        := build/test_g4_host
SR04_TARGET   := build/test_sr04
BRIDGE_TARGET := build/test_g4_app_bridge

.PHONY: all test misra clean

all: $(TARGET) $(SR04_TARGET) $(BRIDGE_TARGET)

$(TARGET): $(SRCS)
	@mkdir -p build
	$(CC) $(CFLAGS) $(SRCS) -o $(TARGET)

$(SR04_TARGET): $(SR04_SRCS) hal_stub/stm32g4xx_hal.h
	@mkdir -p build
	$(CC) $(CFLAGS) -Ihal_stub $(SR04_SRCS) -o $(SR04_TARGET)

$(BRIDGE_TARGET): $(BRIDGE_SRCS)
	@mkdir -p build
	$(CC) $(BRIDGE_CFLAGS) $(BRIDGE_SRCS) -o $(BRIDGE_TARGET)

test: $(TARGET) $(SR04_TARGET) $(BRIDGE_TARGET)
	./$(TARGET)
	./$(SR04_TARGET)
	./$(BRIDGE_TARGET)

misra:
	$(CPPCHECK) --addon=misra --std=c11 --enable=style,warning,performance,portability \
		--error-exitcode=1 --inline-suppr \
		--suppress=missingIncludeSystem \
		--suppress=unusedFunction \
		--suppress=misra-c2012-2.3 \
		--suppress=misra-c2012-2.4 \
		--suppress=misra-c2012-2.5 \
		--suppress=misra-c2012-8.7 \
		--suppress=misra-c2012-21.1:hal_stub/stm32g4xx_hal.h \
		-I../../../firmware/common/inc \
		-I../../../firmware/common/cantools \
		-I../../../firmware/stm32_g4/App/Inc \
		-I../../../firmware/stm32_g4/EmbeddedCoder/g4_supervisor \
		-Ihal_stub \
		$(APP_PURE_SRCS) ../../../firmware/stm32_g4/App/Src/sr04.c \
		../../../firmware/stm32_g4/App/Src/g4_app_bridge.c

clean:
	rm -rf build
