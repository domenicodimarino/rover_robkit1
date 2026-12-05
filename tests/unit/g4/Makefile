# Makefile unit test host per STM32G4 (T06 + verifica SIL modello prova T02)
# SPDX-License-Identifier: GPL-3.0-or-later

CC      ?= cc
CFLAGS  := -std=c11 -Wall -Wextra -Werror -O2 -g \
           -I../../../firmware/common/inc \
           -I../../../firmware/stm32_g4/App/Inc \
           -I../../../firmware/stm32_g4/EmbeddedCoder/g4_safety_demo

SRCS    := test_g4_host.c \
           ../../../firmware/stm32_g4/App/Src/g4_sensors_math.c \
           ../../../firmware/stm32_g4/EmbeddedCoder/g4_safety_demo/g4_safety_demo.c

TARGET  := build/test_g4_host

.PHONY: all test clean

all: $(TARGET)

$(TARGET): $(SRCS)
	@mkdir -p build
	$(CC) $(CFLAGS) $(SRCS) -o $(TARGET)

test: $(TARGET)
	./$(TARGET)

clean:
	rm -rf build
