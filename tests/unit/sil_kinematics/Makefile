# Mini Rover STEVAL-ROBKIT1 - SIL Verification (rover_unicycle & rover_odometry)
# SPDX-License-Identifier: GPL-3.0-or-later

CC      ?= gcc
EC_DIR  := ../../../firmware/stm32_g0/EmbeddedCoder

CFLAGS  := -std=c99 -Wall -Wextra -Werror
CFLAGS  += -I. -I$(EC_DIR)/rover_unicycle -I$(EC_DIR)/rover_odometry
LDFLAGS := -lm

UNAME_S := $(shell uname -s)
ifeq ($(UNAME_S),Darwin)
  SDK_PATH := $(wildcard /Library/Developer/CommandLineTools/SDKs/MacOSX.sdk)
  ifneq ($(SDK_PATH),)
    CFLAGS += -isysroot $(SDK_PATH)
  endif
endif

SRCS := test_kinematics_sil.c \
        $(EC_DIR)/rover_unicycle/rover_unicycle.c \
        $(EC_DIR)/rover_odometry/rover_odometry.c

TARGET := build/test_kinematics_sil

.PHONY: all test misra clean

all: $(TARGET)

$(TARGET): $(SRCS) sil_vectors.h
	@mkdir -p build
	$(CC) $(CFLAGS) $(SRCS) -o $(TARGET) $(LDFLAGS)

test: $(TARGET)
	./$(TARGET)

misra:
	cppcheck --addon=misra --std=c99 --enable=all --check-level=exhaustive \
		--error-exitcode=1 --inline-suppr \
		--suppress=missingIncludeSystem \
		--suppress=misra-c2012-21.6 \
		--suppress=misra-c2012-8.9:sil_vectors.h \
		-I. -I$(EC_DIR)/rover_unicycle -I$(EC_DIR)/rover_odometry \
		test_kinematics_sil.c
	cppcheck --addon=misra --std=c99 --enable=style \
		--error-exitcode=1 \
		--suppress=missingIncludeSystem \
		--suppress=misra-c2012-8.7 \
		-I$(EC_DIR)/rover_unicycle \
		$(EC_DIR)/rover_unicycle/rover_unicycle.c
	cppcheck --addon=misra --std=c99 --enable=style \
		--error-exitcode=1 \
		--suppress=missingIncludeSystem \
		--suppress=misra-c2012-8.7 \
		-I$(EC_DIR)/rover_odometry \
		$(EC_DIR)/rover_odometry/rover_odometry.c

clean:
	rm -rf build
