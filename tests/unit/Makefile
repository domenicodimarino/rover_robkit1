# Mini Rover STEVAL-ROBKIT1 - Host Unit Tests (firmware/common)
# SPDX-License-Identifier: GPL-3.0-or-later

CC      ?= gcc
CFLAGS  := -std=c99 -pedantic -Wall -Wextra -Werror -Wconversion -Wsign-conversion -Wshadow -Wstrict-prototypes
CFLAGS  += -I../../firmware/common/inc -I../../firmware/common/cantools

# Su macOS evita SDK beta incompatibili se presente MacOSX.sdk
UNAME_S := $(shell uname -s)
ifeq ($(UNAME_S),Darwin)
  SDK_PATH := $(wildcard /Library/Developer/CommandLineTools/SDKs/MacOSX.sdk)
  ifneq ($(SDK_PATH),)
    CFLAGS += -isysroot $(SDK_PATH)
  endif
endif

SRCS := test_rover_common.c \
        ../../firmware/common/src/rover_msg.c \
        ../../firmware/common/cantools/rover.c

MISRA_SRCS := ../../firmware/common/src/rover_msg.c

TARGET := build/test_rover_common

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
		--suppress=unusedFunction --suppress=staticFunction \
		--suppress=misra-c2012-2.3 --suppress=misra-c2012-2.4 \
		--suppress=misra-c2012-2.5 --suppress=misra-c2012-8.7 \
		-I../../firmware/common/inc \
		$(MISRA_SRCS)

clean:
	rm -rf build
