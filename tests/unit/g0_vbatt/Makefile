# Mini Rover STEVAL-ROBKIT1 - Prove su host della tensione dei motori letta dal G0
# SPDX-License-Identifier: GPL-3.0-or-later

CC       ?= cc
CPPCHECK ?= cppcheck
FW       := ../../../firmware
CFLAGS   := -std=c99 -pedantic -Wall -Wextra -Werror -Wconversion -Wsign-conversion -Wshadow -Wstrict-prototypes
CFLAGS   += -I$(FW)/stm32_g0/App/Inc

UNAME_S := $(shell uname -s)
ifeq ($(UNAME_S),Darwin)
  SDK_PATH := $(wildcard /Library/Developer/CommandLineTools/SDKs/MacOSX.sdk)
  ifneq ($(SDK_PATH),)
    CFLAGS += -isysroot $(SDK_PATH)
  endif
endif

SRCS := test_g0_vbatt.c \
        $(FW)/stm32_g0/App/Src/g0_vbatt.c

TARGET := build/test_g0_vbatt

.PHONY: all test misra clean

all: $(TARGET)

$(TARGET): $(SRCS) $(FW)/stm32_g0/App/Inc/g0_vbatt.h
	@mkdir -p build
	$(CC) $(CFLAGS) $(SRCS) -o $(TARGET)

test: $(TARGET)
	./$(TARGET)

misra:
	$(CPPCHECK) --addon=misra --std=c99 --enable=all --check-level=exhaustive \
		--error-exitcode=1 --inline-suppr \
		--suppress=missingIncludeSystem \
		--suppress=unusedFunction \
		--suppress=misra-c2012-8.7 \
		-I$(FW)/stm32_g0/App/Inc \
		$(FW)/stm32_g0/App/Src/g0_vbatt.c

clean:
	rm -rf build
