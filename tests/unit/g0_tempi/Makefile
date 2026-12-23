# Mini Rover STEVAL-ROBKIT1 - Prove su host dei conti sui tempi del G0
# SPDX-License-Identifier: GPL-3.0-or-later

CC       ?= cc
CPPCHECK ?= cppcheck
FW       := ../../../firmware/stm32_g0
CFLAGS   := -std=c99 -pedantic -Wall -Wextra -Werror -Wshadow -Wstrict-prototypes -Wconversion
CFLAGS   += -O2 -I$(FW)/App/Inc

UNAME_S := $(shell uname -s)
ifeq ($(UNAME_S),Darwin)
  SDK_PATH := $(wildcard /Library/Developer/CommandLineTools/SDKs/MacOSX.sdk)
  ifneq ($(SDK_PATH),)
    CFLAGS += -isysroot $(SDK_PATH)
  endif
endif

SRC := $(FW)/App/Src/g0_tempi.c
HDR := $(FW)/App/Inc/g0_tempi.h

.PHONY: all test misra clean

all: build/test_g0_tempi

build/test_g0_tempi: test_g0_tempi.c $(SRC) $(HDR)
	@mkdir -p build
	$(CC) $(CFLAGS) test_g0_tempi.c $(SRC) -o $@

test: all
	./build/test_g0_tempi

misra:
	$(CPPCHECK) --addon=misra --std=c99 --enable=all --check-level=exhaustive \
		--error-exitcode=1 --inline-suppr \
		--suppress=missingIncludeSystem \
		--suppress=unusedFunction \
		--suppress=misra-c2012-8.7 \
		-I$(FW)/App/Inc $(SRC)

clean:
	rm -rf build
