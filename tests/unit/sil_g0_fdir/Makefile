# Mini Rover STEVAL-ROBKIT1 - Verifica SIL di g0_fdir e prova in anello chiuso
# SPDX-License-Identifier: GPL-3.0-or-later

CC      ?= gcc
EC_DIR  := ../../../firmware/stm32_g0/EmbeddedCoder

# -ffp-contract=off: niente FMA sull'host, come sul Cortex-M0+
CFLAGS  := -std=c99 -Wall -Wextra -Werror -ffp-contract=off
CFLAGS  += -I. -I$(EC_DIR)
LDFLAGS := -lm

UNAME_S := $(shell uname -s)
ifeq ($(UNAME_S),Darwin)
  SDK_PATH := $(wildcard /Library/Developer/CommandLineTools/SDKs/MacOSX.sdk)
  ifneq ($(SDK_PATH),)
    CFLAGS += -isysroot $(SDK_PATH)
  endif
endif

MODELLI := g0_fdir g0_motor_ctrl g0_motor_driver rover_braking_ramps rover_unicycle
EC_SRCS := $(foreach m,$(MODELLI),$(EC_DIR)/$(m)/$(m).c)

SIL    := build/test_g0_fdir_sil
ANELLO := build/test_g0_fdir_anello

.PHONY: all test misra clean

all: $(SIL) $(ANELLO)

$(SIL): test_g0_fdir_sil.c $(EC_DIR)/g0_fdir/g0_fdir.c sil_vectors.h
	@mkdir -p build
	$(CC) $(CFLAGS) test_g0_fdir_sil.c $(EC_DIR)/g0_fdir/g0_fdir.c -o $@ $(LDFLAGS)

$(ANELLO): test_g0_fdir_anello.c $(EC_SRCS)
	@mkdir -p build
	$(CC) $(CFLAGS) test_g0_fdir_anello.c $(EC_SRCS) -o $@ $(LDFLAGS)

test: $(SIL) $(ANELLO)
	./$(SIL)
	./$(ANELLO)

# Un programma alla volta: le due prove hanno ognuna il suo main
MISRA := cppcheck --addon=misra --std=c99 --enable=all --check-level=exhaustive \
         --error-exitcode=1 --inline-suppr \
         --suppress=missingIncludeSystem \
         --suppress=misra-c2012-21.6 \
         --suppress=misra-c2012-8.9:sil_vectors.h \
         -I. -I$(EC_DIR)

misra:
	$(MISRA) test_g0_fdir_sil.c
	$(MISRA) test_g0_fdir_anello.c

clean:
	rm -rf build
