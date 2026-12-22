# Mini Rover STEVAL-ROBKIT1 - Prove su host del PID scritto a mano e del controllo delle ruote
# SPDX-License-Identifier: GPL-3.0-or-later

CC       ?= cc
CPPCHECK ?= cppcheck
FW       := ../../../firmware/stm32_g0
EC       := $(FW)/EmbeddedCoder
# -ffp-contract=off: niente FMA sull'host, come sul Cortex-M0+
CFLAGS   := -std=c99 -pedantic -Wall -Wextra -Werror -Wshadow -Wstrict-prototypes -Wdouble-promotion
CFLAGS   += -ffp-contract=off -O2 -I$(FW)/App/Inc -I../sil_g0_motor_ctrl
CFLAGS   += $(foreach m,g0_motor_ctrl g0_motor_driver rover_braking_ramps rover_unicycle,-I$(EC)/$(m))
LDFLAGS  := -lm

UNAME_S := $(shell uname -s)
ifeq ($(UNAME_S),Darwin)
  SDK_PATH := $(wildcard /Library/Developer/CommandLineTools/SDKs/MacOSX.sdk)
  ifneq ($(SDK_PATH),)
    CFLAGS += -isysroot $(SDK_PATH)
  endif
endif

CTRL := $(FW)/App/Src/pid_controller.c $(FW)/App/Src/g0_ruote.c
HDR  := $(FW)/App/Inc/pid_controller.h $(FW)/App/Inc/g0_ruote.h
GEN  := $(foreach m,g0_motor_ctrl g0_motor_driver rover_braking_ramps rover_unicycle,$(EC)/$(m)/$(m).c)

.PHONY: all test misra clean

all: build/test_pid_g0 build/sim_ruote

build/test_pid_g0: test_pid_g0.c $(CTRL) $(HDR) ../sil_g0_motor_ctrl/sil_vectors.h
	@mkdir -p build
	$(CC) $(CFLAGS) test_pid_g0.c $(CTRL) -o $@ $(LDFLAGS)

build/sim_ruote: sim_ruote.c $(CTRL) $(HDR) $(GEN)
	@mkdir -p build
	$(CC) $(CFLAGS) sim_ruote.c $(CTRL) $(GEN) -o $@ $(LDFLAGS)

test: all
	./build/sim_ruote
	./build/test_pid_g0

misra:
	$(CPPCHECK) --addon=misra --std=c99 --enable=all --check-level=exhaustive \
		--error-exitcode=1 --inline-suppr \
		--suppress=missingIncludeSystem \
		--suppress=unusedFunction \
		--suppress=misra-c2012-8.7 \
		-I$(FW)/App/Inc $(CTRL)

clean:
	rm -rf build
