CC ?= cc
CFLAGS ?= -std=c11 -O2 -Wall -Wextra -Werror -pedantic

FIRMWARE_INC := ../firmware/traction_ecu/Core/Inc
SOURCES := test_firmware.c \
	../firmware/traction_ecu/Core/Src/traction_control.c \
	../firmware/traction_ecu/Core/Src/j1939_codec.c \
	../firmware/traction_ecu/Core/Src/hil_protocol.c \
	../firmware/traction_ecu/Core/Src/crash_detect.c

.PHONY: all clean test

all: test_firmware

test_firmware: $(SOURCES)
	$(CC) $(CFLAGS) -I$(FIRMWARE_INC) $(SOURCES) -lm -o $@

test: test_firmware
	./test_firmware

clean:
	$(RM) test_firmware
