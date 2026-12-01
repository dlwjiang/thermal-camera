CC      ?= clang
CFLAGS  := -std=c11 -O2 -Wall -Wextra -Werror \
           -I../firmware/main -Istubs
LDFLAGS := -lm

BUILD_DIR := build
BIN       := $(BUILD_DIR)/test_thermal_dsp
SRCS      := test_thermal_dsp.c \
             ../firmware/main/thermal_dsp.c \
             ../firmware/main/hud_render.c

.PHONY: all test clean

all: test

$(BIN): $(SRCS) ../firmware/main/thermal_dsp.h ../firmware/main/hud_render.h
	@mkdir -p $(BUILD_DIR)
	$(CC) $(CFLAGS) $(SRCS) -o $(BIN) $(LDFLAGS)

test: $(BIN)
	./$(BIN)

clean:
	rm -rf $(BUILD_DIR)
