CC ?= gcc
CFLAGS ?= -Wall -Wextra -O2 -include stddef.h -g
LDFLAGS ?= -lm

INCLUDES = -Iinclude -I../../Core/Inc

MOCK_SRCS = src/test_framework.c \
            src/mock_hal.c \
            src/mock_plant.c \
            src/test_tier1_features.c \
            src/test_tier2_boundaries.c \
            src/test_tier3_combinations.c \
            src/test_tier4_scenarios.c \
            src/test_runner.c

CORE_SRCS = ../../Core/Src/foc_control.c \
            ../../Core/Src/foc_math.c \
            ../../Core/Src/as5048a.c \
            ../../Core/Src/encoder_cal_store.c \
            ../../Core/Src/drv8353.c \
            ../../Core/Src/vesc_utils.c \
            ../../Core/Src/vesc_conf.c

MOCK_OBJS = $(MOCK_SRCS:%.c=build/%.o)
CORE_OBJS = $(CORE_SRCS:../../Core/Src/%.c=build/core/%.o)
OBJS = $(MOCK_OBJS) $(CORE_OBJS)

TARGET = build/test_runner

.PHONY: all test clean

all: $(TARGET)

$(TARGET): $(OBJS)
	@mkdir -p $(dir $@)
	$(CC) $(CFLAGS) $^ -o $@ $(LDFLAGS)
	@echo "Build complete: $@"

build/src/%.o: src/%.c
	@mkdir -p $(dir $@)
	$(CC) $(CFLAGS) $(INCLUDES) -c $< -o $@

build/core/%.o: ../../Core/Src/%.c
	@mkdir -p $(dir $@)
	$(CC) $(CFLAGS) $(INCLUDES) -c $< -o $@

test: $(TARGET)
	@./$(TARGET)

clean:
	rm -rf build ../Core
