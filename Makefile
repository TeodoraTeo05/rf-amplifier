CXX := g++
COMMON_FLAGS := -std=c++17 -Wall -Wextra -Werror -pedantic -Iinclude -g -O2
# Core firmware compiles strictly without exceptions or RTTI (embedded-ready)
FW_FLAGS := $(COMMON_FLAGS) -fno-exceptions -fno-rtti

BUILD_DIR := build

AMP_SRCS := \
	src/amp/amp_controller.cpp \
	src/amp/can_telemetry.cpp \
	src/amp/i2c_temp_sensor.cpp \
	src/amp/scpi_parser.cpp \
	src/amp/spi_adc_driver.cpp

SIM_SRCS := \
	src/sim/virtual_rf_bench.cpp

AMP_OBJS := $(patsubst src/%.cpp,$(BUILD_DIR)/%.o,$(AMP_SRCS))
SIM_OBJS := $(patsubst src/%.cpp,$(BUILD_DIR)/%.o,$(SIM_SRCS))

SIM_BIN := $(BUILD_DIR)/rf_amp_sim
TEST_BIN := $(BUILD_DIR)/rf_amp_tests

.PHONY: all test run clean

all: $(SIM_BIN) $(TEST_BIN)

$(BUILD_DIR)/amp/%.o: src/amp/%.cpp
	@mkdir -p $(dir $@)
	$(CXX) $(FW_FLAGS) -c $< -o $@

$(BUILD_DIR)/sim/%.o: src/sim/%.cpp
	@mkdir -p $(dir $@)
	$(CXX) $(COMMON_FLAGS) -c $< -o $@

$(BUILD_DIR)/main.o: src/main.cpp
	@mkdir -p $(dir $@)
	$(CXX) $(COMMON_FLAGS) -c $< -o $@

$(BUILD_DIR)/tests/test_suite.o: tests/test_suite.cpp
	@mkdir -p $(dir $@)
	$(CXX) $(COMMON_FLAGS) -c $< -o $@

$(SIM_BIN): $(AMP_OBJS) $(SIM_OBJS) $(BUILD_DIR)/main.o
	$(CXX) $(COMMON_FLAGS) $^ -o $@

$(TEST_BIN): $(AMP_OBJS) $(SIM_OBJS) $(BUILD_DIR)/tests/test_suite.o
	$(CXX) $(COMMON_FLAGS) $^ -o $@

test: $(TEST_BIN)
	./$(TEST_BIN)

run: $(SIM_BIN)
	./$(SIM_BIN) --demo

clean:
	rm -rf $(BUILD_DIR) rf_telemetry.csv
