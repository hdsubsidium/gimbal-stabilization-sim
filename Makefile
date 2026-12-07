CXX ?= c++
CXXFLAGS ?= -std=c++20 -O2 -Wall -Wextra -Wpedantic -Wshadow -Werror
CPPFLAGS ?= -Isrc -Itests
LDFLAGS ?=

BUILD_DIR := build
LIB_SRC := $(filter-out src/main.cpp,$(wildcard src/*.cpp))
TEST_SRC := $(filter-out tests/test_main.cpp,$(wildcard tests/test_*.cpp))
HEADERS := $(wildcard src/*.hpp) $(wildcard tests/*.hpp)
TEST_BIN := $(BUILD_DIR)/gimbal_tests
SIM_BIN := $(BUILD_DIR)/gimbal_sim

.PHONY: all test test-sanitize demo clean

all: $(SIM_BIN)

$(BUILD_DIR):
	mkdir -p $(BUILD_DIR)

$(TEST_BIN): $(LIB_SRC) $(TEST_SRC) tests/test_main.cpp $(HEADERS) | $(BUILD_DIR)
	$(CXX) $(CPPFLAGS) $(CXXFLAGS) $(LIB_SRC) $(TEST_SRC) tests/test_main.cpp $(LDFLAGS) -o $@

$(SIM_BIN): $(LIB_SRC) src/main.cpp $(HEADERS) | $(BUILD_DIR)
	$(CXX) $(CPPFLAGS) $(CXXFLAGS) $(LIB_SRC) src/main.cpp $(LDFLAGS) -o $@

test: $(TEST_BIN) $(SIM_BIN)
	./$(TEST_BIN)
	bash tests/cli_test.sh ./$(SIM_BIN)

test-sanitize:
	$(MAKE) clean
	$(MAKE) test CXXFLAGS="-std=c++20 -O1 -g -fsanitize=address,undefined -fno-omit-frame-pointer -Wall -Wextra -Wpedantic -Wshadow -Werror"

demo: $(SIM_BIN)
	./$(SIM_BIN) --duration 8 --seed 42 --output $(BUILD_DIR)/demo.csv
	@echo "CSV written to $(BUILD_DIR)/demo.csv"

clean:
	rm -rf $(BUILD_DIR)
