CXX ?= c++

CPPFLAGS := -Iinclude
CXXFLAGS := -std=c++17 -O2 -Wall -Wextra -Wpedantic -MMD -MP -pthread
LDFLAGS :=
LDLIBS := -pthread

BUILD_DIR := build
OBJ_DIR := $(BUILD_DIR)/obj
BIN_DIR := $(BUILD_DIR)/bin

RUNTIME_SOURCES := src/main.cpp src/hub.cpp src/rosbridge_server.cpp src/middleware/json.cpp src/heap_sort_node.cpp src/map.cpp src/astar_node.cpp
MAP_SOURCE := src/map_publisher.cpp

RUNTIME_OBJECTS := $(RUNTIME_SOURCES:src/%.cpp=$(OBJ_DIR)/%.o)
MAP_OBJECT := $(MAP_SOURCE:src/%.cpp=$(OBJ_DIR)/%.o)
RUNTIME := $(BIN_DIR)/autorob_runtime
MAP_PUBLISHER := $(BIN_DIR)/map_publisher
TARGETS := $(RUNTIME) $(MAP_PUBLISHER)
DEPENDENCIES := $(RUNTIME_OBJECTS:.o=.d) $(MAP_OBJECT:.o=.d)

.DEFAULT_GOAL := build
.PHONY: build run map test test-exploration test-mutations submission clean help
.SECONDARY: $(RUNTIME_OBJECTS) $(MAP_OBJECT)

# Compiles the runtime and the external one-shot map client.
# It never starts the runtime or accesses the network.
build: $(TARGETS)

$(RUNTIME): $(RUNTIME_OBJECTS) | $(BIN_DIR)
	$(CXX) $(LDFLAGS) $^ $(LDLIBS) -o $@

$(MAP_PUBLISHER): $(MAP_OBJECT) | $(BIN_DIR)
	$(CXX) $(LDFLAGS) $^ $(LDLIBS) -o $@

$(OBJ_DIR)/%.o: src/%.cpp Makefile | $(OBJ_DIR)
	@mkdir -p $(dir $@)
	$(CXX) $(CPPFLAGS) $(CXXFLAGS) -c $< -o $@

$(OBJ_DIR) $(BIN_DIR):
	mkdir -p $@

# The script validates the binary then execs it into the foreground process group.
run: build
	sh scripts/run.sh ./$(RUNTIME)

# This target remains an external one-shot client and never starts a runtime.
map: $(MAP_PUBLISHER)
	./$(MAP_PUBLISHER)

# Test runner captures build/runtime diagnostics; stdout contains only results.
test:
	@python3 local_tests/run_tests.py

test-mutations:
	@python3 local_tests/test_mutations.py

test-exploration:
	@python3 -m unittest discover -s local_tests -p 'test_mbot_explore.py' -v

# Source-only archive; no runtime or build is started.
submission:
	@python3 scripts/package_submission.py

clean:
	rm -rf $(BUILD_DIR)

help:
	@printf '%s\n' \
	  'make build  Compile the C++ runtime offline; does not run it.' \
	  'make run    Start the complete runtime in the foreground on 127.0.0.1:9095.' \
	  'make map    Publish one map to the running runtime.' \
	  'make test   Run named course contract tests; logs in build/test-results.' \
	  'make test-mutations  Verify tests catch representative bugs in a scratch copy.' \
	  'make submission  Create submission.tar.gz with one project root.' \
	  'make clean  Remove generated build artifacts.'

-include $(DEPENDENCIES)
