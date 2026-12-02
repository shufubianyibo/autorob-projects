.PHONY: build run demo viewer rx200 test-rx200 test-rx200-wire clean test mutation-test test-grader
CXX ?= g++
CXXFLAGS ?= -std=c++20 -O2 -Wall -Wextra -Wpedantic
PYTHON ?= python3
PUGIXML := third_party/pugixml
SOURCES := src/main.cpp src/json.cpp src/middleware.cpp src/gateway.cpp src/param_server.cpp src/robot.cpp src/transforms.cpp src/robot_state_publisher.cpp src/robot_world_state_publisher.cpp $(PUGIXML)/pugixml.cpp
build: main build/urdf_example
main: $(SOURCES) $(wildcard include/*.hpp) $(PUGIXML)/pugixml.hpp $(PUGIXML)/pugiconfig.hpp
	$(CXX) $(CXXFLAGS) -Iinclude -I$(PUGIXML) -o $@ $(SOURCES)
build/urdf_example: src/urdf_example.cpp $(PUGIXML)/pugixml.cpp $(PUGIXML)/pugixml.hpp $(PUGIXML)/pugiconfig.hpp
	mkdir -p build
	$(CXX) $(CXXFLAGS) -I$(PUGIXML) -o $@ src/urdf_example.cpp $(PUGIXML)/pugixml.cpp
run: main
	./main
build/test_robot: test_support/test_robot.cpp src/robot.cpp include/robot.hpp $(PUGIXML)/pugixml.cpp $(PUGIXML)/pugixml.hpp $(PUGIXML)/pugiconfig.hpp
	mkdir -p build
	$(CXX) $(CXXFLAGS) -Iinclude -I$(PUGIXML) -o $@ test_support/test_robot.cpp src/robot.cpp $(PUGIXML)/pugixml.cpp
test:
	@$(PYTHON) tests/run_tests.py
test-grader: build
	@$(PYTHON) test_support/check_grader.py
mutation-test:
	@$(PYTHON) test_support/mutation_check.py
demo: build
	$(PYTHON) scripts/demo.py
viewer:
	$(PYTHON) scripts/viewer.py
rx200:
	PYTHON="$(PYTHON)" bash scripts/launch_rx200.bash
test-rx200: build
	$(PYTHON) -m unittest discover -s test_support -p test_rx200.py -v
test-rx200-wire: build
	$(PYTHON) test_support/rx200_wire_check.py
clean:
	rm -rf main build scripts/__pycache__ test_support/__pycache__ tests/__pycache__
