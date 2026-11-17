CXX ?= c++
CPPFLAGS += -Iinclude
CXXFLAGS ?= -O2 -g
CXXFLAGS += -std=c++17 -Wall -Wextra -Wpedantic
PYTHON ?= python3
SOURCES := $(wildcard src/*.cpp)
OBJECTS := $(patsubst src/%.cpp,build/%.o,$(SOURCES))

.PHONY: build run clean test test-local test-binaries test-mutations test-external
build: build/pendularm
build/pendularm: $(OBJECTS)
	$(CXX) $(CXXFLAGS) $(LDFLAGS) $^ $(LDLIBS) -o $@
build/%.o: src/%.cpp | build/.stamp
	$(CXX) $(CPPFLAGS) $(CXXFLAGS) -MMD -MP -c $< -o $@
build/.stamp:
	mkdir -p build
	touch $@
run: build
	./build/pendularm
build/test_json: local_tests/test_json.cpp build/json.o build/middleware.o | build/.stamp
	$(CXX) $(CPPFLAGS) $(CXXFLAGS) $(LDFLAGS) $^ $(LDLIBS) -o $@
build/test_numerics: local_tests/test_numerics.cpp build/expr.o build/integrators.o build/checkpoint.o build/middleware.o build/json.o | build/.stamp
	$(CXX) $(CPPFLAGS) $(CXXFLAGS) $(LDFLAGS) $^ $(LDLIBS) -o $@
build/test_dynamics: local_tests/test_dynamics.cpp build/arm_dynamics.o build/integrators.o | build/.stamp
	$(CXX) $(CPPFLAGS) $(CXXFLAGS) $(LDFLAGS) $^ $(LDLIBS) -o $@
build/test_pid: local_tests/test_pid.cpp build/pid.o | build/.stamp
	$(CXX) $(CPPFLAGS) $(CXXFLAGS) $(LDFLAGS) $^ $(LDLIBS) -o $@
build/test_kinematics: local_tests/test_kinematics.cpp build/ik_action.o build/kinematics.o build/arm_params.o build/middleware.o build/json.o | build/.stamp
	$(CXX) $(CPPFLAGS) $(CXXFLAGS) $(LDFLAGS) $^ $(LDLIBS) -o $@
build/test_contracts: local_tests/test_contracts.cpp local_tests/test_support.hpp build/arm_dynamics.o build/integrators.o build/pid.o build/kinematics.o build/ik_action.o build/arm_params.o build/middleware.o build/json.o | build/.stamp
	$(CXX) $(CPPFLAGS) $(CXXFLAGS) $(LDFLAGS) $(filter %.cpp %.o,$^) $(LDLIBS) -o $@
test-binaries: build build/test_json build/test_numerics build/test_dynamics build/test_pid build/test_kinematics build/test_contracts
test:
	@$(PYTHON) tests/run_tests.py
test-local:
	@$(PYTHON) local_tests/run_tests.py --make '$(MAKE)'
test-mutations:
	@$(PYTHON) local_tests/check_mutations.py --make '$(MAKE)'
test-external: test
clean:
	rm -f build/*.o build/*.d build/pendularm build/test_json build/test_numerics build/test_dynamics build/test_pid build/test_kinematics build/test_contracts build/.stamp
	rm -rf build/pendularm.dSYM build/test_json.dSYM build/test_numerics.dSYM build/test_dynamics.dSYM build/test_pid.dSYM build/test_kinematics.dSYM build/test_contracts.dSYM
-include $(OBJECTS:.o=.d)
