CXX ?= g++
CXXFLAGS := -std=c++17 -Wall -Wextra -Werror -O2 -Iinclude

.PHONY: all test clean

all: build/ur10_linear_demo

build/ur10_linear_demo: src/kinematics.cpp src/demo_main.cpp include/ur10/kinematics.hpp
	@mkdir -p build
	$(CXX) $(CXXFLAGS) src/kinematics.cpp src/demo_main.cpp -o $@

build/test_ur10: src/kinematics.cpp tests/test_ur10_linear.cpp include/ur10/kinematics.hpp
	@mkdir -p build
	$(CXX) $(CXXFLAGS) src/kinematics.cpp tests/test_ur10_linear.cpp -o $@

test: build/test_ur10
	./build/test_ur10

clean:
	rm -rf build
