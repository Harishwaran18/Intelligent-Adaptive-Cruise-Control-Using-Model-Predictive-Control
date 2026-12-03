# Convenience wrapper for the C++ reference port (CMake is the primary build).
CXX      ?= g++
CXXFLAGS ?= -std=c++17 -O2 -Wall -Wextra -Wpedantic -Iinclude

HEADERS = $(wildcard include/acc/*.hpp)

all: acc_sim test_golden

acc_sim: src/main.cpp $(HEADERS)
	$(CXX) $(CXXFLAGS) -o $@ src/main.cpp

test_golden: tests/test_golden.cpp $(HEADERS)
	$(CXX) $(CXXFLAGS) -o $@ tests/test_golden.cpp

test: test_golden
	./test_golden tests/golden/follow_constant.csv

clean:
	rm -f acc_sim test_golden

.PHONY: all test clean
