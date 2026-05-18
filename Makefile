# Build both C++ programs.
#
# Usage:
#   make          # build motor_test and encoder_test
#   make clean    # remove binaries
#
# Run targets assume pigpiod is running; see README.md for setup.

CXX      = g++
CXXFLAGS = -O2 -Wall -std=c++17
LDFLAGS  = -lpigpio -lpthread

SRC_DIR  = src

all: motor_test encoder_test

motor_test: $(SRC_DIR)/motor_test.cpp
	$(CXX) $(CXXFLAGS) $< -o $@ $(LDFLAGS)

encoder_test: $(SRC_DIR)/encoder.cpp
	$(CXX) $(CXXFLAGS) $< -o $@ $(LDFLAGS)

clean:
	rm -f motor_test encoder_test

.PHONY: all clean
