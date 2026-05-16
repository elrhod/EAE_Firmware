# -----------------------------------------------------------------------------
# File   : Makefile
# Author : Eduardo Rhod
# Date   : 2025-05
# Brief  : Build the EAE cooling loop simulation.
# -----------------------------------------------------------------------------
#
# Usage:
#   make        - build the binary
#   make run    - build and run
#   make clean  - remove build artifacts

CXX      := g++
CXXFLAGS := -std=c++17 -Wall -Wextra -Wpedantic -O2

TARGET   := cooling_loop
SRCS     := main.cpp controller.cpp pid.cpp
HDRS     := controller.h sensors.h actuators.h pid.h

$(TARGET): $(SRCS) $(HDRS)
	$(CXX) $(CXXFLAGS) -o $(TARGET) $(SRCS)

run: $(TARGET)
	./$(TARGET)

clean:
	rm -f $(TARGET)
