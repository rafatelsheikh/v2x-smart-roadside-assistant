# V2X Roadside Assistant (all C++). Build on the ZedBoard: needs libiio 0.x dev headers
#   sudo apt install libiio-dev
CXX      ?= g++
CXXFLAGS ?= -O3 -Wall -std=c++17
TARGET   := v2x_roadside
INCLUDES := -Iinclude
SRC      := src/main.cpp src/fmcomms_driver.cpp src/dsp_math.cpp \
	        src/signal_processor.cpp src/localization.cpp

.PHONY: all run clean

all:
	$(CXX) $(CXXFLAGS) $(INCLUDES) -o $(TARGET) $(SRC) -liio -lm -pthread
	@echo "Built $(TARGET)"

run: all
	sudo ./$(TARGET)

clean:
	rm -f $(TARGET)
