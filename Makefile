# V2X Roadside Assistant (all C++). Build on the ZedBoard: needs libiio 0.x dev headers
#   sudo apt install libiio-dev
CXX      ?= g++
CXXFLAGS ?= -O3 -Wall -std=c++14
TARGET   := v2x_roadside
SRC      := src_cpp/main.cpp src_cpp/fmcomms_driver.cpp src_cpp/dsp_math.cpp \
	        src_cpp/signal_processor.cpp src_cpp/localization.cpp

.PHONY: all run clean

all:
	$(CXX) $(CXXFLAGS) -o $(TARGET) $(SRC) -liio -lm -pthread
	@echo "Built $(TARGET)"

run: all
	./$(TARGET)

clean:
	rm -f $(TARGET)
