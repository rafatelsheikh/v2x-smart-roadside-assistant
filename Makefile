# V2X Roadside Assistant - build on the ZedBoard (needs libiio 0.x dev headers: sudo apt install libiio-dev)
CXX      ?= g++
CXXFLAGS ?= -O3 -Wall -fPIC -std=c++14
TARGET   := libfmcomms_dsp.so
SRC      := src_cpp/fmcomms_driver.cpp src_cpp/dsp_math.cpp src_cpp/v2x_c_api.cpp

.PHONY: all run clean

all:
	$(CXX) $(CXXFLAGS) -shared -o $(TARGET) $(SRC) -liio -lm
	@echo "Built $(TARGET)"

run:
	python3 src_python/main.py

clean:
	rm -f $(TARGET)
