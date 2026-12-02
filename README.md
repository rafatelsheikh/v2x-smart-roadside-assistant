# v2x-smart-roadside-assistant
v2x smart roadside assistant using zc706 and fmcomms3

## test_board_full.cpp run
g++ -std=c++17 -O3 -Wall -Wextra -Iinclude \
    test_board_full.cpp \
    src/fmcomms_driver.cpp \
    src/dsp_math.cpp \
    src/signal_processor.cpp \
    src/localization.cpp \
    -o test_board_full -liio -lm

sudo ./test_board_full

## loopback_test.cpp run
g++ -std=c++17 -O3 -Wall -Wextra -Iinclude \
    loopback_test.cpp \
    src/fmcomms_driver.cpp \
    src/dsp_math.cpp \
    src/signal_processor.cpp \
    src/localization.cpp \
    -o loopback_test -liio -lm

### Option A: Test RIGHT NOW with NO cable (AD9361 internal digital loopback)
sudo ./loopback_test --digital

### Option B: Test with a physical RF cable (TX1A -> 20-30 dB attenuator -> RX1A)
sudo ./loopback_test

### Option C: Physical loopback + auto-compute --fs-ref-dbm once you know the true dBm entering RX1A
sudo ./loopback_test --tx-atten -30 --rx-gain 20 --known-dbm -50