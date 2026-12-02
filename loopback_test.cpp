/**
 * 5.5 GHz TX -> RX Loopback Verification & Calibration Tool
 * for Project 2 (v2x-smart-roadside-assistant) on Zynq + FMCOMMS (AD9361).
 *
 * Uses the FPGA's built-in DDS (cf-ad9361-dds-core-lpc) to transmit clean
 * single-sideband CW tones at 5.500 GHz, receives them through your real
 * FMCOMMSDriver -> dsp_math -> SignalProcessor -> VehicleTracker pipeline,
 * and checks:
 *   1. Positive offset frequency accuracy (+600 kHz -> 5500.6000 MHz)
 *   2. Negative offset frequency accuracy (-300 kHz -> 5499.7000 MHz)
 *   3. 10 dB power linearity check (TX -30 dB -> -40 dB, or DDS scale in digital mode)
 *   4. Optional --fs-ref-dbm calculation if you pass --known-dbm <dBm>
 *
 * SAFETY (Physical RF Cable Loopback):
 *   Connect TX1A -> [20-30 dB SMA attenuator] -> RX1A.
 *   Never connect TX1A directly to RX1A at 0 dB TX attenuation!
 *
 * Build on the Zynq board (from your repo root):
 *   g++ -std=c++17 -O3 -Wall -Wextra -Iinclude \
 *       loopback_test.cpp \
 *       src/fmcomms_driver.cpp \
 *       src/dsp_math.cpp \
 *       src/signal_processor.cpp \
 *       src/localization.cpp \
 *       -o loopback_test -liio -lm
 *
 * Run with physical RF loopback cable (+ attenuator):
 *   sudo ./loopback_test
 *
 * Run WITHOUT any cable (AD9361 internal digital loopback):
 *   sudo ./loopback_test --digital
 *
 * Optional flags:
 *   --tx-atten DB     Initial TX attenuation in dB (negative, default -30)
 *   --rx-gain DB      Manual RX gain in dB (default 20)
 *   --known-dbm DBM   True power entering RX1A (from spectrum analyzer / sig gen)
 *                     to print your calibrated --fs-ref-dbm constant
 */

#include <cmath>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <iostream>
#include <string>
#include <thread>
#include <chrono>

#include <iio.h>

#include "dsp_math.h"
#include "fmcomms_driver.h"
#include "localization.h"
#include "signal_processor.h"

namespace {

constexpr long long kCenterFreqHz = 5500000000LL; // 5.500 GHz
constexpr long long kSampleRateHz = 2400000LL;    // 2.4 MSPS (matches main.cpp)
constexpr long long kRfBwHz       = 2400000LL;    // 2.4 MHz
constexpr int       kFftSize      = 4096;
constexpr int       kDcGuard      = 8;

int g_passed = 0;
int g_failed = 0;

void check(bool cond, const char* msg) {
    if (cond) {
        ++g_passed;
        std::printf("  [PASS] %s\n", msg);
    } else {
        ++g_failed;
        std::printf("  [FAIL] %s\n", msg);
    }
}

bool near(double a, double b, double tol) {
    return std::fabs(a - b) <= tol;
}

// RAII controller for AD9361 TX + FPGA DDS (cf-ad9361-dds-core-lpc).
// Automatically mutes TX DDS and disables digital loopback on destruction.
class TxDdsController {
public:
    ~TxDdsController() { shutdown(); }

    bool init(long long tx_lo_hz, long long fs_hz, long long bw_hz,
              double tx_atten_db, bool digital_loopback) {
        ctx_ = iio_create_local_context();
        if (!ctx_) {
            std::fprintf(stderr, "[TxDDS] Failed to open local IIO context (run with sudo).\n");
            return false;
        }

        phy_ = iio_context_find_device(ctx_, "ad9361-phy");
        dds_ = iio_context_find_device(ctx_, "cf-ad9361-dds-core-lpc");
        if (!phy_ || !dds_) {
            std::fprintf(stderr, "[TxDDS] Missing ad9361-phy or cf-ad9361-dds-core-lpc.\n");
            shutdown();
            return false;
        }

        tx_phy_ch_ = iio_device_find_channel(phy_, "voltage0", true);
        tx_lo_ch_  = iio_device_find_channel(phy_, "altvoltage1", true); // TX_LO
        dds_i_     = iio_device_find_channel(dds_, "altvoltage0", true); // TX1_I_F1
        dds_q_     = iio_device_find_channel(dds_, "altvoltage2", true); // TX1_Q_F1
        if (!tx_phy_ch_ || !tx_lo_ch_ || !dds_i_ || !dds_q_) {
            std::fprintf(stderr, "[TxDDS] Could not locate TX PHY or DDS channels.\n");
            shutdown();
            return false;
        }

        // Clamp TX attenuation to safe negative range [-89.75, -10.0] dB
        if (tx_atten_db > -10.0) tx_atten_db = -10.0;
        if (tx_atten_db < -89.75) tx_atten_db = -89.75;

        // Configure TX LO, rate, bandwidth, and safe attenuation
        if (iio_channel_attr_write_longlong(tx_lo_ch_, "frequency", tx_lo_hz) < 0 ||
            iio_channel_attr_write_longlong(tx_phy_ch_, "sampling_frequency", fs_hz) < 0 ||
            iio_channel_attr_write_longlong(tx_phy_ch_, "rf_bandwidth", bw_hz) < 0 ||
            iio_channel_attr_write_double(tx_phy_ch_, "hardwaregain", tx_atten_db) < 0) {
            std::fprintf(stderr, "[TxDDS] Failed to configure AD9361 TX attributes.\n");
            shutdown();
            return false;
        }

        // Enable or disable internal digital loopback (0 = real RF cable, 1 = internal)
        digital_loopback_ = digital_loopback;
        if (iio_device_debug_attr_write_longlong(phy_, "loopback", digital_loopback ? 1 : 0) < 0) {
            std::fprintf(stderr, "[TxDDS] Warning: could not write ad9361-phy debug 'loopback'.\n");
        }

        // Mute secondary DDS tones (TX1_I_F2 / TX1_Q_F2) if present
        if (auto* f2_i = iio_device_find_channel(dds_, "altvoltage1", true))
            iio_channel_attr_write_double(f2_i, "scale", 0.0);
        if (auto* f2_q = iio_device_find_channel(dds_, "altvoltage3", true))
            iio_channel_attr_write_double(f2_q, "scale", 0.0);

        return true;
    }

    // Configures a clean single-sideband complex tone at signed offset_hz (+ or -)
    bool setTone(long long offset_hz, double scale) {
        if (!dds_i_ || !dds_q_) return false;
        const long long abs_freq = std::llabs(offset_hz);
        // +f: I = cos (90 deg = 90000 mdeg), Q = sin (0 deg)
        // -f: I = sin (0 deg), Q = cos (90 deg = 90000 mdeg)
        const long long phase_i = (offset_hz >= 0) ? 90000LL : 0LL;
        const long long phase_q = (offset_hz >= 0) ? 0LL : 90000LL;

        if (iio_channel_attr_write_longlong(dds_i_, "frequency", abs_freq) < 0 ||
            iio_channel_attr_write_longlong(dds_q_, "frequency", abs_freq) < 0 ||
            iio_channel_attr_write_longlong(dds_i_, "phase", phase_i) < 0 ||
            iio_channel_attr_write_longlong(dds_q_, "phase", phase_q) < 0 ||
            iio_channel_attr_write_double(dds_i_, "scale", scale) < 0 ||
            iio_channel_attr_write_double(dds_q_, "scale", scale) < 0 ||
            iio_channel_attr_write_longlong(dds_i_, "raw", 1) < 0 ||
            iio_channel_attr_write_longlong(dds_q_, "raw", 1) < 0) {
            return false;
        }
        return true;
    }

    bool setTxAttenuation(double tx_atten_db) {
        if (!tx_phy_ch_) return false;
        if (tx_atten_db > -10.0) tx_atten_db = -10.0;
        if (tx_atten_db < -89.75) tx_atten_db = -89.75;
        return iio_channel_attr_write_double(tx_phy_ch_, "hardwaregain", tx_atten_db) == 0;
    }

    void shutdown() {
        if (dds_i_) {
            iio_channel_attr_write_double(dds_i_, "scale", 0.0);
            iio_channel_attr_write_longlong(dds_i_, "raw", 0);
        }
        if (dds_q_) {
            iio_channel_attr_write_double(dds_q_, "scale", 0.0);
            iio_channel_attr_write_longlong(dds_q_, "raw", 0);
        }
        if (phy_ && digital_loopback_) {
            iio_device_debug_attr_write_longlong(phy_, "loopback", 0);
            digital_loopback_ = false;
        }
        if (ctx_) {
            iio_context_destroy(ctx_);
            ctx_ = nullptr;
        }
        phy_ = dds_ = nullptr;
        tx_phy_ch_ = tx_lo_ch_ = dds_i_ = dds_q_ = nullptr;
    }

private:
    struct iio_context* ctx_ = nullptr;
    struct iio_device* phy_ = nullptr;
    struct iio_device* dds_ = nullptr;
    struct iio_channel* tx_phy_ch_ = nullptr;
    struct iio_channel* tx_lo_ch_ = nullptr;
    struct iio_channel* dds_i_ = nullptr;
    struct iio_channel* dds_q_ = nullptr;
    bool digital_loopback_ = false;
};

// Flush all queued Linux libiio kernel DMA buffers (default queue depth = 4)
// after a TX frequency/power change so we never read stale samples from the previous step.
PeakData settledCapture(v2x::FMCOMMSDriver& driver) {
    std::this_thread::sleep_for(std::chrono::milliseconds(80));
    for (int i = 0; i < 6; ++i) {
        driver.captureAndProcess();
    }
    return driver.captureAndProcess();
}

} // namespace

int main(int argc, char* argv[]) {
    bool digital_mode = false;
    double tx_atten_db = -30.0;
    double rx_gain_db = 20.0;
    bool has_known_dbm = false;
    double known_dbm = 0.0;

    for (int i = 1; i < argc; ++i) {
        const std::string a = argv[i];
        if (a == "--digital") {
            digital_mode = true;
        } else if (a == "--tx-atten" && i + 1 < argc) {
            tx_atten_db = std::atof(argv[++i]);
        } else if (a == "--rx-gain" && i + 1 < argc) {
            rx_gain_db = std::atof(argv[++i]);
        } else if (a == "--known-dbm" && i + 1 < argc) {
            has_known_dbm = true;
            known_dbm = std::atof(argv[++i]);
        } else {
            std::printf("Usage: sudo %s [--digital] [--tx-atten -30] [--rx-gain 20] [--known-dbm -50]\n", argv[0]);
            return 2;
        }
    }

    std::printf("==================================================================\n");
    std::printf("  5.5 GHz TX -> RX Loopback Test (%s)\n",
                digital_mode ? "INTERNAL DIGITAL LOOPBACK" : "PHYSICAL RF CABLE LOOPBACK");
    std::printf("==================================================================\n");
    std::printf("Center Freq: %.3f GHz | Fs: %.2f MSPS | TX Atten: %.1f dB | RX Gain: %.1f dB\n\n",
                kCenterFreqHz / 1e9, kSampleRateHz / 1e6, tx_atten_db, rx_gain_db);

    // 1. Initialize your real RX driver first
    v2x::FMCOMMSDriver rx_driver;
    if (!rx_driver.init(kCenterFreqHz, kSampleRateHz, rx_gain_db, kFftSize, kRfBwHz, kDcGuard)) {
        std::fprintf(stderr, "ERROR: FMCOMMSDriver::init() failed. Run with sudo.\n");
        return 1;
    }

    // 2. Initialize TX DDS at the same 5.5 GHz LO
    TxDdsController tx;
    if (!tx.init(kCenterFreqHz, kSampleRateHz, kRfBwHz, tx_atten_db, digital_mode)) {
        return 1;
    }

    const double applied_rx_gain = rx_driver.getRxGain();
    v2x::SignalProcessor sigproc(kSampleRateHz, kFftSize, applied_rx_gain, 0.0, 0.0);
    v2x::VehicleTracker tracker(1.0, -30.0, 2.0);
    const double freq_tol_hz = 2.0 * sigproc.binWidthHz(); // +/- 2 FFT bins (~1.2 kHz)

    // --- TEST 1: +600 kHz offset -> 5500.6000 MHz ---
    std::printf("[Test 1] Transmitting +600 kHz tone (expected 5500.6000 MHz)...\n");
    check(tx.setTone(+600000LL, 0.25), "TX DDS enabled at +600 kHz, scale=0.25");
    PeakData pk1 = settledCapture(rx_driver);
    v2x::Measurement m1{};
    const bool ok1 = sigproc.process(pk1, kCenterFreqHz, m1);
    std::printf("         Detected: bin=%d | f=%.4f MHz | raw=%.2f dBFS\n",
                pk1.peak_index, m1.frequency_hz / 1e6, pk1.peak_magnitude);
    check(ok1 && near(m1.frequency_hz, 5500600000.0, freq_tol_hz),
          "Received frequency matches 5500.6000 MHz within +/-2 bins");
    check(pk1.peak_magnitude > -65.0f && pk1.peak_magnitude < -1.0f,
          "Signal is strong and NOT clipping/saturating (-65 to -1 dBFS)");

    // --- TEST 2: -300 kHz offset -> 5499.7000 MHz ---
    std::printf("\n[Test 2] Retuning TX to -300 kHz tone (expected 5499.7000 MHz)...\n");
    check(tx.setTone(-300000LL, 0.25), "TX DDS retuned to -300 kHz, scale=0.25");
    PeakData pk2 = settledCapture(rx_driver);
    v2x::Measurement m2{};
    const bool ok2 = sigproc.process(pk2, kCenterFreqHz, m2);
    std::printf("         Detected: bin=%d | f=%.4f MHz | raw=%.2f dBFS\n",
                pk2.peak_index, m2.frequency_hz / 1e6, pk2.peak_magnitude);
    check(ok2 && near(m2.frequency_hz, 5499700000.0, freq_tol_hz),
          "Received frequency matches 5499.7000 MHz within +/-2 bins");

    // --- TEST 3: 10 dB Power Linearity & Distance Scaling ---
    std::printf("\n[Test 3] Dropping TX power by 10.0 dB to check linearity & distance scaling...\n");
    bool step_ok = false;
    if (digital_mode) {
        // Digital loopback bypasses analog TX attenuator -> drop DDS scale by 10 dB (0.25 / sqrt(10) = 0.07906)
        step_ok = tx.setTone(+600000LL, 0.07906);
    } else {
        // Physical RF cable -> drop analog TX hardwaregain by 10 dB
        step_ok = tx.setTone(+600000LL, 0.25) && tx.setTxAttenuation(tx_atten_db - 10.0);
    }
    check(step_ok, "Applied -10 dB TX power step at +600 kHz");

    PeakData pk3 = settledCapture(rx_driver);
    v2x::Measurement m3{};
    sigproc.process(pk3, kCenterFreqHz, m3);
    const double delta_db = static_cast<double>(pk1.peak_magnitude) - static_cast<double>(pk3.peak_magnitude);
    std::printf("         Before: %.2f dBFS | After (-10 dB): %.2f dBFS | Measured Drop: %.2f dB\n",
                pk1.peak_magnitude, pk3.peak_magnitude, delta_db);
    check(near(delta_db, 10.0, 1.5), "Measured power drop matches 10.0 dB (+/-1.5 dB)");

    // Check VehicleTracker distance grows when power drops by 10 dB (~3.16x farther for n=2)
    const v2x::TrackResult t_near = tracker.update(m1.frequency_hz, m1.power_dbm, 1.0);
    const v2x::TrackResult t_far  = tracker.update(m3.frequency_hz, m3.power_dbm, 2.0);
    std::printf("         Tracker: %s moved %.2f m -> %.2f m (ratio %.2fx, expected ~3.16x)\n",
                t_far.vehicle_id.c_str(), t_near.distance_m, t_far.distance_m,
                (t_near.distance_m > 0.0) ? (t_far.distance_m / t_near.distance_m) : 0.0);
    check(t_far.distance_m > t_near.distance_m * 2.5,
          "VehicleTracker distance increases appropriately after -10 dB drop");

    // Optional absolute calibration printout
    if (has_known_dbm) {
        const double fs_ref = v2x::SignalProcessor::computeFsRefDbm(
            known_dbm, static_cast<double>(pk1.peak_magnitude), applied_rx_gain, 0.0);
        std::printf("\n[Calibration] For known_dbm=%.2f dBm at RX1A (raw=%.2f dBFS, rx_gain=%.1f dB):\n",
                    known_dbm, pk1.peak_magnitude, applied_rx_gain);
        std::printf("              Use --fs-ref-dbm %.2f with ./v2x_roadside\n", fs_ref);
    }

    // Mute TX and release RX cleanly
    tx.shutdown();
    rx_driver.shutdown();

    std::printf("\n==================================================================\n");
    std::printf("  LOOPBACK SUMMARY: %d PASSED, %d FAILED\n", g_passed, g_failed);
    std::printf("==================================================================\n");
    return (g_failed == 0) ? 0 : 1;
}