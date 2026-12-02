/**
 * Full On-Board Verification Suite for Project 2 (v2x-smart-roadside-assistant)
 *
 * Tests EVERY module and functionality in the repository directly on the
 * Zynq + FMCOMMS board WITHOUT requiring an antenna, RF cables, or live I/Q
 * capture from the air:
 *   1. fmcomms_driver.h/.cpp  -> Real AD9361 SPI/IIO control, tuning, gain
 *                                readback, DMA buffer allocation, move
 *                                semantics, and clean shutdown/re-init
 *                                (does NOT call iio_buffer_refill()).
 *   2. dsp_math.h/.cpp        -> Synthetic 12-bit AD9361 I/Q waveforms:
 *                                positive/negative tones, dBFS scaling,
 *                                DC/LO spike rejection (find_peak vs find_peak_ex),
 *                                and invalid-input guards.
 *   3. signal_processor.h/.cpp-> Bin width, DC-centered frequency conversion,
 *                                computeFsRefDbm() calibration round-trip,
 *                                calibratedPowerDbm(), and process() guards.
 *   4. localization.h/.cpp    -> Log-distance path-loss formula, multi-vehicle
 *                                persistent ID tracking, findVehicle(), and
 *                                trackVehicle() compatibility API.
 *   5. End-to-End Pipeline    -> Mirrors src/main.cpp using the REAL hardware
 *                                gain from FMCOMMSDriver::getRxGain() into
 *                                dsp_math -> SignalProcessor -> VehicleTracker.
 *
 * Build on the Zynq board (from the repo root directory):
 *   g++ -std=c++17 -O3 -Wall -Wextra -Iinclude \
 *       test_board_full.cpp \
 *       src/fmcomms_driver.cpp \
 *       src/dsp_math.cpp \
 *       src/signal_processor.cpp \
 *       src/localization.cpp \
 *       -o test_board_full -liio -lm
 *
 * Run on the Zynq board:
 *   sudo ./test_board_full
 */

#include <cmath>
#include <cstdint>
#include <cstdio>
#include <iostream>
#include <limits>
#include <string>
#include <utility>
#include <vector>

#include "dsp_math.h"
#include "fmcomms_driver.h"
#include "localization.h"
#include "signal_processor.h"

namespace {

constexpr double kPi = 3.14159265358979323846;

int g_passed = 0;
int g_failed = 0;

void check(bool cond, const char* name) {
    if (cond) {
        ++g_passed;
        std::printf("  [PASS] %s\n", name);
    } else {
        ++g_failed;
        std::printf("  [FAIL] %s\n", name);
    }
}

bool near(double a, double b, double tol) {
    return std::fabs(a - b) <= tol;
}

// Generates synthetic interleaved 16-bit I/Q samples matching AD9361 12-bit format
std::vector<short> makeToneIQ(int n,
                              double sample_rate_hz,
                              double tone_offset_hz,
                              double amplitude,
                              double dc_offset_i = 0.0,
                              double dc_offset_q = 0.0) {
    std::vector<short> iq(static_cast<std::size_t>(n) * 2, 0);
    for (int i = 0; i < n; ++i) {
        const double phase = 2.0 * kPi * tone_offset_hz * static_cast<double>(i) / sample_rate_hz;
        const double re = amplitude * std::cos(phase) + dc_offset_i;
        const double im = amplitude * std::sin(phase) + dc_offset_q;
        iq[2 * i]     = static_cast<short>(std::llround(re));
        iq[2 * i + 1] = static_cast<short>(std::llround(im));
    }
    return iq;
}

// ---------------------------------------------------------------------------
// 1. REAL HARDWARE TEST: fmcomms_driver.h / fmcomms_driver.cpp (No I/Q capture)
// ---------------------------------------------------------------------------
bool testFMCOMMSDriverHardware(double& out_applied_gain) {
    std::printf("\n=== [1/5] FMCOMMSDriver (Real Zynq + AD9361 Hardware, No Antenna/Capture) ===\n");

    v2x::FMCOMMSDriver driver;

    // 1a. Uninitialized safety checks
    check(!driver.isInitialized(), "Initially uninitialized");
    const PeakData uninit_peak = driver.captureAndProcess();
    check(uninit_peak.peak_index == -1 && near(uninit_peak.peak_magnitude, -200.0, 1e-3),
          "captureAndProcess() before init() safely returns {-1, -200.0f}");

    // 1b. Invalid parameter rejection (never touches hardware)
    check(!driver.init(0, 2400000LL, 40.0), "init() rejects center_freq == 0");
    check(!driver.init(5900000000LL, 0, 40.0), "init() rejects sample_rate == 0");
    check(!driver.init(5900000000LL, 2400000LL, 40.0, 0), "init() rejects sample_count == 0");
    check(!driver.init(5900000000LL, 2400000LL, 40.0, 4096, 0, -1), "init() rejects negative dc_guard");

    // 1c. Real AD9361 init (5.900 GHz V2X, 2.4 MSPS, 40 dB manual gain, auto RF BW, 4096 samples)
    constexpr long long kInitFc = 5900000000LL;
    constexpr long long kInitFs = 2400000LL;
    constexpr double    kInitGain = 40.0;
    constexpr int       kBufSize = 4096;
    constexpr int       kDcGuard = 8;

    const bool init_ok = driver.init(kInitFc, kInitFs, kInitGain, kBufSize, 0, kDcGuard);
    check(init_ok, "Real hardware init() succeeds on ad9361-phy & cf-ad9361-lpc");
    if (!init_ok) {
        std::printf("  [INFO] Skipping remaining hardware checks (did you run with sudo?)\n");
        return false;
    }

    check(driver.isInitialized(), "isInitialized() is true after init()");
    check(driver.getCenterFrequency() == kInitFc, "getCenterFrequency() matches 5.900 GHz");
    check(driver.getSampleRate() == kInitFs, "getSampleRate() matches 2.4 MSPS");
    check(driver.getRfBandwidth() == kInitFs, "rf_bandwidth=0 auto-matches sample_rate (2.4 MHz)");
    check(driver.getSampleCount() == kBufSize, "getSampleCount() matches 4096");
    check(driver.getDcGuard() == kDcGuard, "getDcGuard() matches 8");
    check(near(driver.getRxGain(), kInitGain, 1.5), "getRxGain() readback within AD9361 gain table step");

    // 1d. Live runtime reconfiguration on the AD9361 silicon
    check(driver.setCenterFrequency(5905000000LL) && driver.getCenterFrequency() == 5905000000LL,
          "setCenterFrequency(5.905 GHz) succeeds on AD9361 RX_LO");
    check(driver.setCenterFrequency(2412000000LL) && driver.getCenterFrequency() == 2412000000LL,
          "setCenterFrequency(2.412 GHz) succeeds on AD9361 RX_LO");
    check(driver.setCenterFrequency(kInitFc), "setCenterFrequency() restores 5.900 GHz");

    check(driver.setRfBandwidth(2000000LL) && driver.getRfBandwidth() == 2000000LL,
          "setRfBandwidth(2.0 MHz) succeeds on ad9361-phy");
    check(driver.setSampleRate(4000000LL) && driver.getSampleRate() == 4000000LL,
          "setSampleRate(4.0 MSPS) succeeds on ad9361-phy");
    check(driver.setSampleRate(kInitFs) && driver.setRfBandwidth(kInitFs),
          "Restores 2.4 MSPS sample rate & 2.4 MHz RF bandwidth");

    check(driver.setRxGain(25.0) && near(driver.getRxGain(), 25.0, 1.5),
          "setRxGain(25.0 dB) writes & reads back on AD9361");
    check(driver.setRxGain(kInitGain) && near(driver.getRxGain(), kInitGain, 1.5),
          "setRxGain(40.0 dB) restores manual gain");

    driver.setDcGuard(4);
    check(driver.getDcGuard() == 4, "setDcGuard(4) updates guard bins");
    driver.setDcGuard(-10);
    check(driver.getDcGuard() == 0, "setDcGuard(-10) clamps safely to 0");
    driver.setDcGuard(kDcGuard);

    // 1e. Move constructor & move assignment (ownership transfer without double-free)
    v2x::FMCOMMSDriver moved_driver(std::move(driver));
    check(!driver.isInitialized() && moved_driver.isInitialized(),
          "Move constructor transfers live IIO handles cleanly");

    v2x::FMCOMMSDriver assigned_driver;
    assigned_driver = std::move(moved_driver);
    check(!moved_driver.isInitialized() && assigned_driver.isInitialized(),
          "Move assignment transfers live IIO handles cleanly");

    out_applied_gain = assigned_driver.getRxGain();

    // 1f. Clean shutdown and immediate re-init (verifies no 'Device or resource busy' leak)
    assigned_driver.shutdown();
    check(!assigned_driver.isInitialized(), "shutdown() marks driver uninitialized");

    const bool reinit_ok = assigned_driver.init(kInitFc, kInitFs, kInitGain, kBufSize, 0, kDcGuard);
    check(reinit_ok, "Re-init() after shutdown() succeeds (DMA buffer cleanly released)");
    assigned_driver.shutdown();

    return reinit_ok;
}

// ---------------------------------------------------------------------------
// 2. DSP MATH TEST: dsp_math.h / dsp_math.cpp (Synthetic 12-bit I/Q)
// ---------------------------------------------------------------------------
void testDspMath() {
    std::printf("\n=== [2/5] dsp_math (FFT Peak Detection, dBFS & DC Guard) ===\n");

    constexpr int kN = 4096;
    constexpr double kFs = 2400000.0; // 2.4 MSPS (matches main.cpp default)

    // 2a. Invalid input handling
    std::vector<short> dummy(32, 0);
    check(find_peak(nullptr, kN).peak_index == -1, "find_peak(nullptr) returns {-1, -200}");
    check(find_peak(dummy.data(), 1000).peak_index == -1, "find_peak(non-power-of-2) rejected");
    check(find_peak(dummy.data(), 4).peak_index == -1, "find_peak(n < 8) rejected");
    check(find_peak_ex(dummy.data(), 16, -1).peak_index == -1, "find_peak_ex(dc_guard < 0) rejected");

    // 2b. Full-scale positive offset tone: +600 kHz -> bin 2048 + 1024 = 3072, ~0 dBFS
    auto iq_pos = makeToneIQ(kN, kFs, +600000.0, 2048.0);
    PeakData p_pos = find_peak(iq_pos.data(), kN);
    check(p_pos.peak_index == 3072, "Positive +600 kHz tone hits exact bin 3072");
    check(near(p_pos.peak_magnitude, 0.0, 0.15), "Full-scale (2048) tone measures ~0.0 dBFS");

    // 2c. Half-scale negative offset tone: -300 kHz -> bin 2048 - 512 = 1536, ~-6.02 dBFS
    auto iq_neg = makeToneIQ(kN, kFs, -300000.0, 1024.0);
    PeakData p_neg = find_peak(iq_neg.data(), kN);
    check(p_neg.peak_index == 1536, "Negative -300 kHz tone hits exact bin 1536");
    check(near(p_neg.peak_magnitude, -6.02, 0.15), "Half-scale (1024) tone measures ~-6.02 dBFS");

    // 2d. Strong AD9361 DC/LO leakage spike (+1800) + weaker vehicle tone (256 -> -18.06 dBFS)
    auto iq_dc = makeToneIQ(kN, kFs, +600000.0, 256.0, 1800.0, 0.0);
    PeakData p_no_guard = find_peak(iq_dc.data(), kN);
    PeakData p_guarded  = find_peak_ex(iq_dc.data(), kN, 8);
    check(p_no_guard.peak_index == 2048, "Without dc_guard, find_peak() locks onto DC bin 2048");
    check(p_guarded.peak_index == 3072, "With dc_guard=8, find_peak_ex() rejects DC and finds bin 3072");
    check(near(p_guarded.peak_magnitude, -18.06, 0.2), "Guarded peak magnitude matches -18.06 dBFS");
}

// ---------------------------------------------------------------------------
// 3. SIGNAL PROCESSOR TEST: signal_processor.h / signal_processor.cpp
// ---------------------------------------------------------------------------
void testSignalProcessor() {
    std::printf("\n=== [3/5] SignalProcessor (Frequency Conversion & RSSI Calibration) ===\n");

    constexpr long long kFc = 5900000000LL;
    constexpr long long kFs = 2400000LL;
    constexpr int       kN  = 4096;

    // 3a. Invalid construction check
    v2x::SignalProcessor invalid_sp(0, kN, 40.0, 0.0, 0.0);
    check(!invalid_sp.isValid() && near(invalid_sp.binWidthHz(), 0.0, 1e-9),
          "Invalid SignalProcessor (fs=0) reports isValid()==false");

    // 3b. Calibration helper round-trip: known -50 dBm tone gives -10 dBFS with 40 dB SDR + 15 dB PCB
    const double fs_ref = v2x::SignalProcessor::computeFsRefDbm(-50.0, -10.0, 40.0, 15.0);
    check(near(fs_ref, 15.0, 1e-6), "computeFsRefDbm() computes exact +15.0 dBm reference");

    v2x::SignalProcessor sp(kFs, kN, 40.0, 15.0, fs_ref);
    check(sp.isValid(), "Valid SignalProcessor reports isValid()==true");
    check(near(sp.binWidthHz(), 2400000.0 / 4096.0, 1e-6), "binWidthHz() == Fs / N (585.9375 Hz)");
    check(near(sp.offsetHz(2048), 0.0, 1e-6), "offsetHz(N/2) == 0 Hz");
    check(near(sp.offsetHz(3072), +600000.0, 1e-6), "offsetHz(3072) == +600 kHz");
    check(near(sp.calibratedPowerDbm(-10.0), -50.0, 1e-6),
          "calibratedPowerDbm(-10 dBFS) recovers exact -50.0 dBm");

    // 3c. process() valid and invalid PeakData
    v2x::Measurement m{};
    check(sp.process(PeakData{3072, -10.0f}, kFc, m), "process() succeeds on valid PeakData");
    check(near(m.frequency_hz, 5900600000.0, 1.0), "Measurement.frequency_hz == 5.9006 GHz");
    check(near(m.power_dbm, -50.0, 1e-4), "Measurement.power_dbm == -50.0 dBm");

    v2x::Measurement untouched{123.0, -45.0};
    check(!sp.process(PeakData{-1, -200.0f}, kFc, untouched) && near(untouched.frequency_hz, 123.0, 1e-9),
          "process() rejects driver error {-1, -200} and leaves Measurement untouched");
    check(!sp.process(PeakData{kN, -10.0f}, kFc, untouched),
          "process() rejects out-of-range bin index == N");
    check(!sp.process(PeakData{100, std::numeric_limits<float>::quiet_NaN()}, kFc, untouched),
          "process() rejects NaN magnitude");

    // 3d. Runtime gain setters
    sp.setSdrGainDb(30.0);
    sp.setPcbGainDb(10.0);
    sp.setFsRefDbm(10.0);
    check(near(sp.sdrGainDb(), 30.0, 1e-9) && near(sp.pcbGainDb(), 10.0, 1e-9) &&
          near(sp.fsRefDbm(), 10.0, 1e-9),
          "Runtime setters update SDR gain, PCB gain, and fs_ref_dbm");
    check(near(sp.calibratedPowerDbm(-20.0), -50.0, 1e-6),
          "calibratedPowerDbm() reflects updated gains");
}

// ---------------------------------------------------------------------------
// 4. LOCALIZATION TEST: localization.h / localization.cpp
// ---------------------------------------------------------------------------
void testLocalization() {
    std::printf("\n=== [4/5] VehicleTracker (Path-Loss Distance & Vehicle ID Tracking) ===\n");

    // Default: d0 = 1.0 m, Pr(d0) = -30.0 dBm, n = 2.0
    v2x::Tracker tracker(1.0, -30.0, 2.0); // also verifies 'using Tracker = VehicleTracker'

    check(near(tracker.localization(-30.0), 1.0, 1e-6), "Pr == -30 dBm -> distance == 1.0 m");
    check(near(tracker.Localization(-50.0), 10.0, 1e-6), "Pr == -50 dBm -> distance == 10.0 m (n=2)");
    check(near(tracker.localization(-70.0), 100.0, 1e-5), "Pr == -70 dBm -> distance == 100.0 m (n=2)");
    check(near(tracker.localization(std::numeric_limits<double>::quiet_NaN()), 0.0, 1e-9),
          "NaN power safely returns 0.0 m");

    // Multi-vehicle tracking by frequency
    v2x::TrackResult r1 = tracker.update(5900600000.0, -50.0, 1.0);
    v2x::TrackResult r2 = tracker.update(5901200000.0, -70.0, 1.5);
    v2x::TrackResult r1_again = tracker.update(5900600000.0, -30.0, 2.0);

    check(r1.vehicle_id == "VEH-1" && near(r1.distance_m, 10.0, 1e-5),
          "First vehicle assigned VEH-1 at 10.0 m");
    check(r2.vehicle_id == "VEH-2" && near(r2.distance_m, 100.0, 1e-4),
          "Second distinct frequency assigned VEH-2 at 100.0 m");
    check(r1_again.vehicle_id == "VEH-1" && near(r1_again.distance_m, 1.0, 1e-5),
          "Repeated frequency keeps persistent ID VEH-1 and updates distance to 1.0 m");
    check(tracker.vehicleCount() == 2, "vehicleCount() stays 2 after repeat detection");

    const v2x::Vehicle* found = tracker.findVehicle(5900600000.0);
    check(found != nullptr && found->id == "VEH-1" && near(found->distance, 1.0, 1e-5),
          "findVehicle() locates VEH-1 with synced distance field");
    check(tracker.findVehicle(5999000000.0) == nullptr, "findVehicle() returns nullptr for unknown freq");

    // Compatibility trackVehicle(MHz, dBm)
    v2x::VehicleTracker compat_tracker(1.0, -30.0, 2.0);
    const v2x::Vehicle& v = compat_tracker.trackVehicle(5905.0, -50.0);
    check(v.id == "VEH-1" && near(v.distance_m, 10.0, 1e-5),
          "trackVehicle(MHz, dBm) compatibility API works");
}

// ---------------------------------------------------------------------------
// 5. FULL END-TO-END PIPELINE (Mirrors src/main.cpp using real board gain)
// ---------------------------------------------------------------------------
void testEndToEndPipeline(double hardware_applied_gain) {
    std::printf("\n=== [5/5] End-to-End Pipeline Simulation (Mirrors src/main.cpp) ===\n");

    constexpr long long kFc = 5900000000LL;
    constexpr long long kFs = 2400000LL;
    constexpr int       kN  = 4096;
    constexpr int       kDcGuard = 8;
    constexpr double    kMinDbfs = -70.0;
    constexpr double    kPcbGain = 10.0;
    // Calibrate fs_ref_dbm so a -6.02 dBFS tone at (hardware_applied_gain + 10 dB) equals -50 dBm
    const double fs_ref_dbm = v2x::SignalProcessor::computeFsRefDbm(
        -50.0, -6.0206, hardware_applied_gain, kPcbGain);

    v2x::SignalProcessor sigproc(kFs, kN, hardware_applied_gain, kPcbGain, fs_ref_dbm);
    v2x::VehicleTracker tracker(1.0, -30.0, 2.0);

    // Scenario A: Quiet channel (below min_dbfs = -70 dBFS) -> "no vehicle detected"
    auto iq_quiet = makeToneIQ(kN, kFs, +300000.0, 0.0, 1200.0, 0.0); // DC spike only, no RF tone
    PeakData pk_quiet = find_peak_ex(iq_quiet.data(), kN, kDcGuard);
    check(pk_quiet.peak_magnitude < kMinDbfs,
          "Quiet scan (DC spike only) stays below min_dbfs (-70 dBFS) -> no vehicle");

    // Scenario B: Vehicle 1 at +600 kHz, amplitude 1024 (-6.02 dBFS -> -50 dBm -> 10.0 m)
    auto iq_v1_far = makeToneIQ(kN, kFs, +600000.0, 1024.0, 1500.0, 0.0);
    PeakData pk1 = find_peak_ex(iq_v1_far.data(), kN, kDcGuard);
    v2x::Measurement m1{};
    check(pk1.peak_magnitude >= kMinDbfs && sigproc.process(pk1, kFc, m1),
          "Scan 1: Vehicle 1 detected and calibrated");
    v2x::TrackResult t1 = tracker.update(m1.frequency_hz, m1.power_dbm, 1.0);
    std::printf("  [SIM] Scan 1 | ID=%s | f=%.4f MHz | Pr=%7.2f dBm | d=%7.2f m (idx=%d, %.2f dBFS)\n",
                t1.vehicle_id.c_str(), m1.frequency_hz / 1e6, m1.power_dbm, t1.distance_m,
                pk1.peak_index, pk1.peak_magnitude);
    check(t1.vehicle_id == "VEH-1" && near(m1.frequency_hz, 5900600000.0, 1.0) &&
          near(t1.distance_m, 10.0, 0.3),
          "Scan 1 output matches VEH-1 @ 5900.6000 MHz, ~10.0 m");

    // Scenario C: Vehicle 2 at -300 kHz, amplitude 102.4 (-26.02 dBFS -> -70 dBm -> 100.0 m)
    auto iq_v2 = makeToneIQ(kN, kFs, -300000.0, 102.4, 1500.0, 0.0);
    PeakData pk2 = find_peak_ex(iq_v2.data(), kN, kDcGuard);
    v2x::Measurement m2{};
    check(pk2.peak_magnitude >= kMinDbfs && sigproc.process(pk2, kFc, m2),
          "Scan 2: Vehicle 2 detected and calibrated");
    v2x::TrackResult t2 = tracker.update(m2.frequency_hz, m2.power_dbm, 2.0);
    std::printf("  [SIM] Scan 2 | ID=%s | f=%.4f MHz | Pr=%7.2f dBm | d=%7.2f m (idx=%d, %.2f dBFS)\n",
                t2.vehicle_id.c_str(), m2.frequency_hz / 1e6, m2.power_dbm, t2.distance_m,
                pk2.peak_index, pk2.peak_magnitude);
    check(t2.vehicle_id == "VEH-2" && near(m2.frequency_hz, 5899700000.0, 1.0) &&
          near(t2.distance_m, 100.0, 3.0),
          "Scan 2 output matches VEH-2 @ 5899.7000 MHz, ~100.0 m");

    // Scenario D: Vehicle 1 moves closer (+6 dB stronger: amplitude 2048 -> 0 dBFS -> -44 dBm -> ~5.0 m)
    auto iq_v1_near = makeToneIQ(kN, kFs, +600000.0, 2048.0, 1500.0, 0.0);
    PeakData pk3 = find_peak_ex(iq_v1_near.data(), kN, kDcGuard);
    v2x::Measurement m3{};
    check(sigproc.process(pk3, kFc, m3), "Scan 3: Vehicle 1 re-detected closer");
    v2x::TrackResult t3 = tracker.update(m3.frequency_hz, m3.power_dbm, 3.0);
    std::printf("  [SIM] Scan 3 | ID=%s | f=%.4f MHz | Pr=%7.2f dBm | d=%7.2f m (idx=%d, %.2f dBFS)\n",
                t3.vehicle_id.c_str(), m3.frequency_hz / 1e6, m3.power_dbm, t3.distance_m,
                pk3.peak_index, pk3.peak_magnitude);
    check(t3.vehicle_id == "VEH-1" && t3.distance_m < t1.distance_m && near(t3.distance_m, 5.0, 0.3),
          "Scan 3 keeps ID VEH-1 and shrinks distance from ~10.0 m to ~5.0 m");
}

} // namespace

int main() {
    std::printf("==================================================================\n");
    std::printf("  V2X Smart Roadside Assistant — Full On-Board Verification Suite\n");
    std::printf("==================================================================\n");

    double applied_gain = 40.0;
    testFMCOMMSDriverHardware(applied_gain);
    testDspMath();
    testSignalProcessor();
    testLocalization();
    testEndToEndPipeline(applied_gain);

    std::printf("\n==================================================================\n");
    std::printf("  SUMMARY: %d PASSED, %d FAILED\n", g_passed, g_failed);
    std::printf("==================================================================\n");

    return (g_failed == 0) ? 0 : 1;
}