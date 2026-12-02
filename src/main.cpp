// main.cpp  (Task 5 - orchestration, Tarek)
// Cognitive V2X Roadside Assistant: capture -> DSP peak -> calibrate -> track -> print log.
#include <chrono>
#include <csignal>
#include <cstdio>
#include <cstdlib>
#include <cmath>
#include <cstring>
#include <ctime>
#include <fstream>
#include <string>
#include <thread>

#include "dsp_math.h"
#include "fmcomms_driver.h"
#include "localization.h"
#include "signal_processor.h"

namespace {

volatile std::sig_atomic_t g_stop = 0;
void onSigint(int) { g_stop = 1; }

struct Options {
    std::string uri;                    // "" = local libiio on the ZedBoard, or ip:x.x.x.x
    long long fc = 5500000000LL;        // center frequency Hz
    long long fs = 2400000LL;           // sample rate Hz
    long long bw = 0;                   // RF bandwidth Hz (0 = same as fs)
    double gain = 40.0;                 // SDR RX gain dB (manual mode)
    int buffer = 4096;                  // complex samples per scan (power of 2)
    int dc_guard = 8;                   // bins around DC ignored by peak search
    double min_dbfs = -70.0;            // peaks below this = no vehicle
    double pcb_gain = 0.0;              // PCB front-end gain dB (from HW team)
    double fs_ref_dbm = 0.0;            // calibration: dBm of full scale at 0 dB gain
    double interval = 0.5;              // seconds between scans
    int count = 0;                      // number of scans, 0 = forever
    bool verbose = false;
};

void usage(const char* prog) {
    std::printf(
        "Usage: %s [options]\n"
        "  --uri STR        libiio URI ('' = local on ZedBoard, or ip:x.x.x.x)\n"
        "  --fc HZ          center frequency            (default 6000000000)\n"
        "  --fs HZ          sample rate                 (default 2400000)\n"
        "  --bw HZ          RF bandwidth, 0 = fs        (default 0)\n"
        "  --gain DB        SDR RX gain                 (default 40)\n"
        "  --buffer N       samples per scan, power of 2 (default 4096)\n"
        "  --dc-guard N     bins around DC to ignore    (default 8)\n"
        "  --min-dbfs DB    below this = no vehicle     (default -70)\n"
        "  --pcb-gain DB    PCB front-end gain          (default 0)\n"
        "  --fs-ref-dbm DB  calibration constant        (default 0, MUST be calibrated)\n"
        "  --interval SEC   seconds between scans       (default 0.5)\n"
        "  --count N        number of scans, 0=forever  (default 0)\n"
        "  --verbose        also print raw index and dBFS\n", prog);
}

bool parseArgs(int argc, char** argv, Options& o) {
    for (int i = 1; i < argc; ++i) {
        const std::string a = argv[i];
        auto next = [&](const char*& v) { if (i + 1 >= argc) return false; v = argv[++i]; return true; };
        const char* v = nullptr;
        if      (a == "--verbose")                       o.verbose = true;
        else if (a == "--help" || a == "-h")             return false;
        else if (a == "--uri"        && next(v))         o.uri = v;
        else if (a == "--fc"         && next(v))         o.fc = std::atoll(v);
        else if (a == "--fs"         && next(v))         o.fs = std::atoll(v);
        else if (a == "--bw"         && next(v))         o.bw = std::atoll(v);
        else if (a == "--gain"       && next(v))         o.gain = std::atof(v);
        else if (a == "--buffer"     && next(v))         o.buffer = std::atoi(v);
        else if (a == "--dc-guard"   && next(v))         o.dc_guard = std::atoi(v);
        else if (a == "--min-dbfs"   && next(v))         o.min_dbfs = std::atof(v);
        else if (a == "--pcb-gain"   && next(v))         o.pcb_gain = std::atof(v);
        else if (a == "--fs-ref-dbm" && next(v))         o.fs_ref_dbm = std::atof(v);
        else if (a == "--interval"   && next(v))         o.interval = std::atof(v);
        else if (a == "--count"      && next(v))         o.count = std::atoi(v);
        else { std::fprintf(stderr, "Unknown or incomplete option: %s\n", a.c_str()); return false; }
    }
    return true;
}

// sleep in short slices so Ctrl+C stops quickly
void sleepSeconds(double s) {
    using namespace std::chrono;
    const auto end = steady_clock::now() + duration_cast<steady_clock::duration>(duration<double>(s));
    while (!g_stop && steady_clock::now() < end)
        std::this_thread::sleep_for(milliseconds(20));
}

double nowSeconds() {
    using namespace std::chrono;
    return duration<double>(steady_clock::now().time_since_epoch()).count();
}

std::string timestamp() {
    char buf[16];
    std::time_t t = std::time(nullptr);
    std::strftime(buf, sizeof(buf), "%H:%M:%S", std::localtime(&t));
    return buf;
}

} // namespace

int main(int argc, char** argv) {
    Options o;
    if (!parseArgs(argc, argv, o)) { usage(argv[0]); return 2; }
    if (o.buffer < 8 || (o.buffer & (o.buffer - 1)) != 0) {
        std::fprintf(stderr, "ERROR: --buffer must be a power of 2 and >= 8\n");
        return 2;
    }
    std::signal(SIGINT, onSigint);

    v2x::FMCOMMSDriver driver;                                   // Rafat & Khaled
    if (!driver.init(o.fc, o.fs, o.gain, o.buffer, o.bw, o.dc_guard, o.uri)) {
        std::fprintf(stderr, "ERROR: driver init failed (FMCOMMS3 connected? libiio ok?)\n");
        return 1;
    }

    // AD9361 rounds the gain to its table: calibrate with the value actually applied
    const double applied_gain = driver.getRxGain();
    if (std::fabs(applied_gain - o.gain) > 0.01)
        std::printf("NOTE: requested gain %.1f dB, hardware applied %.1f dB\n", o.gain, applied_gain);

    v2x::SignalProcessor sigproc(o.fs, o.buffer, applied_gain, o.pcb_gain, o.fs_ref_dbm);  // Task 3
    v2x::VehicleTracker tracker;                                                            // Task 4

    std::ofstream database_log("database.log", std::ios::app);
    if (!database_log) {
        std::fprintf(stderr, "WARNING: could not open database.log for appending\n");
    }

    std::printf("V2X Roadside Assistant | fc=%.3f MHz fs=%.2f MS/s N=%d gain=%.0f dB\n",
                o.fc / 1e6, o.fs / 1e6, o.buffer, applied_gain);
    std::fflush(stdout);

    int scan = 0, fails = 0;
    while (!g_stop && (o.count == 0 || scan < o.count)) {
        ++scan;
        const PeakData peak = driver.captureAndProcess();
        if (peak.peak_index < 0) {                                // driver/DSP error = {-1,-200}
            ++fails;
            std::fprintf(stderr, "[%s] #%04d capture failed (%d in a row)\n",
                         timestamp().c_str(), scan, fails);
            if (fails >= 5) { std::fprintf(stderr, "ERROR: 5 failed captures in a row, stopping\n"); return 1; }
        } else {
            fails = 0;
            if (peak.peak_magnitude < o.min_dbfs) {
                std::printf("[%s] #%04d no vehicle detected\n", timestamp().c_str(), scan);
            } else {
                v2x::Measurement m;
                if (sigproc.process(peak, o.fc, m)) {
                    const v2x::TrackResult t = tracker.update(m.frequency_hz, m.power_dbm, nowSeconds());
                    std::printf("[%s] #%04d | ID=%s | f=%.4f MHz | Pr=%7.2f dBm | d=%7.2f m",
                                timestamp().c_str(), scan, t.vehicle_id.c_str(),
                                m.frequency_hz / 1e6, m.power_dbm, t.distance_m);
                    if (o.verbose) std::printf("  (idx=%d, %.1f dBFS)", peak.peak_index, peak.peak_magnitude);
                    std::printf("\n");
                    if (database_log) {
                        database_log << timestamp().c_str()
                                     << " | scan=" << scan
                                     << " | vehicle_id=" << t.vehicle_id
                                     << " | frequency_hz=" << m.frequency_hz
                                     << " | frequency_mhz=" << m.frequency_hz / 1e6
                                     << " | received_power_dbm=" << m.power_dbm
                                     << " | distance_m=" << t.distance_m
                                     << '\n';
                        database_log.flush();
                    }
                }
            }
        }
        std::fflush(stdout);
        sleepSeconds(o.interval);
    }
    if (g_stop) std::printf("\nStopped by user.\n");
    driver.shutdown();
    return 0;
}
