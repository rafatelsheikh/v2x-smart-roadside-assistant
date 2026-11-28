// v2x_c_api.cpp  (Tarek, Task 5)
// Teammates' driver is a C++ class (v2x::FMCOMMSDriver). Python's ctypes can only call plain
// C functions, so this thin wrapper exposes the class through extern "C" without editing it.
#include "fmcomms_driver.h"
#include "dsp_math.h"
#include <cstdint>
#include <cstring>
#include <memory>
#include <string>

namespace {
// Plain C mirror of PeakData ({int index; float magnitude;}) so we never depend on field names.
struct CPeak { int32_t peak_index; float peak_magnitude; };
static_assert(sizeof(PeakData) == sizeof(CPeak), "PeakData layout differs from CPeak");
std::unique_ptr<v2x::FMCOMMSDriver> g_driver;
}

extern "C" {

// uri: "" = local libiio on the ZedBoard, or e.g. "ip:192.168.1.10" for a remote board
// returns 0 on success
int v2x_init(const char *uri, int64_t center_freq_hz, int64_t sample_rate_hz, double rx_gain_db,
             int32_t sample_count, int64_t rf_bandwidth_hz, int32_t dc_guard) {
    g_driver.reset(new v2x::FMCOMMSDriver());
    bool ok = g_driver->init(center_freq_hz, sample_rate_hz, rx_gain_db, sample_count,
                             rf_bandwidth_hz, dc_guard, std::string(uri ? uri : ""));
    if (!ok) { g_driver.reset(); return -1; }
    return 0;
}

int v2x_set_center_freq(int64_t hz) {
    return (g_driver && g_driver->setCenterFrequency(hz)) ? 0 : -1;
}

// returns 0 on success; -1 if not initialised or the capture/DSP reported an error (index < 0)
int v2x_capture(CPeak *out) {
    if (!g_driver || !out) return -1;
    PeakData p = g_driver->captureAndProcess();
    std::memcpy(out, &p, sizeof(CPeak));
    return (out->peak_index < 0) ? -1 : 0;
}

// gain actually applied by the AD9361 (quantised by its gain table) - Kareem should calibrate with THIS
double v2x_get_rx_gain(void) { return g_driver ? g_driver->getRxGain() : 0.0; }

void v2x_close(void) { g_driver.reset(); }

}
