#include "signal_processor.h"

#include <cmath>

namespace v2x {

SignalProcessor::SignalProcessor(long long sample_rate_hz, int fft_size,
                                 double sdr_gain_db, double pcb_gain_db,
                                 double fs_ref_dbm)
    : fs_hz_(static_cast<double>(sample_rate_hz)),
      n_(fft_size),
      sdr_gain_db_(sdr_gain_db),
      pcb_gain_db_(pcb_gain_db),
      fs_ref_dbm_(fs_ref_dbm) {}

double SignalProcessor::binWidthHz() const {
    return isValid() ? fs_hz_ / static_cast<double>(n_) : 0.0;
}

double SignalProcessor::offsetHz(int peak_index) const {
    // The DSP output is DC-centred: index N/2 is 0 Hz (the centre frequency),
    // index 0 is -Fs/2 and index N-1 is +Fs/2 - Fs/N.
    return (static_cast<double>(peak_index) - static_cast<double>(n_) / 2.0) * binWidthHz();
}

bool SignalProcessor::absoluteFrequencyHz(int peak_index, long long center_freq_hz,
                                          double& out) const {
    if (!isValid() || peak_index < 0 || peak_index >= n_) return false;
    // The FFT works on baseband (the SDR already mixed the RF down to 0 Hz),
    // so the real RF frequency = centre frequency + baseband offset.
    out = static_cast<double>(center_freq_hz) + offsetHz(peak_index);
    return true;
}

double SignalProcessor::calibratedPowerDbm(double peak_dbfs) const {
    // dBFS is relative to the ADC full scale. fs_ref_dbm converts it to dBm at
    // the SDR input (for 0 dB gain); every dB of gain in front of the ADC then
    // has to be subtracted to get back to the power at the antenna.
    return peak_dbfs + fs_ref_dbm_ - sdr_gain_db_ - pcb_gain_db_;
}

bool SignalProcessor::process(const PeakData& peak, long long center_freq_hz,
                              Measurement& out) const {
    if (!isValid()) return false;
    if (peak.peak_index < 0 || peak.peak_index >= n_) return false;   // includes driver error {-1,-200}
    if (!std::isfinite(peak.peak_magnitude)) return false;

    double f = 0.0;
    if (!absoluteFrequencyHz(peak.peak_index, center_freq_hz, f)) return false;

    out.frequency_hz = f;
    out.power_dbm    = calibratedPowerDbm(static_cast<double>(peak.peak_magnitude));
    return true;
}

double SignalProcessor::computeFsRefDbm(double known_dbm, double measured_dbfs,
                                        double sdr_gain_db, double pcb_gain_db) {
    // Inverse of calibratedPowerDbm(): known = dbfs + ref - g_sdr - g_pcb
    return known_dbm - measured_dbfs + sdr_gain_db + pcb_gain_db;
}

} // namespace v2x
