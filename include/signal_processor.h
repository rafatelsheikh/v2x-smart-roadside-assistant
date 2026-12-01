#ifndef V2X_SIGNAL_PROCESSOR_H
#define V2X_SIGNAL_PROCESSOR_H

#include "dsp_math.h"   // PeakData {peak_index, peak_magnitude}

namespace v2x {

/**
 * Output of Task 3 (Calibration & Signal Modeling), handed to the tracker.
 * frequency_hz is double on purpose: float only has 24 bits of mantissa, so at
 * ~6 GHz its resolution is 512 Hz, which is coarser than one FFT bin.
 */
struct Measurement {
    double frequency_hz = 0.0;   // absolute RF frequency of the transmitter (Hz)
    double power_dbm    = 0.0;   // calibrated received power at the ANTENNA (dBm)
};

/**
 * @brief Turns the raw FFT peak (index + dBFS) into physical quantities.
 *
 *  Absolute frequency:
 *      f_abs = f_center + (peak_index - N/2) * Fs / N
 *      (peak_index is DC-centred, see dsp_math.h: N/2 == the centre frequency).
 *
 *  Calibrated power (all terms in dB):
 *      Pr[dBm] = peak_dBFS + fs_ref_dbm - sdr_gain_db - pcb_gain_db
 *      fs_ref_dbm = power (dBm) at the SDR input that gives 0 dBFS when the
 *                   SDR gain is 0 dB. Measured once with a signal generator
 *                   (see computeFsRefDbm()).
 *
 * Pure computation, no hardware or libiio dependency, so it is unit-testable
 * on a PC (see tests/test_signal_processor.cpp).
 */
class SignalProcessor {
public:
    /**
     * @param sample_rate_hz  Fs, the SDR baseband sample rate (Hz)
     * @param fft_size        N, number of complex samples per FFT (same N as the DSP)
     * @param sdr_gain_db     RX gain actually applied by the AD9361 (use driver.getRxGain())
     * @param pcb_gain_db     total gain of the external PCB front-end (LNA - filter loss ...)
     * @param fs_ref_dbm      calibration constant described above
     */
    SignalProcessor(long long sample_rate_hz, int fft_size,
                    double sdr_gain_db, double pcb_gain_db, double fs_ref_dbm);

    /**
     * Main entry point (what main.cpp calls once per scan).
     * @return true and fills `out` on success. Returns false and leaves `out`
     *         untouched if the peak is invalid (driver error {-1,-200}, index
     *         outside [0,N), non-finite magnitude) or the processor was built
     *         with invalid parameters.
     */
    bool process(const PeakData& peak, long long center_freq_hz, Measurement& out) const;

    /** Signed offset from the centre frequency in Hz: (idx - N/2) * Fs / N. */
    double offsetHz(int peak_index) const;

    /** Absolute frequency in Hz; false if the index is out of range. */
    bool absoluteFrequencyHz(int peak_index, long long center_freq_hz, double& out) const;

    /** dBFS -> dBm at the antenna (removes SDR and PCB gain). */
    double calibratedPowerDbm(double peak_dbfs) const;

    /** Frequency resolution of one FFT bin (Fs / N), in Hz. */
    double binWidthHz() const;

    /**
     * One-time calibration helper: feed a known tone of `known_dbm` (measured at
     * the antenna/SDR input with a signal generator), read the peak in dBFS, and
     * get the fs_ref_dbm constant that makes calibratedPowerDbm() return known_dbm.
     */
    static double computeFsRefDbm(double known_dbm, double measured_dbfs,
                                  double sdr_gain_db, double pcb_gain_db);

    // Gains can change at runtime (e.g. driver.setRxGain()).
    void setSdrGainDb(double g)  { sdr_gain_db_ = g; }
    void setPcbGainDb(double g)  { pcb_gain_db_ = g; }
    void setFsRefDbm(double r)   { fs_ref_dbm_  = r; }

    double sdrGainDb() const { return sdr_gain_db_; }
    double pcbGainDb() const { return pcb_gain_db_; }
    double fsRefDbm()  const { return fs_ref_dbm_;  }
    bool   isValid()   const { return fs_hz_ > 0.0 && n_ > 0; }

private:
    double fs_hz_;
    int    n_;
    double sdr_gain_db_;
    double pcb_gain_db_;
    double fs_ref_dbm_;
};

} // namespace v2x

#endif // V2X_SIGNAL_PROCESSOR_H
