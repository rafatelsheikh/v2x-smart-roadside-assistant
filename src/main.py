#!/usr/bin/env python3
"""Cognitive V2X Roadside Assistant - orchestrator (Task 5, Tarek)."""
import argparse, ctypes, os, sys, time

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, HERE)
from signal_processor import SignalProcessor   # Kareem (Task 3)
from localization import VehicleTracker        # Sheshtawy (Task 4)


class PeakData(ctypes.Structure):
    """Mirror of PeakData in dsp_math.h: {int peak_index; float peak_magnitude;}
    peak_magnitude is in dBFS. peak_index is DC-centred. index == -1 means error."""
    _fields_ = [("peak_index", ctypes.c_int32),
                ("peak_magnitude", ctypes.c_float)]


def load_library(path):
    if not os.path.isfile(path):
        sys.exit("ERROR: %s not found. Run 'make' first." % path)
    lib = ctypes.CDLL(path)
    lib.v2x_init.argtypes = [ctypes.c_char_p, ctypes.c_int64, ctypes.c_int64, ctypes.c_double,
                             ctypes.c_int32, ctypes.c_int64, ctypes.c_int32]
    lib.v2x_init.restype = ctypes.c_int
    lib.v2x_set_center_freq.argtypes = [ctypes.c_int64]
    lib.v2x_set_center_freq.restype = ctypes.c_int
    lib.v2x_capture.argtypes = [ctypes.POINTER(PeakData)]
    lib.v2x_capture.restype = ctypes.c_int
    lib.v2x_get_rx_gain.argtypes = []
    lib.v2x_get_rx_gain.restype = ctypes.c_double
    lib.v2x_close.argtypes = []
    lib.v2x_close.restype = None
    return lib


def parse_args():
    p = argparse.ArgumentParser(description="V2X Roadside Assistant")
    p.add_argument("--lib", default=os.path.join(HERE, "..", "libfmcomms_dsp.so"))
    p.add_argument("--uri", default="", help="'' = local libiio on the ZedBoard, or ip:x.x.x.x")
    p.add_argument("--fc", type=int, default=6_000_000_000, help="center frequency Hz")
    p.add_argument("--fs", type=int, default=2_400_000, help="sample rate Hz")
    p.add_argument("--bw", type=int, default=0, help="RF bandwidth Hz (0 = same as fs)")
    p.add_argument("--gain", type=float, default=40.0, help="SDR RX gain dB (manual mode)")
    p.add_argument("--buffer", type=int, default=4096, help="complex samples per scan (power of 2)")
    p.add_argument("--dc-guard", type=int, default=8, help="bins around DC ignored by peak search")
    p.add_argument("--min-dbfs", type=float, default=-70.0, help="peaks below this = no vehicle")
    p.add_argument("--pcb-gain", type=float, default=0.0, help="PCB front-end gain dB (from HW team)")
    p.add_argument("--fs-ref-dbm", type=float, default=0.0, help="calibration: dBm of full scale at 0 dB gain")
    p.add_argument("--interval", type=float, default=0.5, help="seconds between scans")
    p.add_argument("--count", type=int, default=0, help="number of scans, 0 = forever")
    p.add_argument("--verbose", action="store_true", help="also print raw index and dBFS")
    return p.parse_args()


def main():
    a = parse_args()
    lib = load_library(a.lib)
    if lib.v2x_init(a.uri.encode(), a.fc, a.fs, a.gain, a.buffer, a.bw, a.dc_guard) != 0:
        sys.exit("ERROR: driver init failed (FMCOMMS3 connected? libiio running? see stderr above)")

    applied_gain = lib.v2x_get_rx_gain()   # AD9361 rounds the gain to its table, use the real value
    if abs(applied_gain - a.gain) > 0.01:
        print("NOTE: requested gain %.1f dB, hardware applied %.1f dB" % (a.gain, applied_gain))
    sigproc = SignalProcessor(a.fs, a.buffer, applied_gain, a.pcb_gain, a.fs_ref_dbm)
    tracker = VehicleTracker()
    peak, n, fails = PeakData(), 0, 0
    print("V2X Roadside Assistant | fc=%.3f MHz fs=%.2f MS/s N=%d gain=%.0f dB"
          % (a.fc / 1e6, a.fs / 1e6, a.buffer, a.gain), flush=True)
    try:
        while a.count == 0 or n < a.count:
            n += 1
            ts = time.strftime("%H:%M:%S")
            if lib.v2x_capture(ctypes.byref(peak)) != 0:
                fails += 1
                print("[%s] #%04d capture failed (%d in a row)" % (ts, n, fails), file=sys.stderr)
                if fails >= 5:
                    sys.exit("ERROR: 5 failed captures in a row, stopping")
            else:
                fails = 0
                if peak.peak_magnitude < a.min_dbfs:
                    print("[%s] #%04d no vehicle detected" % (ts, n), flush=True)
                else:
                    freq, pr = sigproc.process(peak.peak_index, peak.peak_magnitude, a.fc)
                    vid, dist = tracker.update(freq, pr)
                    extra = "  (idx=%d, %.1f dBFS)" % (peak.peak_index, peak.peak_magnitude) if a.verbose else ""
                    print("[%s] #%04d | ID=%s | f=%.4f MHz | Pr=%7.2f dBm | d=%7.2f m%s"
                          % (ts, n, vid, freq / 1e6, pr, dist, extra), flush=True)
            time.sleep(a.interval)
    except KeyboardInterrupt:
        print("\nStopped by user.")
    finally:
        lib.v2x_close()


if __name__ == "__main__":
    main()
