#ifndef V2X_LOCALIZATION_H
#define V2X_LOCALIZATION_H

#include <cstdint>
#include <map>
#include <string>

namespace v2x {

struct Vehicle {
    std::string id;
    double distance_m = 0.0;

    // Compatibility with the original localization implementation.
    double distance = 0.0;
};

struct TrackResult {
    std::string vehicle_id;
    double distance_m = 0.0;
};

class VehicleTracker {
public:
    VehicleTracker(double d0_m = 1.0,
                   double reference_power_dbm = -30.0,
                   double path_loss_exponent = 2.0);

    // distance = d0 * 10^((Pr(d0) - Pr(d)) / (10*n))
    double localization(double power_dbm) const;
    double Localization(double power_dbm) const { return localization(power_dbm); }

    TrackResult update(double frequency_hz,
                       double power_dbm,
                       double timestamp_seconds = 0.0);
    const Vehicle& trackVehicle(double frequency_mhz, double power_dbm);

    const Vehicle* findVehicle(double frequency_hz) const;
    std::size_t vehicleCount() const noexcept;

private:
    double d0_m_;
    double reference_power_dbm_;
    double path_loss_exponent_;
    std::map<std::int64_t, Vehicle> vehicles_;

    static std::int64_t frequencyKey(double frequency_hz);
};

// Compatibility names for code using the original standalone API.
using Tracker = VehicleTracker;

} // namespace v2x

#endif // V2X_LOCALIZATION_H
