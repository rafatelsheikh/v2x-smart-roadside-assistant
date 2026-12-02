#include "localization.h"

#include <cmath>

namespace v2x {

VehicleTracker::VehicleTracker(double d0_m,
                               double reference_power_dbm,
                               double path_loss_exponent)
    : d0_m_(d0_m),
      reference_power_dbm_(reference_power_dbm),
      path_loss_exponent_(path_loss_exponent) {}

double VehicleTracker::localization(double power_dbm) const {
    if (!std::isfinite(d0_m_) || d0_m_ <= 0.0 ||
        !std::isfinite(reference_power_dbm_) ||
        !std::isfinite(path_loss_exponent_) ||
        path_loss_exponent_ <= 0.0 ||
        !std::isfinite(power_dbm)) {
        return 0.0;
    }
    return d0_m_ * std::pow(
        10.0,
        (reference_power_dbm_ - power_dbm) /
            (10.0 * path_loss_exponent_));
}

std::int64_t VehicleTracker::frequencyKey(double frequency_hz) {
    if (!std::isfinite(frequency_hz)) return 0;
    return static_cast<std::int64_t>(std::llround(frequency_hz));
}

TrackResult VehicleTracker::update(double frequency_hz,
                                   double power_dbm,
                                   double timestamp_seconds) {
    (void)timestamp_seconds;

    const std::int64_t key = frequencyKey(frequency_hz);
    Vehicle& vehicle = vehicles_[key];
    if (vehicle.id.empty()) {
        vehicle.id = "VEH-" + std::to_string(vehicles_.size());
    }

    vehicle.distance_m = localization(power_dbm);
    vehicle.distance = vehicle.distance_m;

    return {vehicle.id, vehicle.distance_m};
}

const Vehicle& VehicleTracker::trackVehicle(double frequency_mhz,
                                            double power_dbm) {
    const std::int64_t key =
        std::isfinite(frequency_mhz)
            ? static_cast<std::int64_t>(std::llround(frequency_mhz * 1000.0))
            : 0;
    Vehicle& vehicle = vehicles_[key];
    if (vehicle.id.empty()) {
        vehicle.id = "VEH-" + std::to_string(vehicles_.size());
    }
    vehicle.distance_m = localization(power_dbm);
    vehicle.distance = vehicle.distance_m;
    return vehicle;
}

const Vehicle* VehicleTracker::findVehicle(double frequency_hz) const {
    const auto it = vehicles_.find(frequencyKey(frequency_hz));
    return it == vehicles_.end() ? nullptr : &it->second;
}

std::size_t VehicleTracker::vehicleCount() const noexcept {
    return vehicles_.size();
}

} // namespace v2x