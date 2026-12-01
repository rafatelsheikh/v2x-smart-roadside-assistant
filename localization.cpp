#include <cmath>
#include <iostream>
#include <map>
#include <string>

struct Vehicle {
    std::string id;
    float distance = 0.0f;
};

class Tracker {
public:
    //constructor takes the reference distance, reference power, and path loss exponent
    Tracker(float d0, float refPower, float n)
        : d0_(d0), refPower_(refPower), n_(n) {}

    // d = d0 * 10^((Pr(d0) - Pr(d)) / (10 * n))
    float Localization(float power) const {
        return d0_ * std::pow(10.0f, (refPower_ - power) / (10.0f * n_));
    }

    // Finds the vehicle by frequency (creates it if new) and updates its distance.
    const Vehicle& trackVehicle(float frequency, float power) {
        long key = std::lround(frequency * 1000.0f);   // avoids float == problems
        Vehicle& v = vehicles_[key];
        if (v.id.empty()) // if new vehicle, assign a unique id
            v.id = "VEH-" + std::to_string(vehicles_.size()); //add a unique id for the vehicle
        v.distance = Localization(power);
        return v;
    }

private:
    float d0_, refPower_, n_;
    std::map<long, Vehicle> vehicles_;   // key = frequency
};