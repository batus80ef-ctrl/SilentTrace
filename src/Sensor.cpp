#include "Sensor.hpp"

#include <stdexcept>

namespace silenttrace {

Sensor::Sensor(int id, SensorType type, const Vec2& position, double noiseStdDev, bool active)
    : id_(id)
    , type_(type)
    , position_(position)
    , noiseStdDev_(noiseStdDev)
    , active_(active) {
    if (noiseStdDev < 0.0) {
        throw std::invalid_argument("Sensor noiseStdDev negatif olamaz.");
    }
}

double Sensor::waveSpeed() const noexcept {
    switch (type_) {
        case SensorType::ACOUSTIC:
            return kAcousticWaveSpeed;
        case SensorType::SEISMIC:
            return kSeismicWaveSpeed;
    }
    return kAcousticWaveSpeed;
}

double Sensor::computeToA(const Vec2& targetPos) const noexcept {
    const double dist = position_.distanceTo(targetPos);
    return dist / waveSpeed();
}

std::string_view Sensor::typeName() const noexcept {
    switch (type_) {
        case SensorType::ACOUSTIC:
            return "ACOUSTIC";
        case SensorType::SEISMIC:
            return "SEISMIC";
    }
    return "UNKNOWN";
}

} // namespace silenttrace
