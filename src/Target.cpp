#include "Target.hpp"
#include <cmath>
#include <numbers>

namespace silenttrace {

Target::Target(int id, TargetType type, const Vec2& position, const Vec2& velocity, bool active) noexcept
    : id_(id)
    , type_(type)
    , position_(position)
    , velocity_(velocity)
    , active_(active) {}

void Target::update(double dt) noexcept {
    if (!active_) {
        return;
    }
    position_ += velocity_ * dt;
}

void Target::rotateVelocity(double angleDegrees) noexcept {
    if (!active_) {
        return;
    }
    const double rad = angleDegrees * (std::numbers::pi / 180.0);
    const double c = std::cos(rad);
    const double s = std::sin(rad);
    velocity_ = Vec2{
        velocity_.x * c - velocity_.y * s,
        velocity_.x * s + velocity_.y * c
    };
}

std::string_view Target::typeName() const noexcept {
    switch (type_) {
        case TargetType::LOW_ALT_UAV:
            return "LOW_ALT_UAV";
        case TargetType::ARMORED_VEHICLE:
            return "ARMORED_VEHICLE";
    }
    return "UNKNOWN";
}

} // namespace silenttrace
