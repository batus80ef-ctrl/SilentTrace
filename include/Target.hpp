#pragma once

#include "Vec2.hpp"
#include <string_view>

namespace silenttrace {

/**
 * @brief Hayalet hedef siniflandirmasi.
 */
enum class TargetType {
    LOW_ALT_UAV,
    ARMORED_VEHICLE
};

/**
 * @brief 2D operasyon sahasinda hareket eden pasif tespit hedefi.
 */
class Target {
public:
    Target(int id, TargetType type, const Vec2& position, const Vec2& velocity, bool active = true) noexcept;

    /**
     * @brief Hedef aktifse konumunu sabit hiz kinematigi ile ilerletir: p(t+dt) = p(t) + v * dt.
     */
    void update(double dt) noexcept;

    /**
     * @brief Kacinma veya rota degisikligi manevrasi icin hiz vektorunu verilen aci kadar dondurur (derece).
     */
    void rotateVelocity(double angleDegrees) noexcept;

    [[nodiscard]] int id() const noexcept { return id_; }
    [[nodiscard]] TargetType type() const noexcept { return type_; }
    [[nodiscard]] const Vec2& position() const noexcept { return position_; }
    [[nodiscard]] const Vec2& velocity() const noexcept { return velocity_; }
    [[nodiscard]] bool isActive() const noexcept { return active_; }

    void setActive(bool active) noexcept { active_ = active; }
    void setVelocity(const Vec2& velocity) noexcept { velocity_ = velocity; }

    /**
     * @brief Hedef turunun okunabilir adini dondurur.
     */
    [[nodiscard]] std::string_view typeName() const noexcept;

private:
    int id_{0};
    TargetType type_{TargetType::LOW_ALT_UAV};
    Vec2 position_{};
    Vec2 velocity_{};
    bool active_{true};
};

} // namespace silenttrace
