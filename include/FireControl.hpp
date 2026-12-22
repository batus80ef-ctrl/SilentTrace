#pragma once

#include "Vec2.hpp"

#include <optional>
#include <string>
#include <vector>

namespace silenttrace {

struct BatteryConfig {
    Vec2 position{5000.0, 1800.0};
    double interceptorSpeedMetersPerSec{260.0};
    double effectiveRangeMeters{8500.0};
};

struct InterceptSolution {
    bool valid{false};
    double timeToIntercept{0.0};
    Vec2 interceptPoint{};
    double azimuthDeg{0.0};
    double leadAngleDeg{0.0};
    double interceptRangeMeters{0.0};
    std::string status{"MENZIL_DISI"};
};

struct FireControlTargetInput {
    int targetId{0};
    Vec2 position{};
    Vec2 velocity{};
    std::string threatLevel{"ORTA"};
    bool degradedNoLock{false};
};

struct PrioritizedIntercept {
    int targetId{0};
    InterceptSolution solution{};
    double priorityScore{0.0};
    bool isPrimary{false};
};

class FireControl {
public:
    explicit FireControl(BatteryConfig config = {}) noexcept;

    [[nodiscard]] const BatteryConfig& battery() const noexcept { return config_; }

    // Sabit hizli onleme kesismesini kuadratik denklem ile cozer:
    //   ||p_rel + v_rel * t|| = v_int * t
    // Ulasilamaz (diskriminant < 0) veya etkili menzil disi durumda std::nullopt dondurur.
    [[nodiscard]] std::optional<InterceptSolution> solveIntercept(
        const Vec2& targetPos,
        const Vec2& targetVel
    ) const;

    // Tum aktif hedefler icin onleme cozumu ve tehdit oncelik puani uretir;
    // en yuksek puana sahip hedefi isPrimary = true ve outPrimaryTargetId olarak isaretler.
    [[nodiscard]] std::vector<PrioritizedIntercept> evaluateTargets(
        const std::vector<FireControlTargetInput>& targets,
        int& outPrimaryTargetId
    ) const;

private:
    BatteryConfig config_{};
};

} // namespace silenttrace
