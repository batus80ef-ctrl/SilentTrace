#include "FireControl.hpp"

#include <algorithm>
#include <cmath>
#include <limits>
#include <numbers>

namespace silenttrace {

namespace {

constexpr double kRadToDeg = 180.0 / std::numbers::pi;

double wrapDegrees360(double deg) noexcept {
    double wrapped = std::fmod(deg, 360.0);
    if (wrapped < 0.0) {
        wrapped += 360.0;
    }
    if (wrapped >= 360.0) {
        wrapped = 0.0;
    }
    return wrapped;
}

double wrapSigned180(double deg) noexcept {
    double wrapped = std::fmod(deg + 180.0, 360.0);
    if (wrapped < 0.0) {
        wrapped += 360.0;
    }
    return wrapped - 180.0;
}

bool isFiniteVec2(const Vec2& v) noexcept {
    return std::isfinite(v.x) && std::isfinite(v.y);
}

double threatLevelWeight(const std::string& threatLevel) noexcept {
    if (threatLevel == "YÜKSEK") {
        return 100.0;
    }
    if (threatLevel == "ORTA") {
        return 55.0;
    }
    return 20.0;
}

} // namespace

FireControl::FireControl(BatteryConfig config) noexcept
    : config_(config) {}

std::optional<InterceptSolution> FireControl::solveIntercept(
    const Vec2& targetPos,
    const Vec2& targetVel
) const {
    if (!isFiniteVec2(targetPos) || !isFiniteVec2(targetVel) || !isFiniteVec2(config_.position) ||
        !std::isfinite(config_.interceptorSpeedMetersPerSec) ||
        config_.interceptorSpeedMetersPerSec <= 1e-6 ||
        !std::isfinite(config_.effectiveRangeMeters) ||
        config_.effectiveRangeMeters <= 0.0) {
        return std::nullopt;
    }

    const Vec2 pRel = targetPos - config_.position;
    const double vInt = config_.interceptorSpeedMetersPerSec;
    const double c = pRel.normSquared();

    if (!std::isfinite(c)) {
        return std::nullopt;
    }

    if (c < 1e-9) {
        return InterceptSolution{true, 0.0, targetPos, 0.0, 0.0, 0.0, "HAZIR"};
    }

    // Kuadratik katsayilar: a * t^2 + b * t + c = 0
    // a = ||v_rel||^2 - v_int^2, b = 2 * (p_rel . v_rel), c = ||p_rel||^2
    const double a = targetVel.normSquared() - (vInt * vInt);
    const double b = 2.0 * pRel.dot(targetVel);

    if (!std::isfinite(a) || !std::isfinite(b)) {
        return std::nullopt;
    }

    double tIntercept = -1.0;

    if (std::abs(a) < 1e-9) {
        // Lineer dejenere durum: hedef hizi onleyici hizina esit
        if (std::abs(b) < 1e-12) {
            return std::nullopt;
        }
        const double tLinear = -c / b;
        if (!std::isfinite(tLinear) || tLinear <= 0.0) {
            return std::nullopt;
        }
        tIntercept = tLinear;
    } else {
        double discriminant = (b * b) - (4.0 * a * c);
        if (!std::isfinite(discriminant)) {
            return std::nullopt;
        }
        if (discriminant < 0.0) {
            if (discriminant >= -1e-10) {
                discriminant = 0.0;
            } else {
                return std::nullopt;
            }
        }

        const double sqrtDisc = std::sqrt(discriminant);
        const double denom = 2.0 * a;
        const double t1 = (-b - sqrtDisc) / denom;
        const double t2 = (-b + sqrtDisc) / denom;

        double bestT = std::numeric_limits<double>::infinity();
        if (std::isfinite(t1) && t1 >= 0.0) {
            bestT = std::min(bestT, t1);
        }
        if (std::isfinite(t2) && t2 >= 0.0) {
            bestT = std::min(bestT, t2);
        }
        if (!std::isfinite(bestT)) {
            return std::nullopt;
        }
        tIntercept = bestT;
    }

    const Vec2 interceptPos = targetPos + (targetVel * tIntercept);
    if (!isFiniteVec2(interceptPos)) {
        return std::nullopt;
    }

    const Vec2 fireVec = interceptPos - config_.position;
    const double interceptRange = fireVec.norm();
    if (!std::isfinite(interceptRange) || interceptRange > config_.effectiveRangeMeters) {
        return std::nullopt;
    }

    // Taktiksel azimut: Kuzey (+Y) = 0 deg, saat yonunde Dogu (+X) = 90 deg
    const double azimuthDeg = wrapDegrees360(std::atan2(fireVec.x, fireVec.y) * kRadToDeg);
    const double losAzimuthDeg = wrapDegrees360(std::atan2(pRel.x, pRel.y) * kRadToDeg);
    const double leadAngleDeg = wrapSigned180(azimuthDeg - losAzimuthDeg);

    return InterceptSolution{
        true,
        tIntercept,
        interceptPos,
        azimuthDeg,
        leadAngleDeg,
        interceptRange,
        "HAZIR"
    };
}

std::vector<PrioritizedIntercept> FireControl::evaluateTargets(
    const std::vector<FireControlTargetInput>& targets,
    int& outPrimaryTargetId
) const {
    outPrimaryTargetId = -1;
    std::vector<PrioritizedIntercept> results;
    results.reserve(targets.size());

    if (targets.empty()) {
        return results;
    }

    std::size_t bestIdx = 0;
    double bestScore = -std::numeric_limits<double>::infinity();

    for (std::size_t i = 0; i < targets.size(); ++i) {
        const FireControlTargetInput& item = targets[i];
        const std::optional<InterceptSolution> solved = solveIntercept(item.position, item.velocity);

        const double baseThreat = threatLevelWeight(item.threatLevel);
        const double distMeters = isFiniteVec2(item.position)
            ? std::max(1.0, config_.position.distanceTo(item.position))
            : 1e6;
        const double distKm = distMeters / 1000.0;

        PrioritizedIntercept entry{};
        entry.targetId = item.targetId;

        if (solved.has_value()) {
            entry.solution = *solved;
            entry.priorityScore = baseThreat
                + (300.0 / (solved->timeToIntercept + 2.0))
                + (120.0 / (distKm + 1.0));
        } else {
            entry.solution = InterceptSolution{};
            entry.solution.valid = false;
            entry.solution.status = "MENZIL_DISI";
            entry.priorityScore = (baseThreat * 0.4) + (40.0 / (distKm + 1.0));
        }

        if (item.degradedNoLock) {
            entry.priorityScore -= 15.0;
        }

        if (entry.priorityScore > bestScore) {
            bestScore = entry.priorityScore;
            bestIdx = i;
        }

        results.push_back(entry);
    }

    results[bestIdx].isPrimary = true;
    outPrimaryTargetId = results[bestIdx].targetId;
    return results;
}

} // namespace silenttrace
