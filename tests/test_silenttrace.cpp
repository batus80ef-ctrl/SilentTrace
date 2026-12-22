#include "FireControl.hpp"
#include "IMMTracker.hpp"
#include "KalmanFilter.hpp"
#include "Sensor.hpp"
#include "TDOASolver.hpp"
#include "Target.hpp"
#include "ThreatClassifier.hpp"
#include "TrackManager.hpp"
#include "Vec2.hpp"

#include <algorithm>
#include <cmath>
#include <cstddef>
#include <iomanip>
#include <iostream>
#include <limits>
#include <numbers>
#include <optional>
#include <random>
#include <sstream>
#include <string>
#include <vector>

#ifdef _WIN32
#ifndef WIN32_LEAN_AND_MEAN
#define WIN32_LEAN_AND_MEAN
#endif
#include <windows.h>
#endif

namespace {

using namespace silenttrace;

std::vector<Sensor> makeTestNetwork(double noiseScale) {
    return {
        Sensor{0, SensorType::ACOUSTIC, Vec2{1000.0, 1000.0}, 0.015 * noiseScale, true},
        Sensor{1, SensorType::ACOUSTIC, Vec2{9000.0, 1000.0}, 0.015 * noiseScale, true},
        Sensor{2, SensorType::ACOUSTIC, Vec2{9000.0, 9000.0}, 0.015 * noiseScale, true},
        Sensor{3, SensorType::ACOUSTIC, Vec2{1000.0, 9000.0}, 0.015 * noiseScale, true},
        Sensor{4, SensorType::SEISMIC,  Vec2{3500.0, 5000.0}, 0.004 * noiseScale, true},
        Sensor{5, SensorType::SEISMIC,  Vec2{6500.0, 5000.0}, 0.004 * noiseScale, true}
    };
}

bool isFiniteVec(const Vec2& v) noexcept {
    return std::isfinite(v.x) && std::isfinite(v.y);
}

bool isFiniteMat4(const KalmanFilter::Mat4& m) noexcept {
    for (const auto& row : m) {
        for (const double val : row) {
            if (!std::isfinite(val)) {
                return false;
            }
        }
    }
    return true;
}

bool isSymmetricAndPosDiag(const KalmanFilter::Mat4& m) noexcept {
    for (std::size_t i = 0; i < 4; ++i) {
        if (!(m[i][i] > 0.0)) {
            return false;
        }
        for (std::size_t j = i + 1; j < 4; ++j) {
            if (std::abs(m[i][j] - m[j][i]) > 1e-10) {
                return false;
            }
        }
    }
    return true;
}

struct TestOutcome {
    bool passed{false};
    std::string detail;
};

// Test 1: Gurultusuz ideal TDOA cozumunde hata payi < 0.1 m
TestOutcome testIdealNoiselessTdoaAccuracy() {
    const std::vector<Sensor> sensors = makeTestNetwork(0.0);
    // Solver minimum 1e-4 s agirlik normu kullanir; sifir gurultude sifir-sapmali TDOA uretelim
    TDOASolver solver(SolverConfig{60, 1e-6, 1e-3, 10.0, 50.0});
    std::mt19937_64 rng(20261219ULL);

    const std::vector<Vec2> probePoints{
        {2800.0, 3600.0},
        {5200.0, 4800.0},
        {7400.0, 6900.0},
        {3100.0, 7200.0}
    };

    double maxErr = 0.0;
    for (const Vec2& p : probePoints) {
        const std::vector<double> tdoas = TDOASolver::simulateTDOA(sensors, p, rng);
        const std::optional<SolveResult> res = solver.solve(sensors, tdoas);
        if (!res.has_value() || !isFiniteVec(res->estimatedPosition)) {
            return {false, "TDOASolver ideal senaryoda cozum uretemedi."};
        }
        const double err = p.distanceTo(res->estimatedPosition);
        maxErr = std::max(maxErr, err);
    }

    const bool ok = (maxErr < 0.1);
    std::ostringstream oss;
    oss << std::fixed << std::setprecision(6)
        << "Maksimum ideal hata: " << maxErr << " m (Esik: < 0.1 m)";
    return {ok, oss.str()};
}

// Test 2: Sensor sayisi 3'e (ve altina) dustugunde cokmeden guvenli DEGRADED / fallback
TestOutcome testDegradedUnderFourSensors() {
    std::vector<Sensor> sensors = makeTestNetwork(1.0);
    TDOASolver solver;
    std::mt19937_64 rng(20261219ULL);

    // 3 sensor devre disi -> 3 aktif sensor kalir (< 4 esigi)
    sensors[3].setActive(false);
    sensors[4].setActive(false);
    sensors[5].setActive(false);

    const Vec2 targetPos{4500.0, 5100.0};
    const std::vector<double> tdoas3 = TDOASolver::simulateTDOA(sensors, targetPos, rng);
    const std::optional<SolveResult> solve3 = solver.solve(sensors, tdoas3);
    if (solve3.has_value()) {
        return {false, "3 aktif sensorde std::nullopt donmeliydi."};
    }

    // 0 ve 1 aktif sensor durumu
    sensors[1].setActive(false);
    sensors[2].setActive(false);
    const std::vector<double> tdoas1 = TDOASolver::simulateTDOA(sensors, targetPos, rng);
    const std::optional<SolveResult> solve1 = solver.solve(sensors, tdoas1);
    if (!tdoas1.empty() || solve1.has_value()) {
        return {false, "Tek aktif sensorde bos olcum ve std::nullopt donmeliydi."};
    }

    sensors[0].setActive(false);
    const std::optional<SolveResult> solve0 = solver.solve(sensors, {});
    if (solve0.has_value()) {
        return {false, "Tum sensorler kapaliyken std::nullopt donmeliydi."};
    }

    // TrackManager da DEGRADED / NO_LOCK moduna gecmeli ve sonlu deger uretmeli
    TrackManager tm(150.0);
    tm.registerTrack(1, TargetType::LOW_ALT_UAV, targetPos);
    std::vector<TrackSnapshot> snaps;
    std::vector<RejectedSignal> rejs;
    tm.processStep(1.0, 1.0, {}, snaps, rejs);

    const bool ok = (snaps.size() == 1)
                 && snaps[0].degradedNoLock
                 && !snaps[0].highConfidence
                 && (snaps[0].activeMode == "DEGRADED")
                 && isFiniteVec(snaps[0].immPos)
                 && isFiniteVec(snaps[0].stdKfPos);

    return {
        ok,
        "3/1/0 aktif sensorde guvenli nullopt + TrackManager DEGRADED/NO_LOCK dogrulandi"
    };
}

// Test 3: 1000 m sapmali extreme outlier sahte sinyallerde Validation Gate %100 reddetmeli
TestOutcome testOutlierValidationGateRejection() {
    TrackManager tm(150.0);
    const Vec2 truePos{4000.0, 4000.0};
    tm.registerTrack(1, TargetType::LOW_ALT_UAV, truePos);

    std::vector<TrackSnapshot> snaps;
    std::vector<RejectedSignal> rejs;

    // 3 adim temiz kilitleme ile iz oturt
    for (int step = 1; step <= 3; ++step) {
        const Vec2 p{4000.0 + 70.0 * static_cast<double>(step), 4000.0};
        const std::vector<Detection> cleanDet{{p, 4.0, 6U, true, 0.90, 0.10}};
        tm.processStep(static_cast<double>(step), 1.0, cleanDet, snaps, rejs);
    }

    // 4. adimda gercek tespit YOK, yalnizca 1000 m sapmali 5 adet sahte sinyal gonder
    const Vec2 predictedApprox{4280.0, 4000.0};
    const std::vector<Detection> outlierDets{
        {Vec2{predictedApprox.x + 1000.0, predictedApprox.y}, 5.0, 8U, true, 0.95, 0.70},
        {Vec2{predictedApprox.x - 1000.0, predictedApprox.y}, 5.0, 8U, true, 0.95, 0.70},
        {Vec2{predictedApprox.x, predictedApprox.y + 1000.0}, 5.0, 8U, true, 0.95, 0.70},
        {Vec2{predictedApprox.x, predictedApprox.y - 1000.0}, 5.0, 8U, true, 0.95, 0.70},
        {Vec2{predictedApprox.x + 710.0, predictedApprox.y + 710.0}, 5.0, 8U, true, 0.95, 0.70}
    };

    tm.processStep(4.0, 1.0, outlierDets, snaps, rejs);

    const bool ok = (rejs.size() == outlierDets.size())
                 && !snaps[0].updatedFromMeasurement
                 && (rejs[0].classification.classLabel == "ARTILLERY_CLUTTER");

    std::ostringstream oss;
    oss << "Reddedilen extreme outlier: " << rejs.size() << "/" << outlierDets.size()
        << " (%100 red)";
    return {ok, oss.str()};
}

// Test 4: Keskin 90 derece manevrada IMM RMSE < Standart KF RMSE
TestOutcome testSharpNinetyDegreeManeuverImmVsKf() {
    const std::vector<Sensor> sensors = makeTestNetwork(1.0);
    TDOASolver solver;
    std::mt19937_64 rng(20261219ULL);

    Target uav(1, TargetType::LOW_ALT_UAV, Vec2{2500.0, 3500.0}, Vec2{90.0, 0.0}, true);

    KalmanFilter stdKf(0.8);
    IMMTracker imm(0.5, 22.0, 4.0);

    double sqErrStdMan = 0.0;
    double sqErrImmMan = 0.0;
    std::size_t manCount = 0;
    double maxProbError = 0.0;

    for (int step = 1; step <= 20; ++step) {
        if (step == 10) {
            uav.rotateVelocity(90.0); // Ani 90 derece donus
        }
        uav.update(1.0);

        const std::vector<double> tdoas = TDOASolver::simulateTDOAForTarget(sensors, uav, rng);
        const std::optional<SolveResult> solved = solver.solve(sensors, tdoas);
        if (!solved.has_value()) {
            return {false, "Manevra testinde TDOA cozumu bos dondu."};
        }

        const double sigma = std::clamp(solved->gdopMeters, 2.5, 45.0);
        if (!imm.isInitialized()) {
            stdKf.initialize(solved->estimatedPosition, Vec2{0.0, 0.0}, sigma, 150.0);
            imm.initialize(solved->estimatedPosition, Vec2{0.0, 0.0}, sigma, 150.0);
        } else {
            stdKf.predict(1.0);
            stdKf.update(solved->estimatedPosition, sigma);
            imm.predict(1.0);
            imm.update(solved->estimatedPosition, sigma);
        }

        maxProbError = std::max(maxProbError, std::abs((imm.muCV() + imm.muManeuver()) - 1.0));

        if (step >= 10 && step <= 18) {
            const double eStd = uav.position().distanceTo(stdKf.position());
            const double eImm = uav.position().distanceTo(imm.position());
            sqErrStdMan += eStd * eStd;
            sqErrImmMan += eImm * eImm;
            ++manCount;
        }
    }

    const double stdRmse = std::sqrt(sqErrStdMan / static_cast<double>(manCount));
    const double immRmse = std::sqrt(sqErrImmMan / static_cast<double>(manCount));
    const bool ok = (immRmse < stdRmse * 0.6) && (maxProbError < 1e-9);

    std::ostringstream oss;
    oss << std::fixed << std::setprecision(3)
        << "90 deg Manevra RMSE -> StdKF: " << stdRmse << " m | IMM: " << immRmse
        << " m | muToplamSapma: " << std::scientific << maxProbError;
    return {ok, oss.str()};
}

// Test 5: 200 adimlik uzun stres testi (NaN / Inf yok, kovaryans simetrik/PD, olasilik toplami = 1)
TestOutcome testLongStressStabilityNoNanInf() {
    std::vector<Sensor> sensors = makeTestNetwork(1.0);
    TDOASolver solver;
    std::mt19937_64 rng(20261219ULL);

    Target uav(1, TargetType::LOW_ALT_UAV, Vec2{2000.0, 2500.0}, Vec2{42.0, 28.0}, true);
    TrackManager tm(150.0);
    tm.registerTrack(1, TargetType::LOW_ALT_UAV, uav.position());

    // Ek olarak NaN enjeksiyonu dayanikliligini da dogrula
    const double quietNan = std::numeric_limits<double>::quiet_NaN();
    const Vec2 nanVec{quietNan, quietNan};
    KalmanFilter kfCheck(0.8);
    kfCheck.initialize(Vec2{1000.0, 1000.0}, Vec2{10.0, 5.0}, 4.0, 50.0);
    kfCheck.predict(1.0);
    kfCheck.update(nanVec, 4.0);
    if (!isFiniteVec(kfCheck.position()) || !isFiniteMat4(kfCheck.covariance()) ||
        !isSymmetricAndPosDiag(kfCheck.covariance())) {
        return {false, "KalmanFilter NaN olcum karsisinda bozuldu."};
    }

    const Vec2 unitZero = Vec2{0.0, 0.0} / 0.0;
    if (!isFiniteVec(unitZero)) {
        return {false, "Vec2 sifira bolme NaN/Inf uretti."};
    }

    for (int step = 1; step <= 200; ++step) {
        if (step % 35 == 0) {
            uav.rotateVelocity(60.0);
        }
        // Adim 90..95 arasi 3 sensore dusus (<4 DEGRADED), 96'da geri donus
        if (step == 90) {
            sensors[3].setActive(false);
            sensors[4].setActive(false);
            sensors[5].setActive(false);
        } else if (step == 96) {
            sensors[3].setActive(true);
            sensors[4].setActive(true);
            sensors[5].setActive(true);
        }

        uav.update(1.0);
        // Hedefi 10x10 km icinde tutmak icin sinirda yumusak donus
        if (uav.position().x < 1200.0 || uav.position().x > 8800.0 ||
            uav.position().y < 1200.0 || uav.position().y > 8800.0) {
            uav.rotateVelocity(135.0);
        }

        std::vector<Detection> detections;
        const std::vector<double> tdoas = TDOASolver::simulateTDOAForTarget(sensors, uav, rng);
        const std::optional<SolveResult> solved = solver.solve(sensors, tdoas);
        const SignatureMeasurement sig = TDOASolver::simulateSignatureForTarget(sensors, uav, rng);

        if (solved.has_value()) {
            detections.push_back(Detection{
                solved->estimatedPosition,
                solved->gdopMeters,
                solved->iterations,
                solved->highConfidence,
                sig.acousticEnergy,
                sig.seismicEnergy
            });
        }

        if (step % 25 == 0) {
            detections.push_back(Detection{nanVec, 5.0, 1U, false, 0.5, 0.5});
            detections.push_back(Detection{Vec2{9500.0, 9500.0}, 5.0, 5U, true, 0.9, 0.8});
        }

        std::vector<TrackSnapshot> snaps;
        std::vector<RejectedSignal> rejs;
        tm.processStep(static_cast<double>(step), 1.0, detections, snaps, rejs);

        if (snaps.empty()) {
            return {false, "Stres testinde snapshot bos geldi."};
        }
        const TrackSnapshot& s = snaps[0];
        if (!isFiniteVec(s.stdKfPos) || !isFiniteVec(s.stdKfVel) ||
            !isFiniteVec(s.immPos) || !isFiniteVec(s.immVel) ||
            !std::isfinite(s.muCv) || !std::isfinite(s.muManeuver) ||
            !std::isfinite(s.classification.confidence) ||
            std::abs((s.muCv + s.muManeuver) - 1.0) > 1e-9) {
            return {false, "200 adimlik stres testinde NaN/Inf veya olasılık bozulmasi tespit edildi."};
        }
    }

    return {true, "200 adim + NaN enjeksiyon + sensor kaybi/kurtarma stres testi: 0 NaN/Inf"};
}

// Test 6: Atis Kontrol & Onleme (P_int noktasinda TTI sonra < 0.1 m bulusma + menzil disi koruma)
TestOutcome testFireControlInterceptGeometry() {
    const BatteryConfig bat{Vec2{5000.0, 1800.0}, 260.0, 8500.0};
    const FireControl fc(bat);

    const Vec2 targetPos{7200.0, 5400.0};
    const Vec2 targetVel{-65.0, -25.0};

    const std::optional<InterceptSolution> sol = fc.solveIntercept(targetPos, targetVel);
    if (!sol.has_value() || !sol->valid) {
        return {false, "Gecerli onleme problemi icin cozum uretilemedi."};
    }

    const double tti = sol->timeToIntercept;
    const Vec2 targetAtTti = targetPos + (targetVel * tti);

    constexpr double kDegToRad = std::numbers::pi / 180.0;
    const double azRad = sol->azimuthDeg * kDegToRad;
    const Vec2 unitDir{std::sin(azRad), std::cos(azRad)};
    const Vec2 interceptorAtTti = bat.position + (unitDir * (bat.interceptorSpeedMetersPerSec * tti));

    const double meetError = targetAtTti.distanceTo(interceptorAtTti);
    const double pintError = targetAtTti.distanceTo(sol->interceptPoint);

    // Ulasilamaz hedef (bataryadan cok hizli uzaklasan, v_target > v_int)
    const std::optional<InterceptSolution> unreachable =
        fc.solveIntercept(Vec2{5000.0, 7500.0}, Vec2{0.0, 320.0});
    if (unreachable.has_value()) {
        return {false, "Ulasilamaz hedefte std::nullopt donmeliydi."};
    }

    // Etkili menzil disi (9500 m uzakta)
    const std::optional<InterceptSolution> outOfRange =
        fc.solveIntercept(Vec2{5000.0, 11800.0}, Vec2{0.0, 0.0});
    if (outOfRange.has_value()) {
        return {false, "Etkili menzil disi hedefte std::nullopt donmeliydi."};
    }

    const bool ok = (meetError < 0.1) && (pintError < 0.1) && (tti > 0.0);
    std::ostringstream oss;
    oss << std::fixed << std::setprecision(6)
        << "TTI=" << std::setprecision(2) << tti << "s, Azimut=" << sol->azimuthDeg
        << " deg, Lead=" << sol->leadAngleDeg << " deg | Bulusma hatasi="
        << std::setprecision(6) << meetError << " m (Esik: < 0.1 m)";
    return {ok, oss.str()};
}

} // namespace

int main() {
#ifdef _WIN32
    SetConsoleOutputCP(CP_UTF8);
    SetConsoleCP(CP_UTF8);
#endif

    struct NamedTest {
        const char* name;
        TestOutcome (*fn)();
    };

    const std::vector<NamedTest> suite{
        {"1) Ideal Gurultusuz TDOA (< 0.1 m)", &testIdealNoiselessTdoaAccuracy},
        {"2) < 4 Sensor Guvenli Fallback (DEGRADED/NO_LOCK)", &testDegradedUnderFourSensors},
        {"3) 1000 m Extreme Outlier Validation Gate (%100 Red)", &testOutlierValidationGateRejection},
        {"4) Keskin 90 Derece Manevrada IMM vs StdKF RMSE", &testSharpNinetyDegreeManeuverImmVsKf},
        {"5) 200 Adimlik Uzun Stres Testi (0 NaN / Inf)", &testLongStressStabilityNoNanInf},
        {"6) Atis Kontrol Onleme Geometrisi (< 0.1 m Bulusma)", &testFireControlInterceptGeometry}
    };

    std::size_t passedCount = 0;
    std::cout << "=== SilentTrace MIL-SPEC Otomatik Test Paketi ===\n";
    for (const NamedTest& t : suite) {
        const TestOutcome out = t.fn();
        if (out.passed) {
            ++passedCount;
        }
        std::cout << "[" << (out.passed ? "PASS" : "FAIL") << "] "
                  << t.name << "\n"
                  << "       " << out.detail << "\n";
    }
    std::cout << "Toplam Sonuc: " << passedCount << " / " << suite.size() << " PASS\n";
    return (passedCount == suite.size()) ? 0 : 1;
}
