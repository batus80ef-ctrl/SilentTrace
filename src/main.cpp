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
#include <fstream>
#include <iomanip>
#include <iostream>
#include <optional>
#include <random>
#include <sstream>
#include <string>
#include <string_view>
#include <vector>

#ifdef _WIN32
#ifndef WIN32_LEAN_AND_MEAN
#define WIN32_LEAN_AND_MEAN
#endif
#include <windows.h>
#endif

namespace {

using namespace silenttrace;

struct TrackFrameRecord {
    int id{0};
    TargetType type{TargetType::LOW_ALT_UAV};
    Vec2 truePos{};
    Vec2 rawPos{};
    Vec2 stdKfPos{};
    Vec2 immPos{};
    Vec2 immVel{};
    double rawError{0.0};
    double stdKfError{0.0};
    double immError{0.0};
    double muCv{0.85};
    double muManeuver{0.15};
    std::string activeMode{"DUZ_UCUS"};
    double acousticEnergy{0.0};
    double seismicEnergy{0.0};
    ClassificationResult classification{};
    std::size_t iterations{0};
    double gdopMeters{0.0};
    bool highConfidence{false};
    bool degradedNoLock{false};
    PrioritizedIntercept intercept{};
};

struct FrameRecord {
    double time{0.0};
    int primaryTargetId{-1};
    std::vector<int> activeSensorIds;
    std::vector<std::string> events;
    std::vector<TrackFrameRecord> tracks;
    std::vector<RejectedSignal> rejectedSignals;
};

struct ErrorStats {
    double mean{0.0};
    double max{0.0};
    double rmse{0.0};
};

struct TargetSummaryStats {
    int id{0};
    TargetType type{TargetType::LOW_ALT_UAV};
    ErrorStats raw{};
    ErrorStats stdKf{};
    ErrorStats imm{};
    ErrorStats maneuverStdKf{};
    ErrorStats maneuverImm{};
    double overallImmVsStdPct{0.0};
    double maneuverImmVsStdPct{0.0};
    std::size_t lockedCount{0};
    std::size_t correctClassCount{0};
    double meanClassConfidence{0.0};
    std::string finalClassifiedType{};
    Vec2 finalImmVelocity{};
};

ErrorStats computeErrorStats(const std::vector<double>& errors) noexcept {
    if (errors.empty()) {
        return {};
    }
    double sum = 0.0;
    double sqSum = 0.0;
    double maxVal = 0.0;
    for (const double e : errors) {
        sum += e;
        sqSum += e * e;
        maxVal = std::max(maxVal, e);
    }
    const double n = static_cast<double>(errors.size());
    return {sum / n, maxVal, std::sqrt(sqSum / n)};
}

std::size_t utf8CodePointCount(std::string_view text) noexcept {
    std::size_t count = 0;
    for (const char raw : text) {
        const auto ch = static_cast<unsigned char>(raw);
        if ((ch & 0xC0U) != 0x80U) {
            ++count;
        }
    }
    return count;
}

std::string padRight(std::string_view text, std::size_t width) {
    const std::size_t len = utf8CodePointCount(text);
    std::string out(text);
    if (len < width) {
        out.append(width - len, ' ');
    }
    return out;
}

std::string padLeft(std::string_view text, std::size_t width) {
    const std::size_t len = utf8CodePointCount(text);
    if (len >= width) {
        return std::string(text);
    }
    return std::string(width - len, ' ') + std::string(text);
}

std::string formatCoord(const Vec2& pos) {
    std::ostringstream oss;
    oss << std::fixed << std::setprecision(1)
        << "(" << std::setw(7) << pos.x << ", " << std::setw(7) << pos.y << ")";
    return oss.str();
}

std::string formatDouble(double value, int precision) {
    std::ostringstream oss;
    oss << std::fixed << std::setprecision(precision) << value;
    return oss.str();
}

std::string escapeJsonString(std::string_view input) {
    std::string out;
    out.reserve(input.size());
    for (const char ch : input) {
        switch (ch) {
            case '\"': out += "\\\""; break;
            case '\\': out += "\\\\"; break;
            case '\b': out += "\\b"; break;
            case '\f': out += "\\f"; break;
            case '\n': out += "\\n"; break;
            case '\r': out += "\\r"; break;
            case '\t': out += "\\t"; break;
            default: out.push_back(ch); break;
        }
    }
    return out;
}

std::string_view targetTypeLabel(TargetType type) noexcept {
    switch (type) {
        case TargetType::LOW_ALT_UAV:
            return "LOW_ALT_UAV";
        case TargetType::ARMORED_VEHICLE:
            return "ARMORED_VEHICLE";
    }
    return "UNKNOWN";
}

std::vector<Sensor> createBalancedSensorNetwork() {
    return {
        Sensor{0, SensorType::ACOUSTIC, Vec2{1000.0, 1000.0}, 0.015, true},
        Sensor{1, SensorType::ACOUSTIC, Vec2{9000.0, 1000.0}, 0.015, true},
        Sensor{2, SensorType::ACOUSTIC, Vec2{9000.0, 9000.0}, 0.015, true},
        Sensor{3, SensorType::ACOUSTIC, Vec2{1000.0, 9000.0}, 0.015, true},
        Sensor{4, SensorType::SEISMIC,  Vec2{3500.0, 5000.0}, 0.004, true},
        Sensor{5, SensorType::SEISMIC,  Vec2{6500.0, 5000.0}, 0.004, true}
    };
}

Vec2 sampleFalseAlarmPosition(const std::vector<Target>& targets, std::mt19937_64& rng) {
    std::uniform_real_distribution<double> distCoord(1500.0, 8500.0);
    for (int attempt = 0; attempt < 32; ++attempt) {
        const Vec2 candidate{distCoord(rng), distCoord(rng)};
        bool farFromAllTargets = true;
        for (const Target& tgt : targets) {
            if (candidate.distanceTo(tgt.position()) < 600.0) {
                farFromAllTargets = false;
                break;
            }
        }
        if (farFromAllTargets) {
            return candidate;
        }
    }
    return {2000.0, 8000.0};
}

bool exportSimulationJson(
    const std::string& filename,
    double fieldWidth,
    double fieldHeight,
    double dt,
    int totalSteps,
    double validationGateMeters,
    double faultTimeSeconds,
    const std::vector<Target>& initialTargets,
    const std::vector<Sensor>& initialSensors,
    const BatteryConfig& battery,
    const std::vector<FrameRecord>& frames,
    const std::vector<TargetSummaryStats>& targetSummaries,
    std::size_t totalRejectedCount
) {
    std::ofstream out(filename, std::ios::out | std::ios::trunc);
    if (!out.is_open()) {
        return false;
    }

    out << std::fixed << std::setprecision(4);
    out << "{\n";
    out << "  \"field\": {\n";
    out << "    \"width\": " << fieldWidth << ",\n";
    out << "    \"height\": " << fieldHeight << ",\n";
    out << "    \"dt\": " << dt << ",\n";
    out << "    \"totalSteps\": " << totalSteps << ",\n";
    out << "    \"validationGateMeters\": " << validationGateMeters << ",\n";
    out << "    \"faultTimeSeconds\": " << faultTimeSeconds << "\n";
    out << "  },\n";

    out << "  \"targets\": [\n";
    for (std::size_t i = 0; i < initialTargets.size(); ++i) {
        const Target& tgt = initialTargets[i];
        out << "    {\n";
        out << "      \"id\": " << tgt.id() << ",\n";
        out << "      \"type\": \"" << tgt.typeName() << "\",\n";
        out << "      \"initialPosition\": { \"x\": " << tgt.position().x
            << ", \"y\": " << tgt.position().y << " },\n";
        out << "      \"initialVelocity\": { \"vx\": " << tgt.velocity().x
            << ", \"vy\": " << tgt.velocity().y << " }\n";
        out << "    }" << (i + 1 < initialTargets.size() ? "," : "") << "\n";
    }
    out << "  ],\n";

    out << "  \"sensors\": [\n";
    for (std::size_t i = 0; i < initialSensors.size(); ++i) {
        const Sensor& s = initialSensors[i];
        out << "    { \"id\": " << s.id()
            << ", \"type\": \"" << s.typeName() << "\""
            << ", \"x\": " << s.position().x
            << ", \"y\": " << s.position().y
            << ", \"waveSpeed\": " << s.waveSpeed()
            << ", \"noiseStdDev\": " << s.noiseStdDev() << " }"
            << (i + 1 < initialSensors.size() ? "," : "") << "\n";
    }
    out << "  ],\n";

    out << "  \"battery\": {\n";
    out << "    \"x\": " << battery.position.x << ",\n";
    out << "    \"y\": " << battery.position.y << ",\n";
    out << "    \"speed\": " << battery.interceptorSpeedMetersPerSec << ",\n";
    out << "    \"range\": " << battery.effectiveRangeMeters << "\n";
    out << "  },\n";

    out << "  \"summary\": {\n";
    out << "    \"totalSteps\": " << totalSteps << ",\n";
    out << "    \"rejectedFalseAlarms\": " << totalRejectedCount << ",\n";
    out << "    \"faultEvent\": \"SENSOR_OFFLINE: S4\",\n";
    out << "    \"faultTimeSeconds\": " << faultTimeSeconds << ",\n";
    out << "    \"targets\": [\n";
    for (std::size_t i = 0; i < targetSummaries.size(); ++i) {
        const TargetSummaryStats& st = targetSummaries[i];
        const double accPct =
            (totalSteps > 0) ? (static_cast<double>(st.correctClassCount) / static_cast<double>(totalSteps)) * 100.0 : 0.0;
        out << "      {\n";
        out << "        \"id\": " << st.id << ",\n";
        out << "        \"type\": \"" << targetTypeLabel(st.type) << "\",\n";
        out << "        \"rawMeanError\": " << st.raw.mean << ",\n";
        out << "        \"rawRmse\": " << st.raw.rmse << ",\n";
        out << "        \"stdKfMeanError\": " << st.stdKf.mean << ",\n";
        out << "        \"stdKfMaxError\": " << st.stdKf.max << ",\n";
        out << "        \"stdKfRmse\": " << st.stdKf.rmse << ",\n";
        out << "        \"immMeanError\": " << st.imm.mean << ",\n";
        out << "        \"immMaxError\": " << st.imm.max << ",\n";
        out << "        \"immRmse\": " << st.imm.rmse << ",\n";
        out << "        \"maneuverStdKfRmse\": " << st.maneuverStdKf.rmse << ",\n";
        out << "        \"maneuverImmRmse\": " << st.maneuverImm.rmse << ",\n";
        out << "        \"overallImmImprovementPct\": " << st.overallImmVsStdPct << ",\n";
        out << "        \"maneuverImmImprovementPct\": " << st.maneuverImmVsStdPct << ",\n";
        out << "        \"classificationAccuracyPct\": " << accPct << ",\n";
        out << "        \"meanClassificationConfidence\": " << st.meanClassConfidence << ",\n";
        out << "        \"finalClassifiedType\": \"" << st.finalClassifiedType << "\",\n";
        out << "        \"lockedCount\": " << st.lockedCount << ",\n";
        out << "        \"finalVelocity\": { \"vx\": " << st.finalImmVelocity.x
            << ", \"vy\": " << st.finalImmVelocity.y << " }\n";
        out << "      }" << (i + 1 < targetSummaries.size() ? "," : "") << "\n";
    }
    out << "    ]\n";
    out << "  },\n";

    out << "  \"frames\": [\n";
    for (std::size_t fi = 0; fi < frames.size(); ++fi) {
        const FrameRecord& frame = frames[fi];
        out << "    {\n";
        out << "      \"t\": " << frame.time << ",\n";
        out << "      \"primaryTargetId\": " << frame.primaryTargetId << ",\n";

        out << "      \"activeSensorIds\": [";
        for (std::size_t si = 0; si < frame.activeSensorIds.size(); ++si) {
            out << frame.activeSensorIds[si] << (si + 1 < frame.activeSensorIds.size() ? ", " : "");
        }
        out << "],\n";

        out << "      \"events\": [";
        for (std::size_t ei = 0; ei < frame.events.size(); ++ei) {
            out << "\"" << escapeJsonString(frame.events[ei]) << "\"" << (ei + 1 < frame.events.size() ? ", " : "");
        }
        out << "],\n";

        out << "      \"tracks\": [\n";
        for (std::size_t ti = 0; ti < frame.tracks.size(); ++ti) {
            const TrackFrameRecord& tr = frame.tracks[ti];
            out << "        {\n";
            out << "          \"id\": " << tr.id << ",\n";
            out << "          \"type\": \"" << targetTypeLabel(tr.type) << "\",\n";
            out << "          \"truePos\": { \"x\": " << tr.truePos.x << ", \"y\": " << tr.truePos.y << " },\n";
            out << "          \"rawPos\": { \"x\": " << tr.rawPos.x << ", \"y\": " << tr.rawPos.y << " },\n";
            out << "          \"stdKfPos\": { \"x\": " << tr.stdKfPos.x << ", \"y\": " << tr.stdKfPos.y << " },\n";
            out << "          \"immPos\": { \"x\": " << tr.immPos.x << ", \"y\": " << tr.immPos.y << " },\n";
            out << "          \"immVel\": { \"vx\": " << tr.immVel.x << ", \"vy\": " << tr.immVel.y << " },\n";
            out << "          \"rawError\": " << tr.rawError << ",\n";
            out << "          \"stdKfError\": " << tr.stdKfError << ",\n";
            out << "          \"immError\": " << tr.immError << ",\n";
            out << "          \"imm_mu_cv\": " << tr.muCv << ",\n";
            out << "          \"imm_mu_maneuver\": " << tr.muManeuver << ",\n";
            out << "          \"active_mode\": \"" << escapeJsonString(tr.activeMode) << "\",\n";
            out << "          \"acousticEnergy\": " << tr.acousticEnergy << ",\n";
            out << "          \"seismicEnergy\": " << tr.seismicEnergy << ",\n";
            out << "          \"classified_type\": \"" << escapeJsonString(tr.classification.classLabel) << "\",\n";
            out << "          \"classification_confidence\": " << tr.classification.confidence << ",\n";
            out << "          \"threat_level\": \"" << escapeJsonString(tr.classification.threatLevel) << "\",\n";
            out << "          \"classification_rationale\": \"" << escapeJsonString(tr.classification.rationale) << "\",\n";
            out << "          \"iterations\": " << tr.iterations << ",\n";
            out << "          \"gdopMeters\": " << tr.gdopMeters << ",\n";
            out << "          \"highConfidence\": " << (tr.highConfidence ? "true" : "false") << ",\n";
            out << "          \"status\": \""
                << (tr.degradedNoLock ? "DEGRADED / NO_LOCK"
                    : (tr.highConfidence ? "KİLİTLENDİ" : "DÜŞÜK GÜVEN"))
                << "\",\n";
            out << "          \"intercept\": {\n";
            out << "            \"valid\": " << (tr.intercept.solution.valid ? "true" : "false") << ",\n";
            out << "            \"status\": \"" << escapeJsonString(tr.intercept.solution.status) << "\",\n";
            out << "            \"tti\": " << tr.intercept.solution.timeToIntercept << ",\n";
            out << "            \"intercept_x\": " << tr.intercept.solution.interceptPoint.x << ",\n";
            out << "            \"intercept_y\": " << tr.intercept.solution.interceptPoint.y << ",\n";
            out << "            \"azimuth_deg\": " << tr.intercept.solution.azimuthDeg << ",\n";
            out << "            \"lead_angle_deg\": " << tr.intercept.solution.leadAngleDeg << ",\n";
            out << "            \"priority_score\": " << tr.intercept.priorityScore << ",\n";
            out << "            \"is_primary\": " << (tr.intercept.isPrimary ? "true" : "false") << "\n";
            out << "          }\n";
            out << "        }" << (ti + 1 < frame.tracks.size() ? "," : "") << "\n";
        }
        out << "      ],\n";

        out << "      \"rejectedSignals\": [\n";
        for (std::size_t ri = 0; ri < frame.rejectedSignals.size(); ++ri) {
            const RejectedSignal& rej = frame.rejectedSignals[ri];
            out << "        {\n";
            out << "          \"x\": " << rej.position.x << ",\n";
            out << "          \"y\": " << rej.position.y << ",\n";
            out << "          \"nearestTrackDistance\": " << rej.nearestTrackDistance << ",\n";
            out << "          \"status\": \"" << escapeJsonString(rej.status) << "\",\n";
            out << "          \"classified_type\": \"" << escapeJsonString(rej.classification.classLabel) << "\",\n";
            out << "          \"classification_confidence\": " << rej.classification.confidence << ",\n";
            out << "          \"threat_level\": \"" << escapeJsonString(rej.classification.threatLevel) << "\"\n";
            out << "        }" << (ri + 1 < frame.rejectedSignals.size() ? "," : "") << "\n";
        }
        out << "      ]\n";

        out << "    }" << (fi + 1 < frames.size() ? "," : "") << "\n";
    }
    out << "  ]\n";
    out << "}\n";

    return out.good();
}

} // namespace

int main() {
#ifdef _WIN32
    static_cast<void>(SetConsoleOutputCP(CP_UTF8));
#endif

    using namespace silenttrace;

    constexpr double kFieldWidthMeters = 10000.0;
    constexpr double kFieldHeightMeters = 10000.0;
    constexpr double kDtSeconds = 1.0;
    constexpr int kTotalSteps = 20;
    constexpr int kFaultStep = 12;
    constexpr double kFaultTimeSeconds = 12.0;
    constexpr double kValidationGateMeters = 150.0;

    const std::vector<Sensor> initialSensors = createBalancedSensorNetwork();
    std::vector<Sensor> sensors = initialSensors;

    const std::vector<Target> initialTargets{
        Target{1, TargetType::LOW_ALT_UAV,     Vec2{2800.0, 3600.0}, Vec2{ 75.0,  55.0}, true},
        Target{2, TargetType::ARMORED_VEHICLE, Vec2{7600.0, 7200.0}, Vec2{-45.0, -30.0}, true}
    };
    std::vector<Target> targets = initialTargets;

    const TDOASolver solver{SolverConfig{}};
    const FireControl fireControl{BatteryConfig{Vec2{5000.0, 1800.0}, 260.0, 8500.0}};
    TrackManager trackManager{kValidationGateMeters};
    trackManager.registerTrack(1, TargetType::LOW_ALT_UAV,     initialTargets[0].position(), 0.8, 0.5, 22.0);
    trackManager.registerTrack(2, TargetType::ARMORED_VEHICLE, initialTargets[1].position(), 0.8, 0.5, 14.0);

    std::mt19937_64 rng{20261219ULL};

    std::cout << "======================================================================================================================================================\n";
    std::cout << "  SilentTrace v8 - IMM + Otomatik Siniflandirma + Onleme & Atis Kontrol Motoru (FCS)\n";
    std::cout << "======================================================================================================================================================\n";
    std::cout << "Operasyon Sahasi : " << static_cast<int>(kFieldWidthMeters) << " m x "
              << static_cast<int>(kFieldHeightMeters) << " m | Validation Gate: " << kValidationGateMeters << " m\n";
    std::cout << "Savunma Bataryasi: (5000, 1800) m | v_int = "
              << fireControl.battery().interceptorSpeedMetersPerSec << " m/s | Etkili Menzil: "
              << fireControl.battery().effectiveRangeMeters << " m\n";
    std::cout << "Hedef #1 [IHA]   : t=1..7s duz (75,55) | t=8..13s -15 deg/s kacinma manevrasi | t=14..20s yeni rota\n";
    std::cout << "Hedef #2 [ZIRHLI]: t=1..9s duz (-45,-30) | t=10..12s +15 deg/s (~45 deg) donus | t=13..20s yeni rota\n";
    std::cout << "Olaylar          : t=7s & t=14s clutter | t=12s S4 [SEISMIC] ariza\n\n";

    constexpr std::size_t wTime = 6;
    constexpr std::size_t wId = 10;
    constexpr std::size_t wErr = 8;
    constexpr std::size_t wMode = 8;
    constexpr std::size_t wClass = 16;
    constexpr std::size_t wConf = 6;
    constexpr std::size_t wThreat = 7;

    const std::string separator =
        std::string(wTime, '-') + "-+-" +
        std::string(wId, '-') + "-+-" +
        std::string(wErr, '-') + "-+-" +
        std::string(wErr, '-') + "-+-" +
        std::string(wMode, '-') + "-+-" +
        std::string(wClass, '-') + "-+-" +
        std::string(wConf, '-') + "-+-" +
        std::string(wThreat, '-') + "-+-" +
        std::string(34, '-');

    std::cout << padRight("Zaman", wTime) << " | "
              << padRight("Hedef", wId) << " | "
              << padRight("Std KF", wErr) << " | "
              << padRight("IMM Hata", wErr) << " | "
              << padRight("Mod", wMode) << " | "
              << padRight("Sinif Tahmini", wClass) << " | "
              << padRight("Guven", wConf) << " | "
              << padRight("Tehdit", wThreat) << " | "
              << "Gerekce\n";
    std::cout << separator << "\n";

    std::vector<std::vector<double>> rawErrors(targets.size());
    std::vector<std::vector<double>> stdKfErrors(targets.size());
    std::vector<std::vector<double>> immErrors(targets.size());
    std::vector<std::vector<double>> manStdKfErrors(targets.size());
    std::vector<std::vector<double>> manImmErrors(targets.size());
    std::vector<std::size_t> lockedCount(targets.size(), 0);
    std::vector<std::size_t> correctClassCount(targets.size(), 0);
    std::vector<double> confidenceSum(targets.size(), 0.0);
    std::vector<std::string> finalClassLabel(targets.size());
    std::vector<Vec2> finalVel(targets.size());

    std::vector<FrameRecord> frames;
    frames.reserve(static_cast<std::size_t>(kTotalSteps));

    for (int step = 1; step <= kTotalSteps; ++step) {
        const double currentTime = static_cast<double>(step) * kDtSeconds;
        std::vector<std::string> stepEvents;

        if (step >= 8 && step <= 13) {
            targets[0].rotateVelocity(-15.0);
        }
        if (step >= 10 && step <= 12) {
            targets[1].rotateVelocity(15.0);
        }

        if (step == kFaultStep) {
            sensors[4].setActive(false);
            stepEvents.push_back("SENSOR_OFFLINE: S4");
            std::cout << "  [ARIZA t=" << formatDouble(currentTime, 1)
                      << "s] SENSOR_OFFLINE: S4 [SEISMIC] devre disi! Kalan aktif sensor: "
                      << TDOASolver::filterActiveSensors(sensors).size() << " / " << sensors.size() << "\n";
        }

        std::vector<int> activeSensorIds;
        for (const Sensor& s : sensors) {
            if (s.isActive()) {
                activeSensorIds.push_back(s.id());
            }
        }

        std::vector<Detection> detections;
        detections.reserve(targets.size() + 2);

        for (Target& tgt : targets) {
            tgt.update(kDtSeconds);
            if (!tgt.isActive()) {
                continue;
            }
            const std::vector<double> tdoas = TDOASolver::simulateTDOAForTarget(sensors, tgt, rng);
            const std::optional<SolveResult> solved = solver.solve(sensors, tdoas);
            const SignatureMeasurement sig = TDOASolver::simulateSignatureForTarget(sensors, tgt, rng);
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
        }

        if (step == 7 || step == 14) {
            for (int f = 0; f < 2; ++f) {
                const Vec2 decoyPos = sampleFalseAlarmPosition(targets, rng);
                const std::vector<double> clutterTdoas = TDOASolver::simulateTDOA(sensors, decoyPos, rng);
                const std::optional<SolveResult> clutterSolved = solver.solve(sensors, clutterTdoas);
                if (clutterSolved.has_value()) {
                    detections.push_back(Detection{
                        clutterSolved->estimatedPosition,
                        clutterSolved->gdopMeters,
                        clutterSolved->iterations,
                        false,
                        0.95,
                        0.75
                    });
                }
            }
        }

        std::shuffle(detections.begin(), detections.end(), rng);

        std::vector<TrackSnapshot> snapshots;
        std::vector<RejectedSignal> rejectedSignals;
        trackManager.processStep(currentTime, kDtSeconds, detections, snapshots, rejectedSignals);

        std::vector<FireControlTargetInput> fcInputs;
        fcInputs.reserve(snapshots.size());
        for (const TrackSnapshot& snap : snapshots) {
            fcInputs.push_back(FireControlTargetInput{
                snap.trackId,
                snap.immPos,
                snap.immVel,
                snap.classification.threatLevel,
                snap.degradedNoLock
            });
        }
        int primaryTargetId = -1;
        const std::vector<PrioritizedIntercept> intercepts =
            fireControl.evaluateTargets(fcInputs, primaryTargetId);

        FrameRecord frame{};
        frame.time = currentTime;
        frame.primaryTargetId = primaryTargetId;
        frame.activeSensorIds = std::move(activeSensorIds);
        frame.events = std::move(stepEvents);
        frame.rejectedSignals = rejectedSignals;

        for (std::size_t ti = 0; ti < targets.size(); ++ti) {
            const Target& tgt = targets[ti];
            const TrackSnapshot& snap = snapshots[ti];
            const PrioritizedIntercept& fcRes = intercepts[ti];
            const Vec2 rawPos = snap.associatedRawPos.value_or(snap.immPos);

            const double rawErr = tgt.position().distanceTo(rawPos);
            const double stdKfErr = tgt.position().distanceTo(snap.stdKfPos);
            const double immErr = tgt.position().distanceTo(snap.immPos);

            rawErrors[ti].push_back(rawErr);
            stdKfErrors[ti].push_back(stdKfErr);
            immErrors[ti].push_back(immErr);

            if (step >= 8 && step <= 14) {
                manStdKfErrors[ti].push_back(stdKfErr);
                manImmErrors[ti].push_back(immErr);
            }

            finalVel[ti] = snap.immVel;
            if (snap.highConfidence) {
                ++lockedCount[ti];
            }

            if (snap.classification.classLabel == tgt.typeName()) {
                ++correctClassCount[ti];
            }
            confidenceSum[ti] += snap.classification.confidence;
            finalClassLabel[ti] = snap.classification.classLabel;

            frame.tracks.push_back(TrackFrameRecord{
                tgt.id(),
                tgt.type(),
                tgt.position(),
                rawPos,
                snap.stdKfPos,
                snap.immPos,
                snap.immVel,
                rawErr,
                stdKfErr,
                immErr,
                snap.muCv,
                snap.muManeuver,
                snap.activeMode,
                snap.acousticEnergy,
                snap.seismicEnergy,
                snap.classification,
                snap.iterations,
                snap.gdopMeters,
                snap.highConfidence,
                snap.degradedNoLock,
                fcRes
            });

            const std::string tag = (tgt.id() == 1) ? "#1 İHA" : "#2 ZIRHLI";
            const std::string modeCol = snap.degradedNoLock ? "DEGRADED/NOLOCK" : snap.activeMode;
            const std::string fcsNote = fcRes.solution.valid
                ? ("TTI:" + formatDouble(fcRes.solution.timeToIntercept, 1) + "s Az:"
                   + formatDouble(fcRes.solution.azimuthDeg, 1) + (fcRes.isPrimary ? "* " : " "))
                : "MENZIL_DISI ";
            std::cout << padLeft(formatDouble(currentTime, 1) + "s", wTime) << " | "
                      << padRight(tag, wId) << " | "
                      << padLeft(formatDouble(stdKfErr, 2) + "m", wErr) << " | "
                      << padLeft(formatDouble(immErr, 2) + "m", wErr) << " | "
                      << padRight(modeCol, wMode) << " | "
                      << padRight(snap.classification.classLabel, wClass) << " | "
                      << padLeft("%" + formatDouble(snap.classification.confidence, 1), wConf) << " | "
                      << padRight(snap.classification.threatLevel, wThreat) << " | "
                      << fcsNote << "| " << snap.classification.rationale << "\n";
        }

        for (const RejectedSignal& rej : rejectedSignals) {
            std::cout << "  [CLUTTER t=" << formatDouble(rej.time, 1) << "s] "
                      << rej.status << " -> Sinif: " << rej.classification.classLabel
                      << " (%" << formatDouble(rej.classification.confidence, 1)
                      << ", Tehdit: " << rej.classification.threatLevel << ") | Konum: "
                      << formatCoord(rej.position) << "\n";
        }

        frames.push_back(std::move(frame));
    }

    std::cout << separator << "\n\n";

    std::vector<TargetSummaryStats> summaries;
    summaries.reserve(targets.size());

    std::cout << "=== Faz 7 Dogrulama: IMM Takip & Otomatik Tehdit Siniflandirma ===\n";
    for (std::size_t ti = 0; ti < targets.size(); ++ti) {
        const ErrorStats rawSt = computeErrorStats(rawErrors[ti]);
        const ErrorStats stdSt = computeErrorStats(stdKfErrors[ti]);
        const ErrorStats immSt = computeErrorStats(immErrors[ti]);
        const ErrorStats manStdSt = computeErrorStats(manStdKfErrors[ti]);
        const ErrorStats manImmSt = computeErrorStats(manImmErrors[ti]);

        const double overallImp =
            (stdSt.rmse > 1e-9) ? ((stdSt.rmse - immSt.rmse) / stdSt.rmse) * 100.0 : 0.0;
        const double manImp =
            (manStdSt.rmse > 1e-9) ? ((manStdSt.rmse - manImmSt.rmse) / manStdSt.rmse) * 100.0 : 0.0;
        const double meanConf = confidenceSum[ti] / static_cast<double>(kTotalSteps);
        const double accPct =
            (static_cast<double>(correctClassCount[ti]) / static_cast<double>(kTotalSteps)) * 100.0;

        summaries.push_back(TargetSummaryStats{
            initialTargets[ti].id(),
            initialTargets[ti].type(),
            rawSt,
            stdSt,
            immSt,
            manStdSt,
            manImmSt,
            overallImp,
            manImp,
            lockedCount[ti],
            correctClassCount[ti],
            meanConf,
            finalClassLabel[ti],
            finalVel[ti]
        });

        std::cout << std::fixed << std::setprecision(3);
        std::cout << "\n[Hedef #" << initialTargets[ti].id() << " - Gercek Tur: " << initialTargets[ti].typeName() << "]\n";
        std::cout << "  Siniflandirma Dogrulugu: " << correctClassCount[ti] << " / " << kTotalSteps
                  << " (%" << std::setprecision(1) << accPct << ") | Ort. Guven: %" << meanConf
                  << " | Son Etiket: " << finalClassLabel[ti] << "\n";
        std::cout << std::setprecision(3);
        std::cout << "  Genel RMSE             -> Standart KF: " << stdSt.rmse << " m | IMM: "
                  << immSt.rmse << " m (Iyilestirme: %" << std::setprecision(1) << overallImp << ")\n";
        std::cout << std::setprecision(3);
        std::cout << "  Manevra (t=8..14s)     -> Standart KF: " << manStdSt.rmse << " m | IMM: "
                  << manImmSt.rmse << " m (Iyilestirme: %" << std::setprecision(1) << manImp << ")\n";
    }

    std::cout << "\n[Clutter & Ariza]\n";
    std::cout << "  Reddedilen Sahte Sinyal: " << trackManager.totalRejectedCount()
              << " adet -> Sinif: ARTILLERY_CLUTTER\n";
    std::cout << "  Sensor Kaybi           : SENSOR_OFFLINE: S4 (t = 12.0 s)\n\n";

    const std::string jsonPath = "simulation_data.json";
    if (exportSimulationJson(
            jsonPath,
            kFieldWidthMeters,
            kFieldHeightMeters,
            kDtSeconds,
            kTotalSteps,
            kValidationGateMeters,
            kFaultTimeSeconds,
            initialTargets,
            initialSensors,
            fireControl.battery(),
            frames,
            summaries,
            trackManager.totalRejectedCount())) {
        std::cout << "Faz 8 taktiksel verisi disari aktarildi: " << jsonPath << "\n";
    } else {
        std::cerr << "HATA: " << jsonPath << " dosyasi yazilamadi.\n";
        return 1;
    }

    return 0;
}
