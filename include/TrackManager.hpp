#pragma once

#include "IMMTracker.hpp"
#include "KalmanFilter.hpp"
#include "Target.hpp"
#include "ThreatClassifier.hpp"
#include "Vec2.hpp"

#include <cstddef>
#include <optional>
#include <string>
#include <vector>

namespace silenttrace {

/**
 * @brief TDOA cozucuden elde edilen tek bir aday hedef tespiti ve gozlenen imza enerjisi.
 */
struct Detection {
    Vec2 position{};
    double gdopMeters{4.0};
    std::size_t iterations{0};
    bool highConfidence{false};
    double acousticEnergy{0.0};
    double seismicEnergy{0.0};
};

/**
 * @brief Validation Gate tarafindan reddedilen sahte sinyal (clutter/decoy) kaydi.
 */
struct RejectedSignal {
    double time{0.0};
    Vec2 position{};
    double nearestTrackDistance{0.0};
    std::string status{"REDDEDİLEN_SAHTE_SINYAL"};
    ClassificationResult classification{};
};

/**
 * @brief Bir zaman adiminda tek bir iz icin Standart KF, IMM ve Tehdit Siniflandirma ozeti.
 */
struct TrackSnapshot {
    int trackId{0};
    TargetType targetType{TargetType::LOW_ALT_UAV};

    Vec2 stdKfPos{};
    Vec2 stdKfVel{};

    Vec2 immPos{};
    Vec2 immVel{};
    double muCv{0.85};
    double muManeuver{0.15};
    std::string activeMode{"DUZ_UCUS"};
    bool isManeuvering{false};

    double acousticEnergy{0.0};
    double seismicEnergy{0.0};
    ClassificationResult classification{};

    std::optional<Vec2> associatedRawPos{};
    std::size_t iterations{0};
    double gdopMeters{0.0};
    bool highConfidence{false};
    bool updatedFromMeasurement{false};
    bool degradedNoLock{false};
};

/**
 * @brief Coklu hedef izleme, Nearest Neighbor veri eslestirme, Validation Gate,
 *        IMM takip ve otomatik tehdit siniflandirma yoneticisi.
 */
class TrackManager {
public:
    explicit TrackManager(double validationGateMeters = 150.0) noexcept;

    void registerTrack(
        int id,
        TargetType type,
        const Vec2& priorPosition,
        double stdKfAccelStdDev = 0.8,
        double immCvAccelStdDev = 0.5,
        double immManeuverAccelStdDev = 22.0
    );

    void processStep(
        double currentTime,
        double dt,
        const std::vector<Detection>& detections,
        std::vector<TrackSnapshot>& outSnapshots,
        std::vector<RejectedSignal>& outRejected
    );

    [[nodiscard]] double validationGateMeters() const noexcept { return validationGateMeters_; }
    [[nodiscard]] std::size_t totalRejectedCount() const noexcept { return totalRejectedCount_; }

private:
    struct Track {
        int id{0};
        TargetType type{TargetType::LOW_ALT_UAV};
        Vec2 priorHint{};
        std::size_t measurementCount{0};
        KalmanFilter stdKalman;
        IMMTracker imm;
    };

    double validationGateMeters_{150.0};
    std::size_t totalRejectedCount_{0};
    std::vector<Track> tracks_;
};

} // namespace silenttrace
