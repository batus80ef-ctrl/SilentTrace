#include "TrackManager.hpp"

#include <algorithm>
#include <cmath>
#include <limits>

namespace silenttrace {

namespace {

struct AssociationCandidate {
    std::size_t trackIdx{0};
    std::size_t detIdx{0};
    double distance{0.0};
};

} // namespace

TrackManager::TrackManager(double validationGateMeters) noexcept
    : validationGateMeters_(validationGateMeters > 0.0 ? validationGateMeters : 150.0) {}

void TrackManager::registerTrack(
    int id,
    TargetType type,
    const Vec2& priorPosition,
    double stdKfAccelStdDev,
    double immCvAccelStdDev,
    double immManeuverAccelStdDev
) {
    tracks_.push_back(Track{
        id,
        type,
        priorPosition,
        0,
        KalmanFilter{stdKfAccelStdDev, 4.0},
        IMMTracker{immCvAccelStdDev, immManeuverAccelStdDev, 4.0}
    });
}

void TrackManager::processStep(
    double currentTime,
    double dt,
    const std::vector<Detection>& detections,
    std::vector<TrackSnapshot>& outSnapshots,
    std::vector<RejectedSignal>& outRejected
) {
    outSnapshots.clear();
    outRejected.clear();

    if (tracks_.empty()) {
        return;
    }

    // 1) Tum baslatilmis izlerde Standart KF ve IMM tahmin adimi
    for (Track& track : tracks_) {
        if (track.imm.isInitialized()) {
            track.imm.predict(dt);
        }
        if (track.stdKalman.isInitialized()) {
            track.stdKalman.predict(dt);
        }
    }

    // 2) Nearest Neighbor + Validation Gate eslestirmesi
    std::vector<AssociationCandidate> candidates;
    candidates.reserve(tracks_.size() * detections.size());
    std::vector<double> minDistPerDetection(detections.size(), std::numeric_limits<double>::max());

    for (std::size_t ti = 0; ti < tracks_.size(); ++ti) {
        const Track& track = tracks_[ti];
        const Vec2 refPos = track.imm.isInitialized()
            ? track.imm.position()
            : track.priorHint;

        const double gateRadius = track.imm.isInitialized()
            ? validationGateMeters_
            : std::max(validationGateMeters_, 500.0);

        for (std::size_t di = 0; di < detections.size(); ++di) {
            const Vec2& detPos = detections[di].position;
            if (!std::isfinite(detPos.x) || !std::isfinite(detPos.y)) {
                continue;
            }
            const double dist = refPos.distanceTo(detPos);
            if (!std::isfinite(dist)) {
                continue;
            }
            minDistPerDetection[di] = std::min(minDistPerDetection[di], dist);

            if (dist <= gateRadius) {
                candidates.push_back(AssociationCandidate{ti, di, dist});
            }
        }
    }

    std::sort(
        candidates.begin(),
        candidates.end(),
        [](const AssociationCandidate& a, const AssociationCandidate& b) {
            return a.distance < b.distance;
        }
    );

    // 3) Birebir Nearest Neighbor atamasi
    std::vector<bool> trackAssigned(tracks_.size(), false);
    std::vector<bool> detAssigned(detections.size(), false);
    std::vector<std::optional<Detection>> assignedDetForTrack(tracks_.size());

    for (const AssociationCandidate& cand : candidates) {
        if (trackAssigned[cand.trackIdx] || detAssigned[cand.detIdx]) {
            continue;
        }
        trackAssigned[cand.trackIdx] = true;
        detAssigned[cand.detIdx] = true;
        assignedDetForTrack[cand.trackIdx] = detections[cand.detIdx];
    }

    // 4) Eslenen olcumlerle IMM + Standart KF guncelle ve fiziksel ozelliklerle otomatik siniflandir
    outSnapshots.reserve(tracks_.size());
    for (std::size_t ti = 0; ti < tracks_.size(); ++ti) {
        Track& track = tracks_[ti];
        TrackSnapshot snap{};
        snap.trackId = track.id;
        snap.targetType = track.type;

        if (assignedDetForTrack[ti].has_value()) {
            const Detection& det = *assignedDetForTrack[ti];
            const double measSigma = std::clamp(det.gdopMeters, 2.5, 50.0);

            if (!track.imm.isInitialized()) {
                track.imm.initialize(det.position, Vec2{0.0, 0.0}, measSigma, 150.0);
                track.stdKalman.initialize(det.position, Vec2{0.0, 0.0}, measSigma, 150.0);
            } else {
                track.imm.update(det.position, measSigma);
                track.stdKalman.update(det.position, measSigma);
            }

            ++track.measurementCount;
            snap.updatedFromMeasurement = true;
            snap.associatedRawPos = det.position;
            snap.iterations = det.iterations;
            snap.gdopMeters = det.gdopMeters;
            snap.highConfidence = det.highConfidence;
            snap.acousticEnergy = det.acousticEnergy;
            snap.seismicEnergy = det.seismicEnergy;
        }

        snap.stdKfPos = track.stdKalman.isInitialized() ? track.stdKalman.position() : track.priorHint;
        snap.stdKfVel = track.stdKalman.velocity();
        snap.immPos = track.imm.isInitialized() ? track.imm.position() : track.priorHint;
        snap.immVel = track.imm.velocity();
        snap.degradedNoLock = !snap.updatedFromMeasurement;
        snap.muCv = track.imm.muCV();
        snap.muManeuver = track.imm.muManeuver();
        snap.activeMode = snap.degradedNoLock ? "DEGRADED" : std::string(track.imm.activeMode());
        snap.isManeuvering = !snap.degradedNoLock && track.imm.isManeuvering();

        // Tehdit siniflandirici yalnizca gozlemlenebilir fiziksel verileri kullanir
        const bool speedAvailable = (track.measurementCount >= 2);
        snap.classification = ThreatClassifier::classify(ClassificationInput{
            snap.immVel.norm(),
            snap.acousticEnergy,
            snap.seismicEnergy,
            snap.muManeuver,
            true,
            speedAvailable
        });

        outSnapshots.push_back(snap);
    }

    // 5) Eslesmeyen veya Validation Gate disinda kalan olcumleri ARTILLERY_CLUTTER olarak siniflandir
    for (std::size_t di = 0; di < detections.size(); ++di) {
        if (!std::isfinite(detections[di].position.x) || !std::isfinite(detections[di].position.y)) {
            continue;
        }
        if (!detAssigned[di]) {
            ++totalRejectedCount_;
            const ClassificationResult clutterClass = ThreatClassifier::classify(ClassificationInput{
                0.0,
                detections[di].acousticEnergy,
                detections[di].seismicEnergy,
                0.0,
                false,
                false
            });
            outRejected.push_back(RejectedSignal{
                currentTime,
                detections[di].position,
                minDistPerDetection[di],
                "REDDEDİLEN_SAHTE_SINYAL",
                clutterClass
            });
        }
    }
}

} // namespace silenttrace
