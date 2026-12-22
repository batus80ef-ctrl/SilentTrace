#include "IMMTracker.hpp"

#include <algorithm>
#include <cmath>

namespace silenttrace {

IMMTracker::IMMTracker(
    double cvAccelStdDev,
    double maneuverAccelStdDev,
    double defaultMeasStdDev
) noexcept
    : models_{{
        KalmanFilter{cvAccelStdDev > 0.0 ? cvAccelStdDev : 0.5, defaultMeasStdDev},
        KalmanFilter{maneuverAccelStdDev > 0.0 ? maneuverAccelStdDev : 22.0, defaultMeasStdDev}
    }} {}

void IMMTracker::initialize(
    const Vec2& initialPosition,
    const Vec2& initialVelocity,
    double posStdDev,
    double velStdDev
) noexcept {
    models_[0].initialize(initialPosition, initialVelocity, posStdDev, velStdDev);
    models_[1].initialize(initialPosition, initialVelocity, posStdDev, velStdDev);
    modeProb_ = {0.85, 0.15};
    predictedModeProb_ = modeProb_;
    combinedState_ = models_[0].state();
    initialized_ = true;
}

void IMMTracker::predict(double dt) noexcept {
    if (!initialized_ || !std::isfinite(dt) || dt <= 0.0) {
        return;
    }

    // 1) Karistirma (Interaction / Mixing):
    //    c_bar_j = sum_i Pi[i][j] * mu[i]
    std::array<double, 2> cBar{};
    for (std::size_t j = 0; j < 2; ++j) {
        cBar[j] = std::max(
            transitionMatrix_[0][j] * modeProb_[0] +
            transitionMatrix_[1][j] * modeProb_[1],
            1e-12
        );
    }
    const double cSum = cBar[0] + cBar[1];
    if (cSum > 1e-12 && std::isfinite(cSum)) {
        predictedModeProb_ = {cBar[0] / cSum, 1.0 - (cBar[0] / cSum)};
    } else {
        predictedModeProb_ = {0.5, 0.5};
    }

    std::array<std::array<double, 2>, 2> mixingWeights{};
    for (std::size_t i = 0; i < 2; ++i) {
        for (std::size_t j = 0; j < 2; ++j) {
            mixingWeights[i][j] = (transitionMatrix_[i][j] * modeProb_[i]) / cBar[j];
        }
    }

    const std::array<KalmanFilter::StateVec, 2> prevStates{
        models_[0].state(),
        models_[1].state()
    };
    const std::array<KalmanFilter::Mat4, 2> prevCovs{
        models_[0].covariance(),
        models_[1].covariance()
    };

    std::array<KalmanFilter::StateVec, 2> mixedStates{};
    std::array<KalmanFilter::Mat4, 2> mixedCovs{};

    for (std::size_t j = 0; j < 2; ++j) {
        for (std::size_t k = 0; k < 4; ++k) {
            mixedStates[j][k] =
                mixingWeights[0][j] * prevStates[0][k] +
                mixingWeights[1][j] * prevStates[1][k];
        }

        for (std::size_t i = 0; i < 2; ++i) {
            std::array<double, 4> diff{};
            for (std::size_t k = 0; k < 4; ++k) {
                diff[k] = prevStates[i][k] - mixedStates[j][k];
            }

            const double w = mixingWeights[i][j];
            for (std::size_t r = 0; r < 4; ++r) {
                for (std::size_t c = 0; c < 4; ++c) {
                    mixedCovs[j][r][c] += w * (prevCovs[i][r][c] + diff[r] * diff[c]);
                }
            }
        }

        // Kovaryans simetrisini ve pozitif tanimliligini zorla
        for (std::size_t r = 0; r < 4; ++r) {
            for (std::size_t c = r + 1; c < 4; ++c) {
                const double sym = 0.5 * (mixedCovs[j][r][c] + mixedCovs[j][c][r]);
                mixedCovs[j][r][c] = std::isfinite(sym) ? sym : 0.0;
                mixedCovs[j][c][r] = mixedCovs[j][r][c];
            }
            mixedCovs[j][r][r] = (std::isfinite(mixedCovs[j][r][r]) && mixedCovs[j][r][r] > 1e-9)
                ? mixedCovs[j][r][r]
                : 1e-9;
        }
    }

    // 2) Model-kosullu durum tahmini (Predict):
    for (std::size_t j = 0; j < 2; ++j) {
        models_[j].setStateAndCovariance(mixedStates[j], mixedCovs[j]);
        models_[j].predict(dt);
    }

    combineStates(predictedModeProb_);
}

void IMMTracker::update(const Vec2& measurement, double measStdDev) noexcept {
    if (!std::isfinite(measurement.x) || !std::isfinite(measurement.y)) {
        return;
    }
    if (!initialized_) {
        const double posSig = (std::isfinite(measStdDev) && measStdDev > 1e-3) ? measStdDev : 4.0;
        initialize(measurement, Vec2{0.0, 0.0}, posSig, 150.0);
        return;
    }

    // 3) Mod olcum guncellemesi ve inovasyon olabilirlikleri:
    const std::array<double, 2> likelihoods{
        models_[0].updateWithLikelihood(measurement, measStdDev),
        models_[1].updateWithLikelihood(measurement, measStdDev)
    };

    // 4) Bayes kurali ile mod olasilik guncellemesi (underflow ve sifira bolunme korumali):
    //    mu_j = L_j * c_bar_j / sum_m(L_m * c_bar_m)
    const double u0 = likelihoods[0] * predictedModeProb_[0];
    const double u1 = likelihoods[1] * predictedModeProb_[1];
    const double maxU = std::max(u0, u1);

    if (maxU > 0.0 && std::isfinite(maxU)) {
        const double s0 = u0 / maxU;
        const double s1 = u1 / maxU;
        const double denom = s0 + s1;
        if (denom >= 1e-12 && std::isfinite(denom)) {
            const double p0 = std::clamp(s0 / denom, 1e-4, 1.0 - 1e-4);
            modeProb_ = {p0, 1.0 - p0};
        }
    }

    predictedModeProb_ = modeProb_;
    combineStates(modeProb_);
}

void IMMTracker::step(const Vec2& measurement, double dt, double measStdDev) noexcept {
    if (!initialized_) {
        const double posSig = (measStdDev > 0.0) ? measStdDev : 4.0;
        initialize(measurement, Vec2{0.0, 0.0}, posSig, 150.0);
        return;
    }
    predict(dt);
    update(measurement, measStdDev);
}

void IMMTracker::combineStates(const std::array<double, 2>& weights) noexcept {
    const auto& s0 = models_[0].state();
    const auto& s1 = models_[1].state();
    for (std::size_t k = 0; k < 4; ++k) {
        combinedState_[k] = weights[0] * s0[k] + weights[1] * s1[k];
    }
}

} // namespace silenttrace
