#pragma once

#include "KalmanFilter.hpp"
#include "Vec2.hpp"

#include <array>
#include <string_view>

namespace silenttrace {

/**
 * @brief 2 Modelli Interacting Multiple Model (IMM) Adaptif Takip Motoru.
 *
 * - Model 0 (CV): Dusuk surec gurultulu (dusuk Q) sabit hizli duz ucus modeli.
 * - Model 1 (Maneuver): Yuksek surec gurultulu (yuksek Q) manevra/kacinma modeli.
 *
 * Her adimda Bayes kurali ve Markov gecis matrisi ile mod olasiliklari
 * (mu_CV, mu_Maneuver) dinamik olarak guncellenir ve nihai durum tahmini
 * iki modelin olasilik agirlikli birlesimi olarak uretilir.
 */
class IMMTracker {
public:
    explicit IMMTracker(
        double cvAccelStdDev = 0.5,
        double maneuverAccelStdDev = 22.0,
        double defaultMeasStdDev = 4.0
    ) noexcept;

    void initialize(
        const Vec2& initialPosition,
        const Vec2& initialVelocity = {0.0, 0.0},
        double posStdDev = 10.0,
        double velStdDev = 150.0
    ) noexcept;

    /**
     * @brief IMM Etkilesim/Karistirma (Mixing) ve Model Tahmin (Prediction) adimi.
     */
    void predict(double dt) noexcept;

    /**
     * @brief Mod kosullu olcum guncellemesi, olabilirlik tabanli mod olasiligi
     *        guncellemesi ve durum birlestirme (Combination) adimi.
     */
    void update(const Vec2& measurement, double measStdDev = -1.0) noexcept;

    void step(const Vec2& measurement, double dt, double measStdDev = -1.0) noexcept;

    [[nodiscard]] bool isInitialized() const noexcept { return initialized_; }
    [[nodiscard]] Vec2 position() const noexcept { return {combinedState_[0], combinedState_[1]}; }
    [[nodiscard]] Vec2 velocity() const noexcept { return {combinedState_[2], combinedState_[3]}; }

    [[nodiscard]] double muCV() const noexcept { return modeProb_[0]; }
    [[nodiscard]] double muManeuver() const noexcept { return modeProb_[1]; }
    [[nodiscard]] bool isManeuvering() const noexcept { return modeProb_[1] > 0.55; }
    [[nodiscard]] std::string_view activeMode() const noexcept {
        return isManeuvering() ? "MANEVRA" : "DUZ_UCUS";
    }

private:
    void combineStates(const std::array<double, 2>& weights) noexcept;

    bool initialized_{false};
    std::array<KalmanFilter, 2> models_;

    // Markov mod gecis olasilik matrisi Pi[i][j] = P(M_k = j | M_{k-1} = i)
    std::array<std::array<double, 2>, 2> transitionMatrix_{{
        {{0.90, 0.10}},
        {{0.15, 0.85}}
    }};

    std::array<double, 2> modeProb_{{0.85, 0.15}};
    std::array<double, 2> predictedModeProb_{{0.85, 0.15}};
    KalmanFilter::StateVec combinedState_{};
};

} // namespace silenttrace
