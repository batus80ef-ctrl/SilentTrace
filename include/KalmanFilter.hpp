#pragma once

#include "Vec2.hpp"
#include <array>

namespace silenttrace {

/**
 * @brief TDOA konum olcumlerini yumusatan ve hedef hiz vektorunu (vx, vy)
 *        kestiren 2D Sabit Hizli (Constant Velocity) Kalman Filtresi.
 *
 * Durum vektoru: x = [ px, py, vx, vy ]^T
 * Olcum vektoru: z = [ zx, zy ]^T (TDOA cozucuden gelen konum tahmini)
 */
class KalmanFilter {
public:
    using StateVec = std::array<double, 4>;
    using Mat4 = std::array<std::array<double, 4>, 4>;

    explicit KalmanFilter(double processAccelStdDev = 0.8, double defaultMeasStdDev = 4.0) noexcept;

    /**
     * @brief Filtreyi ilk gecerli olcumle baslatir.
     */
    void initialize(
        const Vec2& initialPosition,
        const Vec2& initialVelocity = {0.0, 0.0},
        double posStdDev = 10.0,
        double velStdDev = 150.0
    ) noexcept;

    /**
     * @brief Zaman guncellemesi (Prediction): x_{k|k-1} = F * x_{k-1|k-1}, P = F * P * F^T + Q.
     */
    void predict(double dt) noexcept;

    /**
     * @brief Olcum guncellemesi (Update): Kalman kazanci K ile durum ve kovaryansi duzeltir.
     *
     * @param measurement TDOA cozucuden gelen ham (x, y) konumu (metre).
     * @param measStdDev  Olcum standart sapmasi (metre). <= 0 ise varsayilan deger kullanilir.
     */
    void update(const Vec2& measurement, double measStdDev = -1.0) noexcept;

    /**
     * @brief Olcum guncellemesini uygular ve IMM mod olasiligi guncellemesi icin
     *        Gaussian inovasyon olabilirligini (likelihood) dondurur.
     */
    [[nodiscard]] double updateWithLikelihood(const Vec2& measurement, double measStdDev = -1.0) noexcept;

    /**
     * @brief IMM karistirma (mixing) adimi icin durum vektoru ve kovaryansi dogrudan ayarlar.
     */
    void setStateAndCovariance(const StateVec& state, const Mat4& covariance) noexcept;

    /**
     * @brief Tek adimda baslatma veya predict + update akisini calistirir.
     */
    void step(const Vec2& measurement, double dt, double measStdDev = -1.0) noexcept;

    /**
     * @brief Olcumun tahmini konuma olan Oklid mesafesini (metre) dondurur.
     */
    [[nodiscard]] double distanceToState(const Vec2& measurement) const noexcept;

    /**
     * @brief Validation Gate: olcumun tahmini konumdan maxGateDistanceMeters icinde
     *        olup olmadigini kontrol eder (sahte sinyal / clutter reddi).
     */
    [[nodiscard]] bool passesValidationGate(
        const Vec2& measurement,
        double maxGateDistanceMeters = 150.0
    ) const noexcept;

    /**
     * @brief Validation Gate kontrolunden gecerse update uygular ve true dondurur;
     *        aksi halde olcumu reddeder ve false dondurur.
     */
    bool tryUpdateWithGate(
        const Vec2& measurement,
        double maxGateDistanceMeters = 150.0,
        double measStdDev = -1.0
    ) noexcept;

    void reset() noexcept;

    [[nodiscard]] bool isInitialized() const noexcept { return initialized_; }
    [[nodiscard]] Vec2 position() const noexcept { return {state_[0], state_[1]}; }
    [[nodiscard]] Vec2 velocity() const noexcept { return {state_[2], state_[3]}; }
    [[nodiscard]] const StateVec& state() const noexcept { return state_; }
    [[nodiscard]] const Mat4& covariance() const noexcept { return covariance_; }

    /**
     * @brief Kovaryans matrisinin konum bilesenlerinden 1-sigma belirsizligi dondurur: sqrt(P_xx + P_yy).
     */
    [[nodiscard]] double positionUncertainty() const noexcept;

private:
    bool initialized_{false};
    double processAccelStdDev_{0.8}; // Surec gurultusu ivme sapmasi sigma_a (m/s^2)
    double defaultMeasStdDev_{4.0};  // Varsayilan TDOA konum olcum sapmasi (metre)

    StateVec state_{};
    Mat4 covariance_{};
};

} // namespace silenttrace
