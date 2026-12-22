#include "KalmanFilter.hpp"

#include <algorithm>
#include <cmath>
#include <numbers>

namespace silenttrace {

namespace {

using Mat4 = std::array<std::array<double, 4>, 4>;

Mat4 makeIdentity4() noexcept {
    return {{
        {{1.0, 0.0, 0.0, 0.0}},
        {{0.0, 1.0, 0.0, 0.0}},
        {{0.0, 0.0, 1.0, 0.0}},
        {{0.0, 0.0, 0.0, 1.0}}
    }};
}

Mat4 multiply4(const Mat4& a, const Mat4& b) noexcept {
    Mat4 out{};
    for (std::size_t i = 0; i < 4; ++i) {
        for (std::size_t k = 0; k < 4; ++k) {
            const double aik = a[i][k];
            for (std::size_t j = 0; j < 4; ++j) {
                out[i][j] += aik * b[k][j];
            }
        }
    }
    return out;
}

Mat4 transpose4(const Mat4& m) noexcept {
    Mat4 out{};
    for (std::size_t i = 0; i < 4; ++i) {
        for (std::size_t j = 0; j < 4; ++j) {
            out[i][j] = m[j][i];
        }
    }
    return out;
}

/**
 * @brief Sayisal yuvarlama hatalarina karsi kovaryans matrisinin simetrisini
 *        (P = 0.5 * (P + P^T)) ve pozitif kosegen tanimliligini zorlar.
 */
void enforceSymmetryAndPosDef(Mat4& p) noexcept {
    for (std::size_t i = 0; i < 4; ++i) {
        for (std::size_t j = i + 1; j < 4; ++j) {
            const double sym = 0.5 * (p[i][j] + p[j][i]);
            p[i][j] = std::isfinite(sym) ? sym : 0.0;
            p[j][i] = p[i][j];
        }
        p[i][i] = (std::isfinite(p[i][i]) && p[i][i] > 1e-9) ? p[i][i] : 1e-9;
    }
}

} // namespace

KalmanFilter::KalmanFilter(double processAccelStdDev, double defaultMeasStdDev) noexcept
    : processAccelStdDev_(processAccelStdDev > 0.0 ? processAccelStdDev : 0.8)
    , defaultMeasStdDev_(defaultMeasStdDev > 0.0 ? defaultMeasStdDev : 4.0) {}

void KalmanFilter::initialize(
    const Vec2& initialPosition,
    const Vec2& initialVelocity,
    double posStdDev,
    double velStdDev
) noexcept {
    const double safePosX = std::isfinite(initialPosition.x) ? initialPosition.x : 0.0;
    const double safePosY = std::isfinite(initialPosition.y) ? initialPosition.y : 0.0;
    const double safeVelX = std::isfinite(initialVelocity.x) ? initialVelocity.x : 0.0;
    const double safeVelY = std::isfinite(initialVelocity.y) ? initialVelocity.y : 0.0;
    state_ = {safePosX, safePosY, safeVelX, safeVelY};

    const double safePosSig = (std::isfinite(posStdDev) && posStdDev > 1e-3) ? posStdDev : 10.0;
    const double safeVelSig = (std::isfinite(velStdDev) && velStdDev > 1e-3) ? velStdDev : 150.0;
    const double pVar = safePosSig * safePosSig;
    const double vVar = safeVelSig * safeVelSig;
    covariance_ = {{
        {{pVar, 0.0,  0.0,  0.0}},
        {{0.0,  pVar, 0.0,  0.0}},
        {{0.0,  0.0,  vVar, 0.0}},
        {{0.0,  0.0,  0.0,  vVar}}
    }};
    enforceSymmetryAndPosDef(covariance_);
    initialized_ = true;
}

void KalmanFilter::predict(double dt) noexcept {
    if (!initialized_ || !std::isfinite(dt) || dt <= 0.0) {
        return;
    }

    // 1) Durum gecis modeli (Sabit Hiz / Constant Velocity):
    //      px_k = px_{k-1} + dt * vx_{k-1}
    //      py_k = py_{k-1} + dt * vy_{k-1}
    //      vx_k = vx_{k-1},  vy_k = vy_{k-1}
    state_[0] += dt * state_[2];
    state_[1] += dt * state_[3];

    const Mat4 F = {{
        {{1.0, 0.0, dt,  0.0}},
        {{0.0, 1.0, 0.0, dt }},
        {{0.0, 0.0, 1.0, 0.0}},
        {{0.0, 0.0, 0.0, 1.0}}
    }};

    // 2) Surekli Beyaz Gurultulu Ivme (CWNA) surec gurultusu kovaryansi Q(dt):
    //    q = sigma_a^2
    const double q = processAccelStdDev_ * processAccelStdDev_;
    const double dt2 = dt * dt;
    const double dt3 = dt2 * dt;
    const double dt4 = dt3 * dt;

    const double qPosPos = 0.25 * dt4 * q;
    const double qPosVel = 0.50 * dt3 * q;
    const double qVelVel = dt2 * q;

    const Mat4 Q = {{
        {{qPosPos, 0.0,     qPosVel, 0.0    }},
        {{0.0,     qPosPos, 0.0,     qPosVel}},
        {{qPosVel, 0.0,     qVelVel, 0.0    }},
        {{0.0,     qPosVel, 0.0,     qVelVel}}
    }};

    // 3) P_{k|k-1} = F * P_{k-1|k-1} * F^T + Q
    const Mat4 fp = multiply4(F, covariance_);
    Mat4 predictedP = multiply4(fp, transpose4(F));

    for (std::size_t i = 0; i < 4; ++i) {
        for (std::size_t j = 0; j < 4; ++j) {
            predictedP[i][j] += Q[i][j];
        }
    }
    enforceSymmetryAndPosDef(predictedP);
    covariance_ = predictedP;
}

void KalmanFilter::update(const Vec2& measurement, double measStdDev) noexcept {
    static_cast<void>(updateWithLikelihood(measurement, measStdDev));
}

double KalmanFilter::updateWithLikelihood(const Vec2& measurement, double measStdDev) noexcept {
    if (!std::isfinite(measurement.x) || !std::isfinite(measurement.y)) {
        return 1e-300;
    }
    if (!initialized_) {
        initialize(measurement);
        return 1.0;
    }

    const double sigma = (std::isfinite(measStdDev) && measStdDev > 1e-3) ? measStdDev : defaultMeasStdDev_;
    const double rVar = sigma * sigma;

    // Gozlem matrisi H = [ 1 0 0 0 ; 0 1 0 0 ] oldugundan:
    //   Yenilik (Innovation): y = z - H * x
    const double innovX = measurement.x - state_[0];
    const double innovY = measurement.y - state_[1];

    // Yenilik kovaryansi S = H * P * H^T + R (2x2 simetrik matris):
    const double s00 = std::max(covariance_[0][0] + rVar, 1e-9);
    const double symCov01 = 0.5 * (covariance_[0][1] + covariance_[1][0]);
    const double s01 = symCov01;
    const double s10 = symCov01;
    const double s11 = std::max(covariance_[1][1] + rVar, 1e-9);

    const double detS = s00 * s11 - s01 * s10;
    if (std::abs(detS) < 1e-18 || !std::isfinite(detS) || detS <= 0.0) {
        return 1e-300;
    }
    const double invDetS = 1.0 / detS;
    const double invS00 =  s11 * invDetS;
    const double invS01 = -s01 * invDetS;
    const double invS10 = -s10 * invDetS;
    const double invS11 =  s00 * invDetS;

    // Gaussian inovasyon olabilirligi (IMM mod olasiligi guncellemesi icin):
    //   L = exp(-0.5 * y^T * S^-1 * y) / (2 * pi * sqrt(det(S)))
    const double nis =
        innovX * (invS00 * innovX + invS01 * innovY) +
        innovY * (invS10 * innovX + invS11 * innovY);
    const double clampedNis = std::clamp(nis, 0.0, 500.0);
    const double likelihood = std::max(
        std::exp(-0.5 * clampedNis) / (2.0 * std::numbers::pi * std::sqrt(detS)),
        1e-300
    );

    // Kalman Kazanci K = P * H^T * S^-1 (4x2 matris)
    std::array<std::array<double, 2>, 4> K{};
    for (std::size_t i = 0; i < 4; ++i) {
        const double p0 = covariance_[i][0];
        const double p1 = covariance_[i][1];
        K[i][0] = p0 * invS00 + p1 * invS10;
        K[i][1] = p0 * invS01 + p1 * invS11;
    }

    // Durum guncellemesi: x_{k|k} = x_{k|k-1} + K * y
    for (std::size_t i = 0; i < 4; ++i) {
        state_[i] += K[i][0] * innovX + K[i][1] * innovY;
    }

    // Sayisal kararli Joseph formu kovaryans guncellemesi:
    //   P_{k|k} = (I - K * H) * P * (I - K * H)^T + K * R * K^T
    Mat4 ikh = makeIdentity4();
    for (std::size_t i = 0; i < 4; ++i) {
        ikh[i][0] -= K[i][0];
        ikh[i][1] -= K[i][1];
    }

    Mat4 updatedP = multiply4(multiply4(ikh, covariance_), transpose4(ikh));
    for (std::size_t i = 0; i < 4; ++i) {
        for (std::size_t j = 0; j < 4; ++j) {
            updatedP[i][j] += rVar * (K[i][0] * K[j][0] + K[i][1] * K[j][1]);
        }
    }
    enforceSymmetryAndPosDef(updatedP);
    covariance_ = updatedP;
    return std::isfinite(likelihood) ? likelihood : 1e-300;
}

void KalmanFilter::setStateAndCovariance(const StateVec& state, const Mat4& covariance) noexcept {
    state_ = state;
    covariance_ = covariance;
    enforceSymmetryAndPosDef(covariance_);
    initialized_ = true;
}

void KalmanFilter::step(const Vec2& measurement, double dt, double measStdDev) noexcept {
    if (!initialized_) {
        const double posSigma = (measStdDev > 0.0) ? measStdDev : defaultMeasStdDev_;
        initialize(measurement, Vec2{0.0, 0.0}, posSigma, 150.0);
        return;
    }
    predict(dt);
    update(measurement, measStdDev);
}

double KalmanFilter::distanceToState(const Vec2& measurement) const noexcept {
    return position().distanceTo(measurement);
}

bool KalmanFilter::passesValidationGate(
    const Vec2& measurement,
    double maxGateDistanceMeters
) const noexcept {
    if (!initialized_) {
        return true;
    }
    return distanceToState(measurement) <= maxGateDistanceMeters;
}

bool KalmanFilter::tryUpdateWithGate(
    const Vec2& measurement,
    double maxGateDistanceMeters,
    double measStdDev
) noexcept {
    if (!passesValidationGate(measurement, maxGateDistanceMeters)) {
        return false;
    }
    update(measurement, measStdDev);
    return true;
}

void KalmanFilter::reset() noexcept {
    initialized_ = false;
    state_ = {};
    covariance_ = {};
}

double KalmanFilter::positionUncertainty() const noexcept {
    if (!initialized_) {
        return 0.0;
    }
    const double trace = covariance_[0][0] + covariance_[1][1];
    return (std::isfinite(trace) && trace > 0.0) ? std::sqrt(trace) : 0.0;
}

} // namespace silenttrace
