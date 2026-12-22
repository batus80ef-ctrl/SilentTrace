#include "TDOASolver.hpp"

#include <algorithm>
#include <cmath>
#include <stdexcept>

namespace silenttrace {

namespace {

/**
 * @brief Harici kutuphane (Eigen vb.) gerektirmeyen saf C++20 2x2 matris yardimcisi.
 */
struct Mat2x2 {
    double m00{0.0};
    double m01{0.0};
    double m10{0.0};
    double m11{0.0};

    [[nodiscard]] constexpr double determinant() const noexcept {
        return m00 * m11 - m01 * m10;
    }

    /**
     * @brief 2x2 matrisin analitik tersini hesaplar:
     *        A^-1 = (1 / det(A)) * [ m11, -m01; -m10, m00 ]
     *        Determinant tekillik esiginin altindaysa std::nullopt dondurur.
     */
    [[nodiscard]] std::optional<Mat2x2> inverse() const noexcept {
        const double det = determinant();
        if (std::abs(det) < 1e-18 || !std::isfinite(det)) {
            return std::nullopt;
        }
        const double invDet = 1.0 / det;
        return Mat2x2{
             m11 * invDet, -m01 * invDet,
            -m10 * invDet,  m00 * invDet
        };
    }

    [[nodiscard]] constexpr Vec2 multiply(const Vec2& v) const noexcept {
        return {
            m00 * v.x + m01 * v.y,
            m10 * v.x + m11 * v.y
        };
    }
};

struct SystemEvaluation {
    Mat2x2 normalMatrix{};     // H = J^T * J (2x2 Gauss-Newton Hessian yaklasimi)
    Vec2 gradient{};           // g = J^T * r (2x1 maliyet gradyani)
    double cost{0.0};          // J(p) = 0.5 * sum(r_tilde_i^2)
    double rangeSqSum{0.0};    // sum((r_range_i)^2) (metre^2)
};

/**
 * @brief Verilen aday hedef konumu p icin normalize edilmis TDOA artiklarini,
 *        analitik Jacobian matrisini ve normal denklemleri hesaplar.
 */
SystemEvaluation evaluateSystem(
    const std::vector<Sensor>& sensors,
    const std::vector<double>& tdoaMeasurements,
    const Vec2& pos,
    double minDistEps
) noexcept {
    SystemEvaluation eval{};

    const double safeEps = std::max(minDistEps, 1e-6);

    const Sensor& refSensor = sensors[0];
    const Vec2& s0 = refSensor.position();
    const double v0 = std::max(refSensor.waveSpeed(), 1e-3);

    const double dx0 = pos.x - s0.x;
    const double dy0 = pos.y - s0.y;
    const double d0 = std::max(std::hypot(dx0, dy0), safeEps);

    // Referans sensor icin birim yon vektoru ve ToA gradyani:
    //   grad(ToA_0) = (1 / v0) * [(x - x0)/d0, (y - y0)/d0]
    const double ux0 = dx0 / d0;
    const double uy0 = dy0 / d0;

    for (std::size_t i = 1; i < sensors.size(); ++i) {
        const Sensor& sensor = sensors[i];
        const Vec2& si = sensor.position();
        const double vi = std::max(sensor.waveSpeed(), 1e-3);

        const double dxi = pos.x - si.x;
        const double dyi = pos.y - si.y;
        const double di = std::max(std::hypot(dxi, dyi), safeEps);

        const double uxi = dxi / di;
        const double uyi = dyi / di;

        // 1) Fiziksel varis zamani farki modeli:
        //      TDOA_hat_i(p) = d_i(p) / v_i - d_0(p) / v_0
        //    Zaman artigi (saniye):
        //      e_i(p) = TDOA_hat_i(p) - TDOA_meas_i
        const double predictedTdoa = (di / vi) - (d0 / v0);
        const double timeResidual = predictedTdoa - tdoaMeasurements[i - 1];

        // 2) Mesafe farki artigi (metre):
        //      r_range_i(p) = v_i * e_i(p) = (d_i - (v_i / v_0) * d_0) - v_i * TDOA_meas_i
        //    (Ayni tur sensorlerde v_i == v_0 oldugundan dogrudan (d_i - d_0) - v * TDOA_meas_i olur.)
        const double rangeResidual = vi * timeResidual;
        eval.rangeSqSum += rangeResidual * rangeResidual;

        // 3) Maksimum Olabilirlik (MLE) agirliklandirmasi:
        //    Akustik (±0.015 s) ve sismik (±0.004 s) olcumleri tek amac fonksiyonunda
        //    dogru olcekte birlestirmek icin artik, sensorun zaman gurultusu sigma_i ile normalize edilir:
        //      r_tilde_i(p) = e_i(p) / sigma_i
        const double sigma = sensor.noiseStdDev();
        const double invWeight = (sigma > 1e-9) ? (1.0 / sigma) : vi;
        const double weightedResidual = timeResidual * invWeight;

        // 4) Analitik Jacobian satiri J_i = [ d(r_tilde_i)/dx , d(r_tilde_i)/dy ]:
        //      d(d_k)/dx = (x - x_k) / d_k = u_{k,x}
        //      d(d_k)/dy = (y - y_k) / d_k = u_{k,y}
        //    Dolayisiyla:
        //      J_{i,0} = invWeight * ( u_{i,x} / v_i - u_{0,x} / v_0 )
        //      J_{i,1} = invWeight * ( u_{i,y} / v_i - u_{0,y} / v_0 )
        const double jx = invWeight * (uxi / vi - ux0 / v0);
        const double jy = invWeight * (uyi / vi - uy0 / v0);

        // Normal denklemleri dogrudan biriktir: H += J_i^T * J_i, g += J_i^T * r_tilde_i
        eval.normalMatrix.m00 += jx * jx;
        eval.normalMatrix.m01 += jx * jy;
        eval.normalMatrix.m10 += jy * jx;
        eval.normalMatrix.m11 += jy * jy;

        eval.gradient.x += jx * weightedResidual;
        eval.gradient.y += jy * weightedResidual;

        eval.cost += 0.5 * weightedResidual * weightedResidual;
    }

    return eval;
}

} // namespace

TDOASolver::TDOASolver(SolverConfig config) noexcept
    : config_(config) {}

std::vector<Sensor> TDOASolver::filterActiveSensors(const std::vector<Sensor>& sensors) {
    std::vector<Sensor> active;
    active.reserve(sensors.size());
    for (const Sensor& sensor : sensors) {
        if (sensor.isActive()) {
            active.push_back(sensor);
        }
    }
    return active;
}

std::vector<double> TDOASolver::simulateTDOA(
    const std::vector<Sensor>& sensors,
    const Vec2& targetPos,
    std::mt19937_64& rng
) {
    const std::vector<Sensor> activeSensors = filterActiveSensors(sensors);
    if (activeSensors.size() < 2) {
        return {};
    }

    const double refToA = activeSensors[0].computeToA(targetPos);
    std::vector<double> tdoas;
    tdoas.reserve(activeSensors.size() - 1);

    for (std::size_t i = 1; i < activeSensors.size(); ++i) {
        const double sensorToA = activeSensors[i].computeToA(targetPos);
        const double trueTdoa = sensorToA - refToA;

        const double sigma = activeSensors[i].noiseStdDev();
        double noise = 0.0;
        if (sigma > 0.0) {
            std::normal_distribution<double> dist(0.0, sigma);
            noise = dist(rng);
        }

        tdoas.push_back(trueTdoa + noise);
    }

    return tdoas;
}

std::vector<double> TDOASolver::simulateTDOAForTarget(
    const std::vector<Sensor>& sensors,
    const Target& target,
    std::mt19937_64& rng
) {
    const std::vector<Sensor> activeSensors = filterActiveSensors(sensors);
    if (activeSensors.size() < 2) {
        return {};
    }

    const Vec2& targetPos = target.position();
    const double refToA = activeSensors[0].computeToA(targetPos);
    std::vector<double> tdoas;
    tdoas.reserve(activeSensors.size() - 1);

    for (std::size_t i = 1; i < activeSensors.size(); ++i) {
        const double sensorToA = activeSensors[i].computeToA(targetPos);
        const double trueTdoa = sensorToA - refToA;

        double noiseScale = 1.0;
        if (target.type() == TargetType::LOW_ALT_UAV) {
            // Hava hedefi: guclu akustik iz, daha zayif sismik yer kuplaji
            noiseScale = (activeSensors[i].type() == SensorType::ACOUSTIC) ? 1.0 : 1.8;
        } else if (target.type() == TargetType::ARMORED_VEHICLE) {
            // Zirhli arac: guclu sismik yer titresimi, dusuk akustik iz
            noiseScale = (activeSensors[i].type() == SensorType::SEISMIC) ? 0.75 : 1.5;
        }

        const double sigma = activeSensors[i].noiseStdDev() * noiseScale;
        double noise = 0.0;
        if (sigma > 0.0) {
            std::normal_distribution<double> dist(0.0, sigma);
            noise = dist(rng);
        }

        tdoas.push_back(trueTdoa + noise);
    }

    return tdoas;
}

SignatureMeasurement TDOASolver::simulateSignatureForTarget(
    const std::vector<Sensor>& sensors,
    const Target& target,
    std::mt19937_64& rng
) {
    const std::vector<Sensor> activeSensors = filterActiveSensors(sensors);
    if (activeSensors.empty()) {
        return {};
    }

    // Hedef turune ozgu fiziksel kaynak yayin gucu (referans mesafeye normalize):
    //   LOW_ALT_UAV     -> guclu akustik pervane/motor sesi, cok zayif sismik yer kuplaji
    //   ARMORED_VEHICLE -> guclu zemin sismik titresimi, dusuk/boguk akustik iz
    double baseAcoustic = 0.5;
    double baseSeismic = 0.5;
    if (target.type() == TargetType::LOW_ALT_UAV) {
        baseAcoustic = 0.90;
        baseSeismic = 0.12;
    } else if (target.type() == TargetType::ARMORED_VEHICLE) {
        baseAcoustic = 0.24;
        baseSeismic = 0.88;
    }

    std::normal_distribution<double> noiseDist(0.0, 0.045);

    double acSum = 0.0;
    std::size_t acCount = 0;
    double seSum = 0.0;
    std::size_t seCount = 0;

    for (const Sensor& s : activeSensors) {
        // Mesafe azalimindan dolayi hafif olcum varyansi ekle (aktif sensor ortalamasi)
        const double distKm = std::max(s.position().distanceTo(target.position()) / 1000.0, 0.5);
        const double pathFactor = std::clamp(1.0 - 0.025 * (distKm - 3.0), 0.78, 1.15);

        if (s.type() == SensorType::ACOUSTIC) {
            acSum += std::max(0.02, baseAcoustic * pathFactor + noiseDist(rng));
            ++acCount;
        } else {
            seSum += std::max(0.02, baseSeismic * pathFactor + noiseDist(rng));
            ++seCount;
        }
    }

    return SignatureMeasurement{
        (acCount > 0) ? (acSum / static_cast<double>(acCount)) : 0.0,
        (seCount > 0) ? (seSum / static_cast<double>(seCount)) : 0.0
    };
}

Vec2 TDOASolver::computeSensorCentroid(const std::vector<Sensor>& sensors) noexcept {
    Vec2 sum{};
    std::size_t activeCount = 0;
    for (const Sensor& sensor : sensors) {
        if (sensor.isActive()) {
            sum += sensor.position();
            ++activeCount;
        }
    }
    if (activeCount == 0) {
        return {0.0, 0.0};
    }
    return sum / static_cast<double>(activeCount);
}

std::optional<SolveResult> TDOASolver::solve(
    const std::vector<Sensor>& sensors,
    const std::vector<double>& tdoaMeasurements
) const {
    const std::vector<Sensor> activeSensors = filterActiveSensors(sensors);

    // 2D TDOA'da tekil/ikiz hiperbol belirsizligini onlemek icin en az 4 aktif sensor gerekir.
    if (activeSensors.size() < 4 || tdoaMeasurements.size() != activeSensors.size() - 1) {
        return std::nullopt;
    }

    for (const Sensor& s : activeSensors) {
        if (!std::isfinite(s.position().x) || !std::isfinite(s.position().y) ||
            !std::isfinite(s.noiseStdDev()) || s.waveSpeed() <= 0.0) {
            return std::nullopt;
        }
    }
    for (const double meas : tdoaMeasurements) {
        if (!std::isfinite(meas)) {
            return std::nullopt;
        }
    }

    // Baslangic tahmini olarak aktif sensorlerin geometrik agirlik merkezini kullan.
    Vec2 estimate = computeSensorCentroid(activeSensors);
    if (!std::isfinite(estimate.x) || !std::isfinite(estimate.y)) {
        return std::nullopt;
    }
    double lambda = std::max(config_.initialLambda, 1e-9);

    SystemEvaluation currentEval = evaluateSystem(
        activeSensors, tdoaMeasurements, estimate, config_.minDistanceEpsilon
    );
    if (!std::isfinite(currentEval.cost)) {
        return std::nullopt;
    }

    bool converged = false;
    std::size_t iterationsUsed = 0;

    for (std::size_t iter = 0; iter < config_.maxIterations; ++iter) {
        iterationsUsed = iter + 1;

        // Levenberg-Marquardt sonumlu normal matris:
        //   A = J^T * J + lambda * diag(J^T * J)
        // Kosegen elemanlara min 1.0 alt siniri konarak tamamen sifir kosegen durumunda
        // tekillik olusmasi engellenir.
        const Mat2x2 dampedMatrix{
            currentEval.normalMatrix.m00 + lambda * std::max(currentEval.normalMatrix.m00, 1.0),
            currentEval.normalMatrix.m01,
            currentEval.normalMatrix.m10,
            currentEval.normalMatrix.m11 + lambda * std::max(currentEval.normalMatrix.m11, 1.0)
        };

        const std::optional<Mat2x2> invA = dampedMatrix.inverse();
        if (!invA.has_value()) {
            // Matris hala tekilse sonumlemeyi artirarak bir sonraki adimda kurtarmayi dene.
            lambda = std::min(lambda * 10.0, 1e12);
            if (lambda >= 1e12) {
                return std::nullopt;
            }
            continue;
        }

        // Guncelleme adimi: delta_p = -A^-1 * g
        const Vec2 step = invA->multiply(-currentEval.gradient);
        if (!std::isfinite(step.x) || !std::isfinite(step.y)) {
            return std::nullopt;
        }

        const Vec2 candidatePos = estimate + step;
        if (!std::isfinite(candidatePos.x) || !std::isfinite(candidatePos.y)) {
            return std::nullopt;
        }
        const SystemEvaluation candidateEval = evaluateSystem(
            activeSensors, tdoaMeasurements, candidatePos, config_.minDistanceEpsilon
        );
        if (!std::isfinite(candidateEval.cost)) {
            lambda = std::min(lambda * 5.0, 1e9);
            continue;
        }

        const double stepNorm = step.norm();
        if (stepNorm < config_.convergenceThreshold) {
            if (candidateEval.cost <= currentEval.cost) {
                estimate = candidatePos;
                currentEval = candidateEval;
            }
            converged = true;
            break;
        }

        if (candidateEval.cost < currentEval.cost) {
            // Adim basarili: konumu guncelle ve Gauss-Newton'a yaklasmak icin lambdayi dusur.
            estimate = candidatePos;
            currentEval = candidateEval;
            lambda = std::max(lambda * 0.3, 1e-9);
        } else {
            // Adim maliyeti artirdi: reddet ve guven bolgesini daraltmak icin lambdayi artir.
            lambda = std::min(lambda * 5.0, 1e9);
        }
    }

    // Son konumda kovaryans ve artik metriklerini hesapla:
    //   Cov(p) ≈ (J^T * J)^-1  (metre^2)
    //   GDOP_pos = sqrt(trace(Cov(p))) = sqrt(sigma_x^2 + sigma_y^2)
    const std::size_t numMeasurements = tdoaMeasurements.size();
    const double normalizedRms = std::sqrt(
        (2.0 * currentEval.cost) / static_cast<double>(numMeasurements)
    );
    const double rangeResidualRms = std::sqrt(
        currentEval.rangeSqSum / static_cast<double>(numMeasurements)
    );

    double gdopMeters = 1e6;
    const std::optional<Mat2x2> covariance = currentEval.normalMatrix.inverse();
    bool validCovariance = false;
    if (covariance.has_value()) {
        const double trace = covariance->m00 + covariance->m11;
        if (covariance->m00 >= 0.0 && covariance->m11 >= 0.0 && trace >= 0.0 && std::isfinite(trace)) {
            gdopMeters = std::sqrt(trace);
            validCovariance = std::isfinite(gdopMeters);
        }
    }

    const bool inPlausibleBounds =
        std::isfinite(estimate.x) && std::isfinite(estimate.y) &&
        estimate.x >= -2000.0 && estimate.x <= 12000.0 &&
        estimate.y >= -2000.0 && estimate.y <= 12000.0;

    const bool highConfidence =
        converged &&
        inPlausibleBounds &&
        validCovariance &&
        (gdopMeters <= config_.maxConfidencePositionSigma) &&
        (normalizedRms <= config_.maxConfidenceNormalizedRms);

    return SolveResult{
        estimate,
        iterationsUsed,
        converged,
        highConfidence,
        normalizedRms,
        rangeResidualRms,
        gdopMeters
    };
}

} // namespace silenttrace
