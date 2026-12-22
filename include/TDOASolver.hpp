#pragma once

#include "Sensor.hpp"
#include "Target.hpp"
#include "Vec2.hpp"

#include <cstddef>
#include <optional>
#include <random>
#include <vector>

namespace silenttrace {

/**
 * @brief TDOA Gauss-Newton / Levenberg-Marquardt cozucu yapilandirma parametreleri.
 */
struct SolverConfig {
    std::size_t maxIterations{50};           // Maksimum iterasyon sayisi
    double convergenceThreshold{1e-4};       // Yakinsama adim esigi (metre)
    double initialLambda{1e-3};              // Levenberg-Marquardt baslangic sonumleme faktoru
    double minDistanceEpsilon{1e-6};         // Sensor konumuna cok yakin noktalarda sifira bolunmeyi onler (metre)
    double maxConfidencePositionSigma{25.0}; // KILITLENME icin ust 1-sigma GDOP konum belirsizligi esigi (metre)
    double maxConfidenceNormalizedRms{3.5};  // KILITLENME icin normalize edilmis artik RMS ust esigi
};

struct SignatureMeasurement {
    double acousticEnergy{0.0};
    double seismicEnergy{0.0};
};

/**
 * @brief TDOA konum kestiriminin sonuc ve guvenilirlik metrikleri.
 */
struct SolveResult {
    Vec2 estimatedPosition{};
    std::size_t iterations{0};
    bool converged{false};
    bool highConfidence{false};  // true -> KILITLENDI, false -> DUSUK GUVEN
    double normalizedRms{0.0};   // Gurultu standart sapmasina gore normalize edilmis artik RMS (boyutsuz)
    double rangeResidualRms{0.0}; // Esdeger mesafe farki artigi RMS (metre)
    double gdopMeters{0.0};      // Cramer-Rao alt siniri tabanli tahmini 1-sigma konum belirsizligi (metre)
};

/**
 * @brief Pasif sensor agindan TDOA olcumu ureten ve Levenberg-Marquardt algoritmasi ile
 *        harici kutuphane kullanmadan 2D hedef konumu cozen motor.
 */
class TDOASolver {
public:
    explicit TDOASolver(SolverConfig config = {}) noexcept;

    /**
     * @brief Sensor 0'i referans alarak hedef icin gurultulu TDOA olcum vektoru uretir.
     *
     * Her i >= 1 sensoru icin:
     *   TDOA_i = (ToA_i - ToA_0) + N(0, sigma_i^2)
     *
     * @param sensors   En az 2 sensor iceren sabit pasif sensor dizisi (Sensor 0 referanstir).
     * @param targetPos Hedefin gercek 2D konumu (metre).
     * @param rng       Sifir ortalamali Gaussian gurultusu icin rastgele sayi ureteci.
     * @return          (sensors.size() - 1) elemanli TDOA olcumleri (saniye).
     */
    [[nodiscard]] static std::vector<double> simulateTDOA(
        const std::vector<Sensor>& sensors,
        const Vec2& targetPos,
        std::mt19937_64& rng
    );

    /**
     * @brief Hedef turunun fiziksel akustik/sismik iz profiline gore gurultulu TDOA uretir.
     *        LOW_ALT_UAV -> guclu akustik iz; ARMORED_VEHICLE -> guclu sismik + dusuk akustik iz.
     */
    [[nodiscard]] static std::vector<double> simulateTDOAForTarget(
        const std::vector<Sensor>& sensors,
        const Target& target,
        std::mt19937_64& rng
    );

    /**
     * @brief Aktif akustik ve sismik sensorlerde olculen normalize sinyal enerjisini simule eder.
     *        Arac/IHA ayirt ediciligi icin fiziksel akustik/sismik iz uretir.
     */
    [[nodiscard]] static SignatureMeasurement simulateSignatureForTarget(
        const std::vector<Sensor>& sensors,
        const Target& target,
        std::mt19937_64& rng
    );

    /**
     * @brief Yalnizca aktif (arizasiz) sensorleri suzer.
     */
    [[nodiscard]] static std::vector<Sensor> filterActiveSensors(const std::vector<Sensor>& sensors);

    /**
     * @brief Aktif sensorlerin geometrik agirlik merkezini hesaplar (baslangic tahmini).
     */
    [[nodiscard]] static Vec2 computeSensorCentroid(const std::vector<Sensor>& sensors) noexcept;

    /**
     * @brief Hiperbolik / cok-hizli TDOA denklemlerini Levenberg-Marquardt sonumlu
     *        Gauss-Newton yontemi ile iteratif olarak cozer.
     *
     * @param sensors          En az 4 aktif sensor iceren sabit sensor dizisi (ilk aktif sensor referans).
     * @param tdoaMeasurements Aktif sensorler (1..K-1) icin olculen TDOA vektoru (saniye).
     * @return                 Cozum uretilebilirse SolveResult; < 4 aktif sensor, NaN/Inf veya tekil sistemde std::nullopt.
     */
    [[nodiscard]] std::optional<SolveResult> solve(
        const std::vector<Sensor>& sensors,
        const std::vector<double>& tdoaMeasurements
    ) const;

    [[nodiscard]] const SolverConfig& config() const noexcept { return config_; }

private:
    SolverConfig config_{};
};

} // namespace silenttrace
