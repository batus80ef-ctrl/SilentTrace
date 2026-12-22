#pragma once

#include <string>
#include <string_view>

namespace silenttrace {

/**
 * @brief Otomatik tehdit siniflandirma etiketleri.
 */
enum class ThreatClass {
    LOW_ALT_UAV,
    ARMORED_VEHICLE,
    ARTILLERY_CLUTTER
};

/**
 * @brief Yalnizca sensorlerden ve IMM tracker'dan gozlemlenebilen fiziksel ozellikler.
 *        (Hedefin gercek kimligi asla girdi olarak verilmez.)
 */
struct ClassificationInput {
    double speedMetersPerSec{0.0};
    double acousticEnergy{0.0};
    double seismicEnergy{0.0};
    double maneuverProbability{0.0};
    bool passedValidationGate{true};
    bool speedAvailable{true};
};

/**
 * @brief Tehdit siniflandirma ciktisi, guven yuzdesi ve gerekce metni.
 */
struct ClassificationResult {
    ThreatClass threatClass{ThreatClass::LOW_ALT_UAV};
    std::string classLabel{"LOW_ALT_UAV"};
    double confidence{0.0};           // [0.0 .. 100.0] %
    std::string threatLevel{"ORTA"};  // "YÜKSEK" | "ORTA" | "DÜŞÜK"
    std::string rationale{};
};

/**
 * @brief Akustik/sismik enerji orani, anlik hiz ve manevra yogunlugu kullanarak
 *        hedefleri ve sahte sinyalleri otomatik siniflandiran motor.
 */
class ThreatClassifier {
public:
    [[nodiscard]] static ClassificationResult classify(const ClassificationInput& input);

    [[nodiscard]] static std::string_view classToString(ThreatClass threatClass) noexcept;
};

} // namespace silenttrace
