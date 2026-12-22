#include "ThreatClassifier.hpp"

#include <algorithm>
#include <cmath>
#include <iomanip>
#include <sstream>

namespace silenttrace {

std::string_view ThreatClassifier::classToString(ThreatClass threatClass) noexcept {
    switch (threatClass) {
        case ThreatClass::LOW_ALT_UAV:
            return "LOW_ALT_UAV";
        case ThreatClass::ARMORED_VEHICLE:
            return "ARMORED_VEHICLE";
        case ThreatClass::ARTILLERY_CLUTTER:
            return "ARTILLERY_CLUTTER";
    }
    return "UNKNOWN";
}

ClassificationResult ThreatClassifier::classify(const ClassificationInput& input) {
    // 1) Validation Gate disinda kalan ani darbeli / tutarsiz olcumler
    if (!input.passedValidationGate) {
        return ClassificationResult{
            ThreatClass::ARTILLERY_CLUTTER,
            std::string(classToString(ThreatClass::ARTILLERY_CLUTTER)),
            96.5,
            "DÜŞÜK",
            "Validation Gate (>150 m) dışı tutarsız/darbeli sinyal"
        };
    }

    const double ac = std::max(0.0, input.acousticEnergy);
    const double se = std::max(0.0, input.seismicEnergy);
    const double totalEnergy = std::max(ac + se, 1e-6);

    const double acRatio = ac / totalEnergy; // [0..1]
    const double seRatio = se / totalEnergy; // [0..1]
    const double speed = std::max(0.0, input.speedMetersPerSec);
    const double muMan = std::clamp(input.maneuverProbability, 0.0, 1.0);

    // 2) Ozellik tabanli log-olabilirlik skorlari (LOW_ALT_UAV vs ARMORED_VEHICLE)
    //    - Hava hedefi: baskin akustik enerji + yuksek hiz (>70 m/s) + yuksek manevra kabiliyeti
    //    - Zirhli arac: baskin sismik enerji + kara araci hiz bandi (20..68 m/s)
    double uavScore = 3.2 * (acRatio - 0.5);
    double armorScore = 3.2 * (seRatio - 0.5);

    if (input.speedAvailable) {
        // Hiz faktoru: 70 m/s esiginin ustu IHA, 25..65 m/s arasi Zirhli lehine
        const double speedDelta = (speed - 70.0) / 15.0;
        uavScore += 1.6 * std::tanh(speedDelta);
        armorScore -= 1.5 * std::tanh(speedDelta);

        if (speed >= 20.0 && speed <= 65.0) {
            armorScore += 0.65;
        }
    }

    // Yuksek ceviklikli manevra yogunlugu IHA olasiligini destekler
    if (muMan > 0.55) {
        uavScore += 0.45 * muMan;
    }

    // Softmax olasilik donusumu (iki gecerli hedef sinifi arasinda)
    const double maxScore = std::max(uavScore, armorScore);
    const double expUav = std::exp(uavScore - maxScore);
    const double expArmor = std::exp(armorScore - maxScore);
    const double probUav = expUav / (expUav + expArmor);
    const double probArmor = 1.0 - probUav;

    const bool isUav = (probUav >= probArmor);
    const ThreatClass chosen = isUav ? ThreatClass::LOW_ALT_UAV : ThreatClass::ARMORED_VEHICLE;
    double confidence = (isUav ? probUav : probArmor) * 100.0;
    if (!input.speedAvailable) {
        // Ilk adimda henuz hiz vektoru olusmadigi icin guveni hafifce sinirla
        confidence = std::min(confidence, 89.0);
    }
    confidence = std::clamp(confidence, 50.0, 99.5);

    // 3) Tehdit seviyesi tayini
    std::string threatLevel = "ORTA";
    if (chosen == ThreatClass::LOW_ALT_UAV) {
        if (!input.speedAvailable || speed >= 70.0 || muMan > 0.55) {
            threatLevel = "YÜKSEK";
        } else {
            threatLevel = "ORTA";
        }
    } else {
        // Zirhli arac normal seyirde ORTA, aktif manevra sirasinda YÜKSEK tehdit
        threatLevel = (muMan > 0.55) ? "YÜKSEK" : "ORTA";
    }

    // 4) Okunabilir gerekce metni
    std::ostringstream oss;
    oss << std::fixed << std::setprecision(0);
    if (isUav) {
        oss << "Yüksek akustik (%" << (acRatio * 100.0) << ")";
    } else {
        oss << "Güçlü sismik (%" << (seRatio * 100.0) << ")";
    }
    if (input.speedAvailable) {
        oss << " + " << std::setprecision(1) << speed << " m/s hız";
    } else {
        oss << " + hız bekleniyor";
    }
    if (muMan > 0.55) {
        oss << " + aktif manevra";
    }

    return ClassificationResult{
        chosen,
        std::string(classToString(chosen)),
        confidence,
        std::move(threatLevel),
        oss.str()
    };
}

} // namespace silenttrace
