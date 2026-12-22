#pragma once

#include "Vec2.hpp"
#include <string_view>

namespace silenttrace {

/// Fiziksel dalga yayilim hizlari (m/s).
inline constexpr double kAcousticWaveSpeed = 343.0;  // Havada akustik ses hizi (20 C)
inline constexpr double kSeismicWaveSpeed  = 1500.0; // Zeminde sismik P-dalgasi hizi

/**
 * @brief Pasif sensor turu.
 */
enum class SensorType {
    ACOUSTIC,
    SEISMIC
};

/**
 * @brief Operasyon sahasina yerlestirilen sabit pasif dinleme sensoru.
 */
class Sensor {
public:
    Sensor(int id, SensorType type, const Vec2& position, double noiseStdDev, bool active = true);

    [[nodiscard]] int id() const noexcept { return id_; }
    [[nodiscard]] SensorType type() const noexcept { return type_; }
    [[nodiscard]] const Vec2& position() const noexcept { return position_; }
    [[nodiscard]] double noiseStdDev() const noexcept { return noiseStdDev_; }
    [[nodiscard]] bool isActive() const noexcept { return active_; }

    void setActive(bool active) noexcept { active_ = active; }

    /**
     * @brief Sensor turune gore fiziksel dalga yayilim hizini (m/s) dondurur.
     */
    [[nodiscard]] double waveSpeed() const noexcept;

    /**
     * @brief Verilen hedef konumu icin gercek varis suresini (ToA = mesafe / dalga_hizi) hesaplar.
     */
    [[nodiscard]] double computeToA(const Vec2& targetPos) const noexcept;

    /**
     * @brief Sensor turunun okunabilir etiketini dondurur.
     */
    [[nodiscard]] std::string_view typeName() const noexcept;

private:
    int id_{0};
    SensorType type_{SensorType::ACOUSTIC};
    Vec2 position_{};
    double noiseStdDev_{0.0}; // Ornekleme/olcum gurultusu standart sapmasi (saniye)
    bool active_{true};       // Sensor ariza toleransi: aktiflik durumu
};

} // namespace silenttrace
