#pragma once

#include <cmath>

namespace silenttrace {

/**
 * @brief 2 boyutlu Oklid vektoru ve temel lineer cebir islemleri.
 */
struct Vec2 {
    double x{0.0};
    double y{0.0};

    constexpr Vec2() noexcept = default;
    constexpr Vec2(double xVal, double yVal) noexcept : x(xVal), y(yVal) {}

    [[nodiscard]] constexpr Vec2 operator+(const Vec2& rhs) const noexcept {
        return {x + rhs.x, y + rhs.y};
    }

    [[nodiscard]] constexpr Vec2 operator-(const Vec2& rhs) const noexcept {
        return {x - rhs.x, y - rhs.y};
    }

    [[nodiscard]] constexpr Vec2 operator-() const noexcept {
        return {-x, -y};
    }

    [[nodiscard]] constexpr Vec2 operator*(double scalar) const noexcept {
        return {x * scalar, y * scalar};
    }

    [[nodiscard]] inline Vec2 operator/(double scalar) const noexcept {
        if (!std::isfinite(scalar) || std::abs(scalar) < 1e-15) {
            return {0.0, 0.0};
        }
        return {x / scalar, y / scalar};
    }

    constexpr Vec2& operator+=(const Vec2& rhs) noexcept {
        x += rhs.x;
        y += rhs.y;
        return *this;
    }

    constexpr Vec2& operator-=(const Vec2& rhs) noexcept {
        x -= rhs.x;
        y -= rhs.y;
        return *this;
    }

    constexpr Vec2& operator*=(double scalar) noexcept {
        x *= scalar;
        y *= scalar;
        return *this;
    }

    inline Vec2& operator/=(double scalar) noexcept {
        if (!std::isfinite(scalar) || std::abs(scalar) < 1e-15) {
            x = 0.0;
            y = 0.0;
        } else {
            x /= scalar;
            y /= scalar;
        }
        return *this;
    }

    [[nodiscard]] constexpr bool operator==(const Vec2& rhs) const noexcept = default;

    /**
     * @brief Iki vektorun nokta (ic) carpimini hesaplar: a . b = ax*bx + ay*by.
     */
    [[nodiscard]] constexpr double dot(const Vec2& other) const noexcept {
        return x * other.x + y * other.y;
    }

    /**
     * @brief Vektorun Oklid normunun karesini dondurur: ||v||^2 = x^2 + y^2.
     */
    [[nodiscard]] constexpr double normSquared() const noexcept {
        return x * x + y * y;
    }

    /**
     * @brief Vektorun Oklid normunu (uzunlugunu) hesaplar: ||v|| = sqrt(x^2 + y^2).
     */
    [[nodiscard]] inline double norm() const noexcept {
        return std::hypot(x, y);
    }

    /**
     * @brief Bu nokta ile diger nokta arasindaki Oklid mesafesini hesaplar.
     */
    [[nodiscard]] inline double distanceTo(const Vec2& other) const noexcept {
        return (*this - other).norm();
    }

    /**
     * @brief Birim vektoru dondurur; sifira cok yakin normlarda (0, 0) verir.
     */
    [[nodiscard]] inline Vec2 normalized() const noexcept {
        const double n = norm();
        if (n < 1e-12) {
            return {0.0, 0.0};
        }
        return {x / n, y / n};
    }
};

[[nodiscard]] constexpr Vec2 operator*(double scalar, const Vec2& v) noexcept {
    return v * scalar;
}

[[nodiscard]] constexpr double dot(const Vec2& a, const Vec2& b) noexcept {
    return a.dot(b);
}

[[nodiscard]] inline double distance(const Vec2& a, const Vec2& b) noexcept {
    return a.distanceTo(b);
}

} // namespace silenttrace
