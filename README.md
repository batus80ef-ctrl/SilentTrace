# SilentTrace — C++20 Pasif Akustik & Sismik Hedef Takip Motoru

**Çoklu sensörlerden gelen varış zamanı farkı (`TDOA`) ölçümlerini Gauss-Newton / Levenberg-Marquardt çözücüsü, 2 modelli adaptif `IMM` Kalman filtresi ve tehdit sınıflandırmasıyla birleştiren C++20 simülasyon ve atış kontrol motoru.**

![C++20](https://img.shields.io/badge/C%2B%2B-20-00599C?style=flat-square&logo=cplusplus&logoColor=white)
![CMake](https://img.shields.io/badge/CMake-3.20%2B-064F8C?style=flat-square&logo=cmake&logoColor=white)
![Tests](https://img.shields.io/badge/Tests-SilentTraceTests-10b981?style=flat-square)
[![Canlı Portfolyo](https://img.shields.io/badge/Portfolyo-batu--portfolio--jet.vercel.app-6366f1?style=flat-square)](https://batu-portfolio-jet.vercel.app)

---

## Screenshots

> `visualizer.html` çıktısından alınan yörünge ve GDOP ekran görüntülerini `docs/screenshots/` klasörüne ekleyebilirsiniz.

<!-- Örnek:
![SilentTrace Visualizer](./docs/screenshots/visualizer.png)
-->

---

## Özellikler (Key Features)

- **Pasif TDOA Konumlandırma:** Akustik ve sismik sensör ağından gelen zaman farkı ölçümleriyle aktif radar yayını yapmadan hedef konumu kestirme.
- **GDOP & Güven Kilidi:** Cramer-Rao alt sınırı (CRLB) tabanlı 1-sigma konum belirsizliği (`gdopMeters`) hesabı ve `maxConfidencePositionSigma` eşiğiyle düşük kaliteli ölçümlerin filtrelenmesi.
- **2 Modelli Adaptif IMM Takip:** Düz uçuş (Constant Velocity) ve manevra rejimleri arasında Gaussian inovasyon olabilirliğiyle anlık mod olasılığı (`muCv`, `muManeuver`) güncelleyen **Interacting Multiple Model** filtresi.
- **Tehdit Sınıflandırma & Atış Kontrolü:** Akustik/sismik enerji oranlarıyla hedef tipi sınıflandırma (`ThreatClassifier`), çoklu iz yönetimi (`TrackManager`) ve önceliklendirilmiş önleme çözümü (`FireControl`).
- **İnteraktif Web Görselleştirici:** Simülasyon karelerini `simulation_data.json` olarak dışa aktarır ve `visualizer.html` üzerinden ham TDOA, standart KF ve IMM yörünge hatalarını (`RMSE`, `Mean`, `Max`) karşılaştırmalı çizer.

## Mimari & Teknik Detaylar

```text
SilentTrace/
├── CMakeLists.txt             # C++20 (-Wall -Wextra -Wpedantic / /W4) static core + tests
├── include/
│   ├── TDOASolver.hpp         # Gauss-Newton / Levenberg-Marquardt TDOA + GDOP (CRLB)
│   ├── KalmanFilter.hpp       # 2D Sabit Hızlı (CV) Kalman Filtresi & inovasyon likelihood
│   ├── IMMTracker.hpp         # 2 Modelli Interacting Multiple Model (Mixing + Predict)
│   ├── ThreatClassifier.hpp   # Akustik/sismik imza tabanlı hedef sınıflandırıcı
│   ├── TrackManager.hpp       # Çoklu hedef iz yaşam döngüsü yönetimi
│   └── FireControl.hpp        # Önceliklendirilmiş önleme ve atış kontrol çözümü
├── src/                       # Çekirdek C++20 implementasyonu ve simülasyon sürücüsü
├── tests/test_silenttrace.cpp # Birim ve regresyon testleri
└── visualizer.html            # simulation_data.json tabanlı etkileşimli 2D sahne
```

## Kurulum & Çalıştırma (Quick Start)

```bash
# 1. Derleme dosyalarını oluşturun ve projeyi derleyin
cmake -S . -B build
cmake --build build --config Release

# 2. Birim testlerini çalıştırın
.\build\Release\SilentTraceTests.exe   # (Linux/macOS: ./build/SilentTraceTests)

# 3. Simülasyonu çalıştırıp JSON çıktısını üretin
.\build\Release\SilentTrace.exe        # (Linux/macOS: ./build/SilentTrace)
```

Ardından `visualizer.html` dosyasını bir yerel sunucu veya tarayıcı üzerinden açarak `simulation_data.json` verisini görselleştirebilirsiniz.
