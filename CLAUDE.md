# Roket dikey iniş simülasyonu — proje durumu

Rüzgâr ve gürültülü sensörler altında roket iticisinin platforma dikey inişi.
Python simülasyonu (2D + 3D), C++ kontrolcü (ESP32). Kod yorumları ve dokümanlar
Türkçe. Depo: github.com/EmirhanSaral1903/rockets (`main`).

## Tamamlanan fazlar

1. **2D simülasyon + PID güdüm**: fizik, kademeli PID, animasyon.
2. **Kalman filtresi**: IMU/GNSS/altimetre sensör modeli; ham sensöre göre ~8 kat iyi kestirim.
3. **Aerodinamik-farkında tahsis**: belirgin kazanç sağlamadı (sonuçlarda açıklandı).
4. **G-FOLD**: konveks optimizasyon (cvxpy/CLARABEL, ~8 ms), 2D/3D ortak planlayıcı. 2D'de %99–100.
5. **RL (PPO)**: sıfırdan %11 → G-FOLD taklidi (BC) %94 → BC+PPO %92, ~%20 daha az yakıt.
6. **3D (6-DOF)**: kuaterniyon, 2 eksenli gimbal, RCS roll. G-FOLD %98, PID %82.
7. **Testler + CI**: pytest, GitHub Actions.
8. **Teknik rapor** (`RAPOR.md`) ve LinkedIn taslağı (`LINKEDIN_TASLAK.md`, gitignore'da).
9. **Saçılım analizi**: model belirsizliği + GNSS kesintisi. G-FOLD %94, PID %82; baskın etken rüzgâr.
10. **C++ kontrolcü + SIL/HIL**: SIL'de Python ile 20/20 aynı sonuç. ESP32 testi kapsam dışı.
11. **Rüzgâr kestirimi → G-FOLD**: ivmeölçer + sürükleme modeliyle tek durumlu EKF
    (`estimation.WindKF`, `RocketState.wind`). G-FOLD'a doğrusal sürükleme (`use_wind=True`),
    PID'e ileri besleme (`wind_ff=True`). Saçılımda G-FOLD %94.5 → %98.5, PID %82 → %87
    (McNemar p 0.04 / 0.006). `wind_analysis.py` → `ruzgar.*`. Varsayılan kapalı.
12. **3D hata-durumlu EKF** (`landing3d/estimation3d.py`, 15 durum): `simulate3d(estimator="ekf")`.
    PID 3D %82, G-FOLD 3D %100 (sensörlerle).
13. **3D rüzgâr kestirimi** (`WindKF3D`, `State3D.wind`, `GFoldGuidance3D(use_wind)`,
    `PIDGuidance3D(wind_ff)`). Güçlü rüzgâr seti (`strong_wind=True`, 100 senaryo):
    G-FOLD %85 → %95 (p 0.013), PID %64 → %81. Standart sette G-FOLD %100 kalır,
    ıskalama 2.18 → 1.61 m.
14. **3D saçılım analizi** (`landing3d/dispersion3d.py`, `dispersion3d_analysis.py`, paralel
    ~8 dk → `dispersiyon3d.*`). Aynı senaryolar nominal + saçılım: parametre/GNSS etkisi
    anlamsız (p ≥ 0.38). Saçılım altında PID %85.5 → %92.5 (kestirimle, p 0.001),
    G-FOLD %95.5 → %97 (anlamsız; ıskalama ve yakıt iyi).
15. **FDIR (2D)**: `landing/faults.py` (arıza enjeksiyonu), `landing/fdir.py` (NIS kapısı +
    CUSUM), `simulate(estimator="fdir", fault=...)`. GNSS sıçraması / ivmeölçer / altimetre:
    G-FOLD %29/%58/%55 → %99, %100 tespit, yanlış alarm 0. İtki kaybı: `ThrustKF` ile
    yalnızca TANI (%98 tespit). Kontrol uyarlaması denendi, işe yaramadı (yakıt sınırı) —
    tekrar deneme. `fault_analysis.py` (~4 dk) → `ariza.*`. Testler: 39.
16. **Demo + README**: `demo_fault.py` → `ariza_demo.gif` (senaryo 26, GNSS sıçraması, FDIR
    kapalı/açık yan yana). README başta "Öne çıkanlar" tablosu + demo; yöntem ayrıntısı RAPOR'da.
17. **Yavaş kayan GNSS sahte sinyali**: `Fault("gnss_drift")` (konum + hız tutarlı, 10 s rampa).
    Tek IMU'lu FDIR ivmeölçeri suçlayıp kötüleştiriyor (1 m/s: %34 → %12). Yedek IMU
    (`Measurements.acc2`, ayrı rastgele akış) ile oylama + CUSUM başlangıcına geri sarma +
    altimetre/GNSS hakemliği → 1–4 m/s'de %90. `estimator="fdir"` artık yedek IMU'lu;
    `"fdir_1imu"` eski davranış. Önceki `ariza.md` birebir aynı kaldı (her FDIR değişikliğinden
    sonra `fault_analysis.py` çalıştırıp eski `ariza.md` ile diff al). `drift_analysis.py` (~5 dk)
    → `suruklenme.*`. Kalan %10: erken başlayan sahte sinyalde ölü hesap sınırı. Testler: 42.

## Dosya yapısı

```
landing/            2D çekirdek
  rocket.py           fizik (itki, gimbal, sürükleme, itki ekseni kayması)
  estimation.py       sensörler, Kalman filtresi, GNSS kesintisi, rüzgâr EKF
  controller.py       PID güdüm, tahsis (basit/aero), tutum PD
  gfold.py            G-FOLD planlayıcı (dim=2/3) + 2D güdüm
  rl.py               Gymnasium ortamı, RL güdüm, BC (taklit) fonksiyonları
  simulation.py       simülasyon döngüsü, rüzgâr, değerlendirme
  montecarlo.py       toplu test
  dispersion.py       saçılım analizi
  external.py         SIL/HIL kontrolcü köprüsü
  visualize.py        2D animasyon ve grafikler
  faults.py, fdir.py   arıza enjeksiyonu, FDIR (inovasyon testleri)
  parallel.py         ortak süreç havuzu (make_pool, tek iş parçacıklı BLAS)
landing3d/          3D: rocket3d, control3d, sim3d, viz3d, estimation3d (ES-EKF)
firmware/           ESP32 (PlatformIO); lib/landing_ctrl = C++ kontrolcü + protokol
sil/                aynı C++ kontrolcünün bilgisayar sürümü
tests/              pytest
models/             best_model.zip (BC+PPO), bc_only.zip (BC); diğerleri gitignore'da
main.py, main3d.py, compare.py, dispersion_analysis.py, dispersion3d_analysis.py, wind_analysis.py, fault_analysis.py, drift_analysis.py, demo_fault.py, hil.py, train_rl.py
RAPOR.md, README.md, ariza_demo.gif, karsilastirma.*, dispersiyon*.* (2D), dispersiyon3d.*, ruzgar*.*, ariza.*, suruklenme.*
```

## Çalışma notları

- Ortam: `.venv` (Python 3.12). Çalıştırma: `.venv/Scripts/python ...`
- SIL için `g++` gerekir (MSYS2 UCRT64 kurulu).
- `compare.py` ~25 dk, `dispersion_analysis.py` ~10 dk, RL eğitimi ~15 dk sürer → arka planda çalıştır.
- Yeni özellikten sonra: `python -m pytest -q`, sonra README/RAPOR'daki sayıları güncelle.
- **Paralel betiklerde `ProcessPoolExecutor`'ı doğrudan kullanma; `landing.parallel.make_pool()`
  kullan.** Aksi hâlde OpenBLAS her süreçte çekirdek sayısı kadar iş parçacığı için bellek
  ayırır (süreç başına ~3.7 GB, 18 süreçte ~67 GB). `make_pool` işçileri tek iş parçacığıyla
  başlatır (süreç başına ~100 MB).
- Sonuçları raporlarken dürüst ol: istatistiksel gürültü düzeyindeki farkları "iyileşme" diye sunma.

## Sıradaki adım

Donanım (ESP32 HIL) adımı **kapsam dışı**: yalnızca PC üzerinde yazılımla devam ediliyor.
`firmware/` ve SIL olduğu gibi kalır; gerçek kart testi planlanmıyor.

Rüzgâr kestirimi (2D + 3D) ve 3D EKF tamamlandı. Öneriler:
1. FDIR'i 3D'ye taşımak; çoklu arıza. GNSS'ten bağımsız yatay referans (görsel/radar).
2. İtki kaybında yakıt tahminine dayalı iniş kararı (iptal / hedef değiştirme).
3. Rüzgârı 3D EKF durumuna katmak (birleşik filtre).
