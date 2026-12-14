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
7. **Testler + CI**: pytest (22 test), GitHub Actions.
8. **Teknik rapor** (`RAPOR.md`) ve LinkedIn taslağı (`LINKEDIN_TASLAK.md`, gitignore'da).
9. **Saçılım analizi**: model belirsizliği + GNSS kesintisi. G-FOLD %94, PID %82; baskın etken rüzgâr.
10. **C++ kontrolcü + SIL/HIL**: SIL'de Python ile 20/20 aynı sonuç. ESP32'de **test edilmedi**.

## Dosya yapısı

```
landing/            2D çekirdek
  rocket.py           fizik (itki, gimbal, sürükleme, itki ekseni kayması)
  estimation.py       sensörler, Kalman filtresi, GNSS kesintisi
  controller.py       PID güdüm, tahsis (basit/aero), tutum PD
  gfold.py            G-FOLD planlayıcı (dim=2/3) + 2D güdüm
  rl.py               Gymnasium ortamı, RL güdüm, BC (taklit) fonksiyonları
  simulation.py       simülasyon döngüsü, rüzgâr, değerlendirme
  montecarlo.py       toplu test
  dispersion.py       saçılım analizi
  external.py         SIL/HIL kontrolcü köprüsü
  visualize.py        2D animasyon ve grafikler
landing3d/          3D: rocket3d, control3d, sim3d, viz3d
firmware/           ESP32 (PlatformIO); lib/landing_ctrl = C++ kontrolcü + protokol
sil/                aynı C++ kontrolcünün bilgisayar sürümü
tests/              pytest
models/             best_model.zip (BC+PPO), bc_only.zip (BC); diğerleri gitignore'da
main.py, main3d.py, compare.py, dispersion_analysis.py, hil.py, train_rl.py
RAPOR.md, README.md, karsilastirma.*, dispersiyon*.* 
```

## Çalışma notları

- Ortam: `.venv` (Python 3.12). Çalıştırma: `.venv/Scripts/python ...`
- SIL için `g++` gerekir (MSYS2 UCRT64 kurulu).
- `compare.py` ~25 dk, `dispersion_analysis.py` ~10 dk, RL eğitimi ~15 dk sürer → arka planda çalıştır.
- Yeni özellikten sonra: `python -m pytest -q`, sonra README/RAPOR'daki sayıları güncelle.
- Sonuçları raporlarken dürüst ol: istatistiksel gürültü düzeyindeki farkları "iyileşme" diye sunma.

## Sıradaki adım

- **Şu an:** son `compare.py` sonuçlarını (BC %94, BC+PPO %92 / daha az yakıt, G-FOLD %100)
  ve saçılım analizini README + RAPOR'a işleyip `main`'e pushlamak.
- **Sonra (öneri sırası):**
  1. ESP32 kartta gerçek HIL testi (`firmware/README.md`).
  2. 3D'de hata-durumlu EKF (kuaterniyon kestirimi).
  3. Rüzgâr kestirimi → G-FOLD'a besleme (saçılımda baskın başarısızlık nedeni rüzgâr).
