# Roket Dikey İniş Simülasyonu

![tests](https://github.com/EmirhanSaral1903/rockets/actions/workflows/tests.yml/badge.svg)

Rüzgâr ve gürültülü sensörler altında bir roket iticisinin iniş platformuna dikey
olarak inmesini sağlayan 2D ve 3D (6 serbestlik dereceli) simülasyon. Üç farklı
güdüm yöntemi (PID, G-FOLD konveks optimizasyon, pekiştirmeli öğrenme), Kalman
filtresi ile durum ve rüzgâr kestirimi, 3D'de kuaterniyon için hata-durumlu EKF,
inovasyon testleriyle arıza tespiti ve toparlanma (FDIR) ve aerodinamik-farkında
itki tahsisi içerir.

Ayrıntılı yöntem ve sonuçlar için: **[Teknik rapor (RAPOR.md)](RAPOR.md)**

<img src="inis.gif" width="400" alt="2D iniş animasyonu"> <img src="inis3d.gif" width="400" alt="3D iniş animasyonu">

## Öne çıkanlar

| | Sonuç |
|---|---|
| Yakıt-optimal güdüm (G-FOLD) | 2D %100, 3D sensörler + EKF ile %100 (PID: %87 / %82) |
| Rüzgâr kestirimi | 3D güçlü rüzgârda G-FOLD **%85 → %95** (p = 0.013), PID %64 → %81 |
| Model belirsizliği + GNSS kesintisi (3D) | Etkisi anlamsız (p ≥ 0.38); EKF kesintiyi IMU ile köprülüyor |
| Arıza toleransı (FDIR) | GNSS sıçraması / ivmeölçer / altimetre arızasında G-FOLD %29 / %58 / %55 → **%99** |
| Yavaş kayan GNSS sahte sinyali | Tek IMU'lu FDIR yanlış sensörü suçluyor (1 m/s: %34 → **%12**); yedek IMU ile oylama + geri sarma: 1–4 m/s'de **%90** |
| FDIR güvenilirliği | Sensör arızalarında tespit %100, doğru sensör %100, medyan gecikme 0.2–0.8 s, **yanlış alarm 0** |
| Öğrenme | G-FOLD'u taklit eden + PPO ile ince ayarlanan ağ: %92 başarı, ~%20 daha az yakıt |

Bütün karşılaştırmalar aynı senaryolar üzerinde eşleştirilmiştir; istatistiksel
olarak anlamsız farklar aşağıda ayrıca belirtilir.

### Demo: uçuş ortasında GNSS sahte sinyali

Aynı senaryo, aynı rüzgâr. t = 16.9 s'de GNSS konumu 56 m kayıyor. Turuncu halka
roketin kendini sandığı konum. Solda filtre sahte konuma inanıyor, roket "düzeltme"
yapıp platformu 37 m ıskalıyor. Sağda FDIR sıçramayı 0.21 s'de yakalıyor, GNSS
konumunu dışlıyor; roket IMU ve altimetreyle 2.3 m'den iniyor.
(`python demo_fault.py`)

<img src="ariza_demo.gif" width="800" alt="FDIR kapalı ve açık yan yana arızalı iniş">

## Kurulum

    py -3.12 -m venv .venv
    .venv\Scripts\python -m pip install -r requirements.txt
    .venv\Scripts\python -m pip install torch --index-url https://download.pytorch.org/whl/cpu

## Çalıştırma

    .venv\Scripts\python main.py                        # PID + Kalman, animasyon
    .venv\Scripts\python main.py --guidance gfold       # yakıt-optimal güdüm
    .venv\Scripts\python main.py --guidance rl          # eğitilmiş RL ajanı (models/best_model.zip)
    .venv\Scripts\python main3d.py --guidance gfold     # 3D simülasyon
    .venv\Scripts\python main3d.py --estimator ekf      # 3D, sensörler + hata-durumlu EKF
    .venv\Scripts\python main3d.py --guidance gfold --estimator ekf --wind-est   # + rüzgâr kestirimi
    .venv\Scripts\python main3d.py --guidance gfold --estimator ekf --wind-est --monte-carlo 100 --strong-wind
    .venv\Scripts\python main.py --aero                 # aerodinamik-farkında tahsis
    .venv\Scripts\python main.py --estimator raw        # Kalman filtresi kapalı
    .venv\Scripts\python main.py --monte-carlo 100      # başarı oranı testi
    .venv\Scripts\python train_rl.py --bc-episodes 400 --steps 1000000   # RL: taklit + PPO
    .venv\Scripts\python compare.py                     # tüm yöntemleri karşılaştır (2D + 3D)
    .venv\Scripts\python dispersion_analysis.py         # saçılım analizi (model belirsizliği)
    .venv\Scripts\python wind_analysis.py               # rüzgâr kestiriminin etkisi (~20 dk)
    .venv\Scripts\python dispersion3d_analysis.py       # 3D saçılım analizi (paralel, ~8 dk)
    .venv\Scripts\python fault_analysis.py              # arıza toleransı / FDIR (paralel, ~4 dk)
    .venv\Scripts\python drift_analysis.py               # yavaş kayan GNSS sahte sinyali (paralel, ~5 dk)
    .venv\Scripts\python demo_fault.py                  # FDIR kapalı/açık yan yana GIF
    .venv\Scripts\python hil.py                         # SIL: C++ kontrolcü (g++ gerekir)
    .venv\Scripts\python hil.py --port COM5             # HIL: kontrolcü ESP32'de
    .venv\Scripts\python -m pytest -q                   # testler

## Mimari

```
 Sensörler ──► Kestirici ──► Güdüm ──────────► Tahsis + Tutum ──► Fizik
 (IMU, GNSS,   (Kalman /     (PID / G-FOLD /   (eğim, gaz kolu,   (itki, kütle,
  altimetre)    ham)          RL)               gimbal)            sürükleme, rüzgâr)
```

| Dosya | İçerik |
|---|---|
| `landing/rocket.py` | Fizik modeli: itki, gimbal, yakıt, gövde eksenli sürükleme, rüzgâr torku |
| `landing/estimation.py` | Sensör modeli (IMU, GNSS, radar altimetre), Kalman filtresi, rüzgâr kestirimi |
| `landing/controller.py` | PID güdüm, basit ve aerodinamik-farkında tahsis, tutum kontrolü |
| `landing/gfold.py` | G-FOLD benzeri yakıt-optimal yörünge planlayıcı (cvxpy, SOCP) |
| `landing/rl.py` | Gymnasium ortamı ve RL güdüm sınıfı |
| `landing/simulation.py` | Simülasyon döngüsü, rüzgâr modeli, iniş değerlendirmesi |
| `landing/montecarlo.py` | Rastgele senaryolarla toplu test |
| `landing/visualize.py` | Animasyon, sonuç ve kestirim grafikleri |
| `landing3d/rocket3d.py` | 3D fizik: kuaterniyon tutum, Euler denklemi, 2 eksenli gimbal, RCS |
| `landing3d/control3d.py` | 3D PID ve G-FOLD güdüm, kuaterniyon tabanlı tutum kontrolü |
| `landing3d/estimation3d.py` | 3D sensör modeli, hata-durumlu EKF (15 durum, kuaterniyon), 2 eksenli rüzgâr kestirimi |
| `landing3d/dispersion3d.py`, `dispersion3d_analysis.py` | 3D saçılım analizi |
| `landing3d/sim3d.py`, `viz3d.py` | 3D simülasyon, Monte Carlo, animasyon |
| `landing/dispersion.py` | Saçılım analizi: parametre belirsizliği, GNSS kesintisi, duyarlılık |
| `wind_analysis.py` | Rüzgâr kestirimi açık/kapalı eşleştirilmiş karşılaştırma |
| `landing/faults.py`, `landing/fdir.py`, `fault_analysis.py` | Arıza enjeksiyonu, FDIR, arıza analizi |
| `drift_analysis.py` | Yavaş kayan GNSS sahte sinyali: sürüklenme hızı taraması |
| `demo_fault.py` | Arızalı iniş demosu (FDIR kapalı / açık, `ariza_demo.gif`) |
| `landing/parallel.py` | Ortak süreç havuzu (tek iş parçacıklı BLAS; bkz. aşağıdaki not) |
| `landing/external.py`, `hil.py` | Harici kontrolcü köprüsü (SIL süreci veya ESP32 seri port) |
| `firmware/` | ESP32 yazılımı (PlatformIO) ve C++ kontrolcü — [kurulum](firmware/README.md) |
| `sil/` | Aynı C++ kontrolcünün bilgisayar için derlenen sürümü |
| `tests/` | Fizik, kestirim, güdüm ve SIL testleri (GitHub Actions'ta otomatik çalışır) |

## Yöntemler (özet)

Her adımın ayrıntısı, denenen ama işe yaramayan yollar ve öğrenilenler
[RAPOR.md](RAPOR.md)'de.

| Katman | Yöntem | Not |
|---|---|---|
| Güdüm | **PID** | Yükseklikten dikey hız profili + frenleme ileri beslemesi |
| Güdüm | **G-FOLD** | Kayıpsız konveksleştirme (Açıkmeşe & Ploen), SOCP ~8 ms, her saniye yeniden plan |
| Güdüm | **RL (PPO)** | Sıfırdan %11; G-FOLD taklidi (BC) %94; BC + PPO %92 ama ~%20 daha az yakıt |
| Kestirim | **Kalman filtresi** (2D) | IMU 100 Hz + GNSS + altimetre; ham sensöre göre ~8 kat küçük hata |
| Kestirim | **Hata-durumlu EKF** (3D, 15 durum) | Kuaterniyon nominal durumda, filtre küçük dönme hatasını kestirir |
| Kestirim | **Rüzgâr EKF** (2D/3D) | İvmeölçer − bilinen itki = aerodinamik kuvvet → sürükleme modeli tersine çevrilir |
| Güdüme rüzgâr | G-FOLD'a doğrusal sürükleme `a = −k(v − w)` (konveks kalır), PID'e ileri besleme | |
| FDIR | **NIS kapısı** (GNSS, altimetre), **CUSUM** (ivmeölçer sapması), itki verimi (yalnızca tanı) | Bozuk ölçüm filtreye hiç girmez |
| Doğrulama | Monte Carlo, saçılım analizi, eşleştirilmiş McNemar testi, SIL (C++ = Python, 20/20) | |

İki örnek ders:
- **Gecikme de bir hatadır.** GNSS 0.1 s'de bir gelir; bu sürede roket 12 m düşer.
  Ham sensörde yükseklik hatası yüksek hızda 10 m'ye çıkıyordu.
- **Doğru kestirim, doğru karar demek değil.** İtki kaybı %98 doğrulukla
  kestiriliyor, ama bu kestirimi güdüme vermek başarıyı artırmadı (G-FOLD %94 → %93):
  plan temkinlileşip marjinal senaryolarda yakıtı bitiriyor. Kestirim yalnızca tanı
  olarak tutuldu.

## Sonuçlar

Aynı 100 rastgele senaryo (başlangıç: 800–1800 m irtifa, ±200 m yatay sapma,
80–160 m/s düşüş hızı, ±10 m/s ortalama rüzgâr + esinti). `python compare.py` ile
yeniden üretilebilir.

![Karşılaştırma](karsilastirma.png)

| Yöntem | Başarı | Medyan ıskalama | Medyan yakıt |
|---|---|---|---|
| PID / ham sensör | 88/100 (%88) | 3.63 m | 3854 kg |
| PID / Kalman | 87/100 (%87) | 3.60 m | 3846 kg |
| PID / ham sensör, 3× gürültü | 86/100 (%86) | 3.56 m | 3846 kg |
| PID / Kalman, 3× gürültü | 87/100 (%87) | 3.59 m | 3843 kg |
| PID + aero / Kalman | 87/100 (%87) | 3.67 m | 3883 kg |
| **G-FOLD / Kalman** | **100/100 (%100)** | **1.50 m** | 4041 kg |
| G-FOLD + aero / Kalman | 94/100 (%94) | 1.85 m | 4073 kg |
| RL: G-FOLD taklidi (BC) / Kalman | 94/100 (%94) | 2.86 m | 4549 kg |
| RL: taklit + PPO / Kalman | 92/100 (%92) | 3.05 m | **3248 kg** |
| RL: sıfırdan PPO / Kalman¹ | 11/100 (%11) | 26.94 m | 4879 kg |

¹ Önceki eylem aralığıyla eğitilmiş, artık depoda olmayan model; tarihsel kayıt.

**Yorum:**
- **G-FOLD %100** ile açık ara en iyisi ve platform merkezine en yakın iniyor
  (medyan 1.5 m). Bedeli PID'e göre ~%5 fazla yakıt ve her saniye bir
  optimizasyon problemi çözmek.
- **PID %86–88**: basit ve hızlı, ama büyük sapmalı senaryolarda yatay mesafeyi
  zamanında kapatamıyor.
- **Kalman filtresi** kestirimi ~8 kat iyileştiriyor, ancak bu senaryoda başarı
  oranını değiştirmiyor: PID kazançları düşük olduğu için gürültüye zaten dayanıklı.
- **Aerodinamik-farkında tahsis** belirgin kazanç sağlamadı (G-FOLD ile %100 → %94);
  aerodinamik model rüzgârı bilmediği için kendi tahmin hatasını da getiriyor.
- **RL**: sıfırdan PPO %11'de kaldı. G-FOLD'u taklit eden aynı ağ **%94**'e ulaştı.
  Üzerine yapılan PPO ince ayarı başarıyı artırmadı (%92) ama ödüldeki yakıt cezası
  sayesinde **öğretmeni G-FOLD'dan ~%20 daha az yakıt** harcayan bir iniş öğrendi.

**3D sonuçlar** (50 rastgele senaryo, yön ve rüzgâr açısı da rastgele):

| Yöntem | Başarı | Medyan ıskalama | Medyan yakıt |
|---|---|---|---|
| PID 3D | 41/50 (%82) | 4.45 m | 3955 kg |
| **G-FOLD 3D** | **49/50 (%98)** | **2.40 m** | 4320 kg |
| PID 3D + EKF | 41/50 (%82) | 4.54 m | 3951 kg |
| G-FOLD 3D + EKF | 50/50 (%100) | 2.18 m | 4305 kg |
| PID 3D + EKF + rüzgâr kestirimi | 44/50 (%88) | 4.44 m | 3946 kg |
| **G-FOLD 3D + EKF + rüzgâr kestirimi** | **50/50 (%100)** | **1.61 m** | **4192 kg** |

Gerçek durum yerine sensör + EKF kullanmak başarıyı düşürmüyor (G-FOLD'daki
49 → 50 farkı tek senaryodur, gürültü düzeyindedir). Bu senaryolarda rüzgâr
kestirimi G-FOLD'un ıskalamasını ve yakıtını azaltıyor; PID'deki 41 → 44 farkı
(3 düzelen, 0 bozulan, p = 0.25) ise anlamlı değil.

**3D güçlü rüzgâr** (100 senaryo, aynı başlangıçlar, ortalama rüzgâr 6–12 m/s,
esinti 1–5 m/s, sensörler + EKF):

| Yöntem | Başarı | Medyan ıskalama | Düzelen / bozulan | McNemar p |
|---|---|---|---|---|
| PID 3D | %64 | 7.07 m | | |
| PID 3D + rüzgâr kestirimi | %81 | 4.47 m | 17 / 0 | < 0.001 |
| G-FOLD 3D | %85 | 3.41 m | | |
| **G-FOLD 3D + rüzgâr kestirimi** | **%95** | **2.09 m** | 12 / 2 | 0.013 |

### Saçılım analizi (model belirsizliği + GNSS kesintisi)

200 senaryoda gerçek roketin parametreleri nominalden saptırıldı, kontrolcü
nominal modeli kullandı; senaryoların ~%30'unda GNSS 2–6 s kesildi.
`python dispersion_analysis.py` ile yeniden üretilebilir; ayrıntılar
[dispersiyon.md](dispersiyon.md).

![Saçılım analizi](dispersiyon.png)

| Yöntem | Nominal | Saçılım altında |
|---|---|---|
| PID | %87 | %82 |
| G-FOLD | %100 | %94 |

- **Baskın başarısızlık nedeni rüzgâr**, model parametreleri değil: güçlü rüzgâr
  diliminde başarı PID'de %91 → %75, G-FOLD'da %97 → %87 düşüyor.
- Model parametrelerinin etkisi istatistiksel gürültü düzeyinde (her dilimde ~67
  senaryo, yaklaşık ±6 puan). Örneğin PID'in büyük gimbal gecikmesinde *daha iyi*
  görünmesi gerçek bir etki değil, gürültüdür.
- **İtki ekseni kayması taraması** (varsayılan aralığın 3 katına kadar, ±1.5°):
  PID'in integral terimi kaymayı telafi ediyor, başarı değişmiyor. G-FOLD yalnızca
  −1.5°'de %100'den %80'e düşüyor (20 senaryo).

![Başarısızlık sınırı](dispersiyon_tarama.png)

### Rüzgâr kestirimi (aynı 200 saçılım senaryosu)

`python wind_analysis.py` ile yeniden üretilebilir; ayrıntılar [ruzgar.md](ruzgar.md).

| Yöntem | Başarı | Rüzgâr 0–3.3 m/s | 3.3–6.7 m/s | 6.7–10 m/s |
|---|---|---|---|---|
| PID | %82 | %91 | %82 | %73 |
| PID + rüzgâr kestirimi | %87 | %93 | %87 | %80 |
| G-FOLD | %94.5 | %97 | %100 | %87 |
| **G-FOLD + rüzgâr kestirimi** | **%98.5** | %100 | %98 | **%97** |

![Rüzgâr kestirimi sonuçları](ruzgar.png)

Senaryolar aynı olduğu için karşılaştırma eşleştirilmiştir: G-FOLD'da 10 senaryo
düzeldi, 2'si bozuldu (McNemar p = 0.04); PID'de 11 düzeldi, 1 bozuldu (p = 0.006).
Yani iyileşme gürültü değil. Kazanç beklendiği gibi güçlü rüzgârda: G-FOLD'un
güçlü rüzgâr dilimindeki başarısı %87 → %97. Orta dilimdeki %100 → %98 farkı tek
senaryodur.

### 3D saçılım analizi (200 senaryo, sensörler + EKF)

`python dispersion3d_analysis.py` ile yeniden üretilebilir; ayrıntılar
[dispersiyon3d.md](dispersiyon3d.md). "Nominal" sütunu aynı başlangıç ve rüzgârla,
ama saptırılmamış parametreler ve GNSS kesintisi olmadan elde edildi.

| Yöntem | Nominal | Saçılım altında | Medyan ıskalama | Medyan yakıt |
|---|---|---|---|---|
| PID | %84.5 | %85.5 | 3.95 m | 3887 kg |
| PID + rüzgâr kestirimi | %91.5 | %92.5 | 3.57 m | 3884 kg |
| G-FOLD | %95.0 | %95.5 | 2.18 m | 4294 kg |
| **G-FOLD + rüzgâr kestirimi** | **%98.5** | **%97.0** | **1.88 m** | **4069 kg** |

![3D saçılım analizi](dispersiyon3d.png)

- **Model belirsizliği ve GNSS kesintisinin etkisi ölçülemeyecek kadar küçük:**
  dört yöntemde de nominal ile saçılım arasındaki fark eşleştirilmiş testte
  anlamsız (p ≥ 0.38). EKF, 2–6 s'lik GNSS kesintisini IMU ile köprülüyor.
- **Baskın etken yine rüzgâr:** güçlü rüzgâr diliminde PID'de %97 → %84,
  G-FOLD'da %100 → %94.
- **Rüzgâr kestirimi saçılım altında da işe yarıyor:** PID'de 15 senaryo düzeldi,
  1'i bozuldu (p = 0.001). G-FOLD'da başarı farkı (%95.5 → %97, 5 düzelen / 2
  bozulan) anlamlı değil, ama ıskalama 2.18 → 1.88 m ve yakıt ~%5 azalıyor.
- G-FOLD + rüzgâr kestiriminde kalan 6 başarısızlığın yalnızca 1'i platformu
  ıskalama; diğerleri temas hızı ve yakıt. Yani rüzgârla sürüklenme sorunu büyük
  ölçüde çözülmüş, kalan sınır yakıt ve itki payı.
- PID'de "RCS torku" dilimindeki +9 puan gibi ters yönlü farklar gürültü düzeyinde
  (dilim başına ~67 senaryo).

### Arıza toleransı (FDIR, arıza türü başına 100 senaryo)

`python fault_analysis.py` ile yeniden üretilebilir; ayrıntılar [ariza.md](ariza.md).
Güdüm rüzgâr kestirimli PID ve G-FOLD.

| Arıza | PID: FDIR yok → FDIR | G-FOLD: FDIR yok → FDIR |
|---|---|---|
| arıza yok | %87 → %87 | %99 → %99 |
| itki kaybı (%10–25) | %87 → %87 | %94 → %94 |
| GNSS konum sıçraması (20–60 m) | %32 → **%87** | %29 → **%99** |
| ivmeölçer sapması (0.3–1.0 m/s²) | %46 → **%86** | %58 → **%99** |
| altimetre sapması (±10–30 m) | %67 → **%87** | %55 → **%99** |

![Arıza toleransı](ariza.png)

| Arıza | Tespit | Doğru sensör | Medyan gecikme | En kötü |
|---|---|---|---|---|
| itki kaybı (yalnızca tanı) | %98 | %100 | 3.04 s | 15.58 s |
| GNSS konum sıçraması | %100 | %100 | 0.25 s | 0.30 s |
| ivmeölçer sapması | %100 | %100 | 0.83 s | 1.49 s |
| altimetre sapması | %100 | %100 | 0.20 s | 0.20 s |

- FDIR ile üç sensör arızasında başarı, **arızasız düzeye geri dönüyor**
  (eşleştirilmiş testlerde p ≤ 0.001). Örneğin G-FOLD'da GNSS sıçramasında 70
  senaryo düzeldi, hiçbiri bozulmadı.
- **Yanlış alarm yok:** 100 arızasız ve 200 saçılım (model belirsizliği + GNSS
  kesintisi) senaryosunda hiç alarm çıkmadı.
- **İtki kaybı tanılanıyor ama telafi edilmiyor.** Kestirim doğru (%20 kayıp →
  verim 0.80), ama gaz kolunu ve G-FOLD itki sınırını buna göre uyarlamak
  denendi ve **işe yaramadı**: G-FOLD %94 → %93 (3 düzelen / 4 bozulan). İtki
  kaybıyla kalan başarısızlıklar yakıt bitmesi; plana "itki azaldı" demek planı
  daha temkinli yapıp marjinal senaryolarda yakıtı bitiriyor. Bu yüzden kestirim
  yalnızca tanı olarak tutuldu. Tanı geç gelebilir (en kötü 15.6 s): filtre yalnızca
  sürükleme itkiye göre küçükken öğrenir, çünkü ±%30 sürükleme belirsizliği
  aksi hâlde itki kaybı sanılıyordu.
- PID'de altimetre arızasında 6 senaryo FDIR ile bozuldu (26 düzeldi). Toplam
  başarı arızasız düzeyde (%87); bu senaryolar sapmalı altimetreyle şans eseri
  iniyordu.

### Yavaş kayan GNSS sahte sinyali (sürüklenme hızı başına 50 senaryo, G-FOLD)

Dikkatli bir sahte sinyal konumu sıçratmaz; GNSS konumunu ve hızını tutarlı
biçimde, 10 s'de yumuşakça artan bir hızla sürükler. NIS kapısına takılmaz.
`python drift_analysis.py` ile yeniden üretilebilir; ayrıntılar
[suruklenme.md](suruklenme.md).

| Sürüklenme (m/s) | FDIR yok | FDIR, tek IMU | FDIR, yedek IMU | Düzelen / bozulan (yedek IMU) | p |
|---|---|---|---|---|---|
| 0 (arızasız) | %98 | %98 | %98 | 0 / 0 | 1.00 |
| 0.25 | %98 | %98 | %98 | 0 / 0 | 1.00 |
| 0.5 | %80 | %66 | %90 | 6 / 1 | 0.13 |
| 1 | %34 | %12 | **%90** | 29 / 1 | < 0.001 |
| 2 | %12 | %0 | **%90** | 40 / 1 | < 0.001 |
| 4 | %10 | %0 | **%90** | 41 / 1 | < 0.001 |

![Yavaş kayan GNSS sahte sinyali](suruklenme.png)

- **Tek IMU'lu FDIR durumu kötüleştiriyor.** Sürüklenmeyi yakalıyor, ama her
  seferinde ivmeölçeri suçluyor. Sapmayı GNSS'e göre yeniden öğrenince sahte
  sinyali daha hızlı izliyor. Tek IMU ve tek GNSS ile yavaş bir sahte sinyal ve
  ivmeölçer arızası aynı imzayı verir; bu bir eşik ayarı sorunu değil,
  gözlemlenemezlik.
- **Yedek IMU ile oylama:** İki IMU birbiriyle uyumlu ama GNSS'le uyumsuzsa suçlu
  GNSS'tir. Filtre, CUSUM'un kestirdiği arıza başlangıcından önceki kayda geri
  sarılır ve o andan beri yalnızca IMU ile yeniden hesaplanır. Suçlu sensör
  %90–100 doğru bulunuyor; temas anındaki kestirim hatası ~1.2 m.
- **Altimetre hakemliği:** Sürüklenmenin dikey bileşeni yüzünden doğru çalışan
  altimetre dışlanıyordu. Artık altimetre dışlanmadan önce IMU ile ölü hesaba
  karşı denetleniyor. İlk sürüm gerçek altimetre arızalarını GNSS'e yükledi
  (G-FOLD %99 → %6). Bu hata, mevcut arıza analizi yeniden çalıştırılıp eski
  sonuçlarla karşılaştırılınca yakalandı. Düzeltilmiş sürümde önceki arıza
  tabloları birebir aynı.
- **Fark edilemeyen sürüklenme zararsız:** 0.25 m/s'de senaryoların %40'ında
  alarm yok, ama kestirim hatası ~3 m'de kalıyor ve başarı değişmiyor.
- **Kalan %10'un sınırı ölü hesap:** Sahte sinyal uçuşun başında başlarsa inişe
  ~30 s yalnızca IMU ile kalınıyor ve yatay hata 10–20 m'ye çıkıyor.

> **Paralel çalıştırma notu.** numpy/scipy'nin OpenBLAS'ı her süreçte çekirdek
> sayısı kadar iş parçacığı için bellek ayırır (20 çekirdekte süreç başına
> ~3.7 GB, 18 süreçte ~67 GB). Paralel betikler `landing.parallel.make_pool()`
> kullanır; işçiler tek iş parçacığıyla başlar (süreç başına ~100 MB).

## Sonraki adımlar

- **FDIR'i 3D'ye taşımak** ve aynı anda birden fazla arıza.
- **GNSS'ten bağımsız yatay referans** (görsel / radar platform takibi): erken
  başlayan sahte sinyalde ölü hesap sınırını kaldırır.
- **İtki kaybında iniş kararı:** yakıt tahminine göre iptal ya da hedef değiştirme.
- **Birleşik filtre:** rüzgârı ayrı filtre yerine 3D EKF'nin durumuna katmak.
- **Fiziksel sınır:** çok güçlü esintilerde (>15 m/s) en az gazdaki itkinin yanal
  kuvveti rüzgâra yetmiyor; rüzgâra göre iniş penceresi değerlendirilebilir.

## Lisans

Kod [MIT](LICENSE) lisansıyla dağıtılır. Üçüncü taraf veri, görsel ve kütüphaneler kendi lisanslarına tabidir.
