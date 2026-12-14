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
| `landing/parallel.py` | Ortak süreç havuzu (tek iş parçacıklı BLAS; bkz. aşağıdaki not) |
| `landing/external.py`, `hil.py` | Harici kontrolcü köprüsü (SIL süreci veya ESP32 seri port) |
| `firmware/` | ESP32 yazılımı (PlatformIO) ve C++ kontrolcü — [kurulum](firmware/README.md) |
| `sil/` | Aynı C++ kontrolcünün bilgisayar için derlenen sürümü |
| `tests/` | Fizik, kestirim, güdüm ve SIL testleri (GitHub Actions'ta otomatik çalışır) |

## Yöntemler ve öğrenilenler

**1. PID güdüm.** Yükseklikten bir dikey hız profili (`v = -sqrt(2·a·h)`),
konumdan bir yatay hız referansı üretir. Profilin gerektirdiği frenleme ivmesi
ileri besleme (feedforward) olarak eklenmeden roket yere 7 m/s ile çarpıyordu.
Yatay döngüde integral kazancı fazla olduğunda roket platform üstünde salınıyordu.

**2. Kalman filtresi.** IMU (100 Hz) ile tahmin, GNSS (10 Hz), radar altimetre ve
tutum referansı ile düzeltme; ivmeölçer ve jiroskop sapmaları da kestirilir.
Kestirim hatası ham sensöre göre ~8 kat küçüktür (konum 1.4 m → 0.17 m, açı
0.34° → 0.06°). Ham sensörde yükseklik hatası yüksek hızda 10 m'ye çıkar:
GNSS 0.1 s'de bir gelir ve bu sürede roket 12 m düşer — **gecikme de bir hatadır**.
Bu senaryoda PID kazançları düşük olduğundan başarı oranına etkisi küçük kalır;
filtrenin değeri `main.py` ile üretilen `*_kestirim.png` grafiklerinde görülür.

**3. Aerodinamik-farkında tahsis.** Hızlı düşen bir roket yatırıldığında gövdeye
çarpan hava, itkinin yanal bileşenine ters kuvvet uygular. Tahsis katmanı her
aday eğim için itki + sürüklemeyi hesaplayıp istenen ivmeye en yakın olanı seçer.

**4. G-FOLD (yakıt-optimal güdüm).** Açıkmeşe & Ploen'in kayıpsız konveksleştirme
yöntemiyle, minimum itki sınırı gibi konveks olmayan kısıtlar içeren problem bir
SOCP'ye dönüştürülür ve ~8 ms'de global optimum bulunur. Her saniye yeniden
planlanır. Öğrenilenler:
- Plan platformun kendisini hedeflerse terminal faza devir çok geç olur; plan
  100 m yukarıdaki bir noktayı hedefler, son kısmı terminal PID yapar.
- Devirde, takip kontrolcüsünün öğrendiği rüzgâr telafisi (integral) terminal
  PID'e aktarılır; yoksa terminal faz rüzgârı sıfırdan öğrenmek zorunda kalır.
- Yere yakın eğim sınırını çok erken daraltmak tüm yöntemlerin ortak darboğazıydı.

**5. Pekiştirmeli öğrenme (PPO).** Ajan sadece güdüm katmanını öğrenir (her 0.1 s'de
istenen ivmeyi seçer); tutum kontrolü diğer yöntemlerle aynıdır, karşılaştırma
adildir. Ödül: platforma yaklaşma ve yavaşlama için potansiyel tabanlı
şekillendirme + başarılı iniş ödülü + temas hatası cezası.
- Sıfırdan PPO: %11. İlk denemede ajan havada asılı kalıp yakıtı bitirmeyi öğrendi.
- **G-FOLD taklidi (behavior cloning):** uzmanın 400 inişi kaydedilip ağ gözetimli
  öğrenmeyle eğitildi → **%94** (100 senaryo, Kalman ile). Değer ağı da uzman getirileriyle önceden eğitilir.
- Taklit + PPO ince ayarı: ilk adımlarda başarı %90'dan %22'ye düştü (keşif ve
  değer hataları öğrenileni bozdu), sonra toparlandı. 100 senaryoluk testte %92
  başarı, ama G-FOLD'dan ~%20 daha az yakıt.

**6. 3D (6 serbestlik derecesi).** Tutum kuaterniyonla tutulur, iki eksenli gimbal
eğimi, soğuk gaz iticileri (RCS) roll dönüşünü kontrol eder. 2D'deki güdüm
yöntemleri vektör hâline getirildi; G-FOLD planlayıcı aynı kodla 2D ve 3D çözer.

**7. Saçılım analizi.** Gerçek roketin parametreleri nominalden rastgele saptırılır
(kütle ±%5, itki ±%3, Isp ±%2, sürükleme ±%30, gimbal gecikmesi ±%60, itki ekseni
kayması ±0.5°); kontrolcü nominal modeli kullanmaya devam eder. Senaryoların
~%30'unda GNSS 2–6 s kesilir (karıştırma senaryosu). Her faktör için küçük ve büyük
sapma dilimlerindeki başarı karşılaştırılır, en kritik parametre için başarısızlık
sınırı taranır. PID %87 → %82, G-FOLD %100 → %94; baskın etken rüzgâr.

**8. SIL / HIL.** PID kontrolcü C++'a taşındı (`float`, ESP32 FPU'su için). Aynı
kaynak kod hem ESP32 yazılımına hem bilgisayar sürecine derlenir. SIL'de C++ ve
Python kontrolcüleri 20/20 senaryoda aynı sonucu verir (maks. gaz kolu farkı
3.5·10⁻⁵, tek duyarlıklı hesaplamadan); tur süresi 0.4 ms (100 Hz bütçesi 10 ms).
ESP32 yazılımı hazır, ancak gerçek donanımda test edilmedi; proje yazılım
(PC) tarafında devam ediyor.

**9. Rüzgâr kestirimi → G-FOLD.** Saçılım analizi başarısızlıkların çoğunun güçlü
rüzgârda olduğunu gösterdi: roket rüzgârı ancak integral terimiyle, geç fark
ediyordu. Rüzgârı ölçen bir sensör yok, ama ivmeölçer toplam kuvveti ölçüyor ve
itki biliniyor; fark aerodinamik kuvvettir. Sürükleme modeli tersine çevrilerek
rüzgâr tek durumlu bir genişletilmiş Kalman filtresiyle kestirilir (nominal
modelde hata ~1 m/s RMS, esintiler izlenebiliyor). Kestirim iki yere beslenir:
- **G-FOLD:** yanal sürükleme bağıl hıza göre doğrusallaştırılıp
  (`a_x = −k(v_x − w)`) plana eklenir; problem konveks kalır. Plan, rüzgâra karşı
  koymak için gereken eğimi eğim sınırı içinde baştan ayırır.
- **PID / terminal faz:** rüzgârın kuvveti ileri besleme ile telafi edilir.
İtki ekseni kayması gibi modellenmemiş yanal kuvvetler de "eşdeğer rüzgâr"
olarak kestirime girer; güdüm için istenen de zaten budur.

![Rüzgâr kestirimi](ruzgar_kestirim.png)

**10. 3D hata-durumlu EKF.** 3D'de kontrolcü önceden gerçek durumu görüyordu.
Artık gövde eksenli IMU, GNSS, altimetre ve tutum referansı modellenir; 15 durumlu
hata-durumlu EKF (konum, hız, 3 bileşenli tutum hatası, ivmeölçer ve jiroskop
sapmaları) çalışır. Kuaterniyon nominal durumda tutulur, filtre yalnızca küçük
dönme hatasını kestirir ve her düzeltmeden sonra kuaterniyona ekler — böylece
kuaterniyon hep birim kalır ve kovaryans tekil olmaz. Kestirim hatası: konum
~0.4 m (ham GNSS ~2.6 m), hız ~0.05 m/s, gövde ekseni ~0.07° (ham 0.3°).

**11. 3D rüzgâr kestirimi.** 2D yöntemin iki yatay eksenli hâli: gövde eksenli
ivmeölçerden bilinen itki çıkarılır, kalan 3 bileşenli aerodinamik ivmeden
rüzgâr vektörü `(wx, wy)` 2 durumlu bir EKF ile kestirilir (hata ~0.7–1.1 m/s
RMS, sapmasız). Kestirim 3D G-FOLD planına (yanal sürükleme, iki eksende) ve
3D PID'e (ileri besleme) beslenir.

**12. 3D saçılım analizi.** 2D analizin 3D karşılığı: kütle, itki, Isp, sürükleme,
gimbal gecikmesi, RCS torku ve iki eksenli itki ekseni kayması (±0.5°, yön
rastgele) saptırılır; ~%30 senaryoda GNSS kesilir; kontrolcü sensörler + EKF ile
çalışır. 2D'den farklı olarak her yöntem **aynı senaryolarda nominal parametrelerle
de** çalıştırılır; böylece model belirsizliğinin etkisi rüzgârdan ayrılır.

**13. Arıza toleransı (FDIR).** Uçuşun ortasında tek bir arıza başlar ve inişe
kadar sürer: itki kaybı, GNSS konum sıçraması (sahte sinyal / alıcı hatası),
ivmeölçer sapması değişimi veya altimetre sabit hatası. Kontrolcü arızadan
habersizdir. Tespit, Kalman filtresinin zaten hesapladığı inovasyonlarla yapılır:
- **Kapı (gating):** ölçüm, tahmine göre olasılık dışıysa (NIS > ki-kare eşiği)
  filtreye uygulanmadan reddedilir; arka arkaya retler sensörü dışlar. Bozuk ölçüm
  filtreye hiç girmediği için kestirim temiz kalır ve suçlu sensör bellidir.
  GNSS konumu ve altimetre için.
- **CUSUM:** küçük ama kalıcı kaymalar için. GNSS hız inovasyonları sürekli aynı
  işaretliyse ivmeölçer sapması değişmiştir. IMU dışlanamaz; bunun yerine sapma
  durumunun kovaryansı büyütülür ve filtre yeni sapmayı yeniden öğrenir.
- **İtki verimi (yalnızca tanı):** ivmeölçerin gövde ekseni bileşeninden motorun
  gerçekte ürettiği itki oranı kestirilir; %10'dan büyük ve 1.5 s süren kayıp
  "itki kaybı" alarmı verir. Kontrolcü bu kestirimi kullanmaz (aşağıya bakın).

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

> **Paralel çalıştırma notu.** numpy/scipy'nin OpenBLAS'ı her süreçte çekirdek
> sayısı kadar iş parçacığı için bellek ayırır (20 çekirdekte süreç başına
> ~3.7 GB, 18 süreçte ~67 GB). Paralel betikler `landing.parallel.make_pool()`
> kullanır; işçiler tek iş parçacığıyla başlar (süreç başına ~100 MB).

## Sonraki adımlar

- **Birleşik filtre:** rüzgârı ayrı filtre yerine 3D EKF'nin durumuna katmak
  (rüzgâr ile tutum/ivmeölçer sapması arasındaki ilişki de kestirilir).
- **Kalan başarısızlıklar:** çok güçlü esintilerde (>15 m/s) en az gazdaki itkinin
  yanal kuvveti rüzgâra yetmiyor; bu fiziksel bir sınır. İniş kararını rüzgâra göre
  vermek (iniş penceresi / iptal mantığı) değerlendirilebilir.
