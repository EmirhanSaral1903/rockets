# Roket Dikey İniş Simülasyonu

![tests](https://github.com/EmirhanSaral1903/rockets/actions/workflows/tests.yml/badge.svg)

Rüzgâr ve gürültülü sensörler altında bir roket iticisinin iniş platformuna dikey
olarak inmesini sağlayan 2D ve 3D (6 serbestlik dereceli) simülasyon. Üç farklı
güdüm yöntemi (PID, G-FOLD konveks optimizasyon, pekiştirmeli öğrenme), Kalman
filtresi ile durum kestirimi ve aerodinamik-farkında itki tahsisi içerir.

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
    .venv\Scripts\python main.py --aero                 # aerodinamik-farkında tahsis
    .venv\Scripts\python main.py --estimator raw        # Kalman filtresi kapalı
    .venv\Scripts\python main.py --monte-carlo 100      # başarı oranı testi
    .venv\Scripts\python train_rl.py --bc-episodes 400 --steps 1000000   # RL: taklit + PPO
    .venv\Scripts\python compare.py                     # tüm yöntemleri karşılaştır (2D + 3D)
    .venv\Scripts\python dispersion_analysis.py         # saçılım analizi (model belirsizliği)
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
| `landing/estimation.py` | Sensör modeli (IMU, GNSS, radar altimetre) ve Kalman filtresi |
| `landing/controller.py` | PID güdüm, basit ve aerodinamik-farkında tahsis, tutum kontrolü |
| `landing/gfold.py` | G-FOLD benzeri yakıt-optimal yörünge planlayıcı (cvxpy, SOCP) |
| `landing/rl.py` | Gymnasium ortamı ve RL güdüm sınıfı |
| `landing/simulation.py` | Simülasyon döngüsü, rüzgâr modeli, iniş değerlendirmesi |
| `landing/montecarlo.py` | Rastgele senaryolarla toplu test |
| `landing/visualize.py` | Animasyon, sonuç ve kestirim grafikleri |
| `landing3d/rocket3d.py` | 3D fizik: kuaterniyon tutum, Euler denklemi, 2 eksenli gimbal, RCS |
| `landing3d/control3d.py` | 3D PID ve G-FOLD güdüm, kuaterniyon tabanlı tutum kontrolü |
| `landing3d/sim3d.py`, `viz3d.py` | 3D simülasyon, Monte Carlo, animasyon |
| `landing/dispersion.py` | Saçılım analizi: parametre belirsizliği, GNSS kesintisi, duyarlılık |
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
  öğrenmeyle eğitildi → **%92**. Değer ağı da uzman getirileriyle önceden eğitilir.
- Taklit + PPO ince ayarı: ilk adımlarda başarı %90'dan %22'ye düştü (keşif ve
  değer hataları öğrenileni bozdu), sonra toparlanıp %92.5'e çıktı.

**6. 3D (6 serbestlik derecesi).** Tutum kuaterniyonla tutulur, iki eksenli gimbal
eğimi, soğuk gaz iticileri (RCS) roll dönüşünü kontrol eder. 2D'deki güdüm
yöntemleri vektör hâline getirildi; G-FOLD planlayıcı aynı kodla 2D ve 3D çözer.

**7. Saçılım analizi.** Gerçek roketin parametreleri nominalden rastgele saptırılır
(kütle ±%5, itki ±%3, Isp ±%2, sürükleme ±%30, gimbal gecikmesi ±%60, itki ekseni
kayması ±0.5°); kontrolcü nominal modeli kullanmaya devam eder. Senaryoların
~%30'unda GNSS 2–6 s kesilir (karıştırma senaryosu). Her faktör için küçük ve büyük
sapma dilimlerindeki başarı karşılaştırılır, en kritik parametre için başarısızlık
sınırı taranır. PID bu koşullarda %87'den %82'ye düşer.

**8. SIL / HIL.** PID kontrolcü C++'a taşındı (`float`, ESP32 FPU'su için). Aynı
kaynak kod hem ESP32 yazılımına hem bilgisayar sürecine derlenir. SIL'de C++ ve
Python kontrolcüleri 20/20 senaryoda aynı sonucu verir (maks. gaz kolu farkı
3.5·10⁻⁵, tek duyarlıklı hesaplamadan); tur süresi 0.4 ms (100 Hz bütçesi 10 ms).
ESP32 yazılımı hazır, ancak gerçek donanımda henüz test edilmedi.

## Sonuçlar

Aynı 100 rastgele senaryo (başlangıç: 800–1800 m irtifa, ±200 m yatay sapma,
80–160 m/s düşüş hızı, ±10 m/s ortalama rüzgâr + esinti). `python compare.py` ile
yeniden üretilebilir.

![Karşılaştırma](karsilastirma.png)

| Yöntem | Başarı | Medyan ıskalama | Medyan yakıt | Hesaplama |
|---|---|---|---|---|
| PID / ham sensör | 88/100 (%88) | 3.63 m | 3854 kg | 5 s |
| PID / Kalman | 87/100 (%87) | 3.60 m | 3846 kg | 17 s |
| PID / ham sensör, 3× gürültü | 86/100 (%86) | 3.56 m | 3846 kg | 4 s |
| PID / Kalman, 3× gürültü | 87/100 (%87) | 3.59 m | 3843 kg | 17 s |
| PID + aero / Kalman | 87/100 (%87) | 3.67 m | 3883 kg | 46 s |
| G-FOLD / Kalman | 99/100 (%99) | 1.29 m | 4065 kg | 82 s |
| G-FOLD + aero / Kalman | 96/100 (%96) | 1.79 m | 4038 kg | 142 s |
| RL: sıfırdan PPO / Kalman | 11/100 (%11) | 26.94 m | 4879 kg | 56 s |
| RL: G-FOLD taklidi* | %92 | – | – | – |

\* Eğitim ortamında 50 senaryoda ölçüldü; 100 senaryoluk Kalman'lı karşılaştırma için
`python compare.py` çalıştırın.

**Yorum:**
- **G-FOLD %99** ile açık ara en iyisi ve platform merkezine en yakın iniyor
  (medyan 1.3 m). Bedeli ~%5 fazla yakıt ve daha fazla hesaplama: her saniye bir
  optimizasyon problemi çözülüyor.
- **PID %87–88**: basit ve hızlı, ama büyük sapmalı senaryolarda yatay mesafeyi
  zamanında kapatamıyor.
- **Kalman filtresi** kestirimi ~8 kat iyileştiriyor, ancak bu senaryoda başarı
  oranını değiştirmiyor: PID kazançları düşük olduğu için gürültüye zaten dayanıklı.
- **Aerodinamik-farkında tahsis** bu senaryolarda belirgin kazanç sağlamadı;
  G-FOLD ile birlikte %99 → %96 (fark 100 senaryoda istatistiksel gürültü
  düzeyinde). Aerodinamik model rüzgârı bilmediği için tahmin hatası da var.
- **RL**: sıfırdan PPO %11'de kaldı (yavaşlamayı öğrendi, platforma yönelmeyi
  öğrenemedi). G-FOLD'u taklit ederek başlatılan aynı ağ %92'ye ulaştı: güçlü bir
  klasik çözüm varken RL'nin en verimli kullanımı onu taklit edip üzerine inşa etmek.

**3D sonuçlar** (50 rastgele senaryo, yön ve rüzgâr açısı da rastgele):

| Yöntem | Başarı | Medyan ıskalama | Medyan yakıt |
|---|---|---|---|
| PID 3D | %82 | 4.45 m | 3955 kg |
| G-FOLD 3D | %98 | 2.40 m | 4320 kg |

## Sonraki adımlar

- **3D'de Kalman filtresi:** kuaterniyon için hata-durumlu (error-state) EKF.
- **Gerçek donanımda HIL:** `firmware/` yazılımını bir ESP32'ye yükleyip
  `hil.py --port` ile test etmek; sonra gerçek bir IMU bağlamak.
- **Rüzgâr kestirimi:** Kalman durumuna rüzgârı ekleyip G-FOLD planına beslemek.
