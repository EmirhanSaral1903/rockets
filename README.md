# Roket Dikey İniş Simülasyonu

Rüzgâr ve gürültülü sensörler altında bir roket iticisinin iniş platformuna dikey
olarak inmesini sağlayan 2D simülasyon. Üç farklı güdüm yöntemi (PID, G-FOLD
konveks optimizasyon, pekiştirmeli öğrenme), Kalman filtresi ile durum kestirimi
ve aerodinamik-farkında itki tahsisi içerir.

## Kurulum

    py -3.12 -m venv .venv
    .venv\Scripts\python -m pip install -r requirements.txt
    .venv\Scripts\python -m pip install torch --index-url https://download.pytorch.org/whl/cpu

## Çalıştırma

    .venv\Scripts\python main.py                        # PID + Kalman, animasyon
    .venv\Scripts\python main.py --guidance gfold       # yakıt-optimal güdüm
    .venv\Scripts\python main.py --guidance rl          # RL ajanı (önce eğitim gerekir)
    .venv\Scripts\python main.py --aero                 # aerodinamik-farkında tahsis
    .venv\Scripts\python main.py --estimator raw        # Kalman filtresi kapalı
    .venv\Scripts\python main.py --monte-carlo 100      # başarı oranı testi
    .venv\Scripts\python train_rl.py --steps 2000000    # RL eğitimi (~1 saat)
    .venv\Scripts\python compare.py                     # tüm yöntemleri karşılaştır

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

## Sonuçlar

Güncel karşılaştırma tablosu için `compare.py` çıktısı olan `karsilastirma.md`
ve `karsilastirma.png` dosyalarına bakın.

## Sonraki adımlar

- **3D'ye geçiş:** iki eksenli gimbal, yuvarlanma (roll) kontrolü, kuaterniyon tutum.
- **Gerçek donanım:** ESP32 + IMU ile aktif stabilizasyonlu model roket; buradaki
  Kalman filtresi ve tutum PD'si doğrudan taşınabilir.
- **Rüzgâr kestirimi:** Kalman durumuna rüzgârı ekleyip G-FOLD planına beslemek.
