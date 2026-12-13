# ESP32 döngüde-donanım (HIL) testi

Simülasyon bilgisayarda çalışır, iniş kontrolcüsü ESP32'de. Her 10 ms'lik kontrol
adımında bilgisayar roketin durumunu seri porttan gönderir, ESP32 gaz kolu ve
gimbal komutunu geri yollar.

```
 Bilgisayar (Python)                         ESP32 (C++)
 ┌──────────────────────┐  "S x y vx ..."   ┌──────────────────────┐
 │ fizik + sensörler +  │ ───────────────►  │ landing::Controller  │
 │ Kalman filtresi      │ ◄───────────────  │ (PID güdüm + tutum)  │
 └──────────────────────┘  "C gaz gimbal"   └──────────────────────┘
```

Kontrolcü kodu (`lib/landing_ctrl/`) bilgisayarda da derlenir (SIL, bkz. `../sil/`).
Böylece aynı kod önce bilgisayarda Python kontrolcüsüyle karşılaştırılır, sonra
donanıma yüklenir.

## Gerekenler

- Herhangi bir ESP32 geliştirme kartı (ESP32-DevKitC, NodeMCU-32S vb.) ve USB kablo
- `pip install platformio pyserial`

## Adımlar

1. **Önce SIL** (donanımsız, bilgisayarda):

       python hil.py --monte-carlo 20

   C++ ve Python kontrolcüleri aynı sonucu vermeli.

2. **Yazılımı yükle:**

       cd firmware
       pio run -t upload

   Kart `esp32dev` değilse `platformio.ini` içindeki `board` satırını değiştirin.

3. **Portu bul:** Aygıt Yöneticisi → Bağlantı noktaları (Windows'ta `COM3`, `COM5`...).
   Seri monitörden elle deneme: `pio device monitor`, sonra `R` yazıp Enter → `OK`.

4. **HIL testini çalıştır:**

       python hil.py --port COM5
       python hil.py --port COM5 --monte-carlo 20

## Neye bakmalı

`hil.py` şunları raporlar:

| Ölçüm | Anlamı | Beklenen |
|---|---|---|
| Aynı sonuç | Python ve ESP32 aynı senaryoda aynı sonucu verdi mi | 20/20 |
| Maks. gaz / gimbal farkı | Tek duyarlıklı (float) hesaplamanın etkisi | < 1e-3 |
| Hesaplama süresi | ESP32'nin kontrolcüyü çalıştırma süresi (`micros()`) | onlarca µs |
| Tur süresi (p99) | Seri iletişim dahil toplam gecikme | < 10 000 µs (100 Hz) |

Tur süresi bütçeyi aşarsa: baud hızını artırın, protokolü ikili (binary)
formata çevirin veya kontrol frekansını düşürün. Gerçek uçuş yazılımlarında bu
tür zamanlama bütçeleri tasarımın merkezindedir.

## Durum

Bu yazılım bilgisayarda SIL ile doğrulandı (C++ kontrolcü, Python ile 20/20
senaryoda aynı sonucu veriyor) ve kontrolcü kodu `-Wdouble-promotion` uyarısı
olmadan derleniyor. **Gerçek bir ESP32 üzerinde henüz test edilmedi.**

## Sonraki adım

ESP32'ye bir IMU (ör. MPU-6050 veya BNO055) bağlayıp gerçek jiroskop verisini
simülasyondaki tutum ölçümünün yerine kullanmak: kartı elle eğdiğinizde
simülasyondaki roketin tepki vermesi.
