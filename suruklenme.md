# Yavaş kayan GNSS sahte sinyali — hız başına 50 senaryo (G-FOLD)

Sahte sinyal GNSS konumunu ve hızını tutarlı biçimde sürükler; sürüklenme 10 s'de 0'dan son hıza çıkar, başlangıç 5–20 s, yön rastgele. Hız 0: arızasız (yanlış alarm kontrolü).

## Başarı oranı

| Sürüklenme (m/s) | FDIR yok | FDIR, tek IMU | FDIR, yedek IMU | Yedek IMU: düzelen / bozulan (FDIR yok'a göre) | p |
|---|---|---|---|---|---|
| 0 | %98 | %98 | %98 | 0 / 0 | 1.000 |
| 0.25 | %98 | %98 | %98 | 0 / 0 | 1.000 |
| 0.5 | %80 | %66 | %90 | 6 / 1 | 0.125 |
| 1 | %34 | %12 | %90 | 29 / 1 | 0.000 |
| 2 | %12 | %0 | %90 | 40 / 1 | 0.000 |
| 4 | %10 | %0 | %90 | 41 / 1 | 0.000 |

## Tespit ve ayırma

"Doğru sensör": tüm alarmlar GNSS'i suçluyor. Gecikme sürüklenmenin başlangıcından ilk alarma.

| Sürüklenme (m/s) | Kestirici | Alarm | Doğru sensör | Medyan gecikme | Medyan kestirim hatası (temas) |
|---|---|---|---|---|---|
| 0 | FDIR, tek IMU | 0/50 | – | – | 0.1 m |
| 0 | FDIR, yedek IMU | 0/50 | – | – | 0.1 m |
| 0 | FDIR yok | – | – | – | 0.1 m |
| 0.25 | FDIR, tek IMU | 30/50 | %0 | 10.8 s | 3.6 m |
| 0.25 | FDIR, yedek IMU | 30/50 | %90 | 10.8 s | 3.4 m |
| 0.25 | FDIR yok | – | – | – | 3.2 m |
| 0.5 | FDIR, tek IMU | 49/50 | %0 | 7.0 s | 8.4 m |
| 0.5 | FDIR, yedek IMU | 49/50 | %98 | 7.0 s | 1.0 m |
| 0.5 | FDIR yok | – | – | – | 6.5 m |
| 1 | FDIR, tek IMU | 50/50 | %0 | 3.4 s | 18.5 m |
| 1 | FDIR, yedek IMU | 50/50 | %98 | 3.4 s | 1.2 m |
| 1 | FDIR yok | – | – | – | 12.7 m |
| 2 | FDIR, tek IMU | 50/50 | %0 | 1.9 s | 39.0 m |
| 2 | FDIR, yedek IMU | 50/50 | %100 | 1.9 s | 1.4 m |
| 2 | FDIR yok | – | – | – | 25.4 m |
| 4 | FDIR, tek IMU | 50/50 | %0 | 1.2 s | 130.3 m |
| 4 | FDIR, yedek IMU | 50/50 | %100 | 1.2 s | 1.4 m |
| 4 | FDIR yok | – | – | – | 60.5 m |
