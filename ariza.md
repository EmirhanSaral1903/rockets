# Arıza toleransı (FDIR) — arıza türü başına 100 senaryo

Güdüm: G-FOLD / PID, ikisi de rüzgâr kestirimiyle. Arıza uçuş sırasında başlar ve inişe kadar sürer; kontrolcü arızadan habersizdir.

| Arıza | Büyüklük | Başlangıç |
|---|---|---|
| itki kaybı | %10–25 | 3–15 s |
| GNSS konum sıçraması | 20–60 m, yön rastgele | 5–25 s |
| ivmeölçer sapması | 0.3–1.0 m/s², yön rastgele | 5–25 s |
| altimetre sapması | ±10–30 m | baştan |

## Başarı oranı

| Arıza | Yöntem | FDIR yok | FDIR | Düzelen / bozulan | McNemar p |
|---|---|---|---|---|---|
| arıza yok | PID | %87 | %87 | 0 / 0 | 1.000 |
| arıza yok | G-FOLD | %99 | %99 | 0 / 0 | 1.000 |
| itki kaybı | PID | %87 | %87 | 0 / 0 | 1.000 |
| itki kaybı | G-FOLD | %94 | %94 | 0 / 0 | 1.000 |
| GNSS konum sıçraması | PID | %32 | %87 | 56 / 1 | 0.000 |
| GNSS konum sıçraması | G-FOLD | %29 | %99 | 70 / 0 | 0.000 |
| ivmeölçer sapması | PID | %46 | %86 | 42 / 2 | 0.000 |
| ivmeölçer sapması | G-FOLD | %58 | %99 | 41 / 0 | 0.000 |
| altimetre sapması | PID | %67 | %87 | 26 / 6 | 0.001 |
| altimetre sapması | G-FOLD | %55 | %99 | 44 / 0 | 0.000 |

## Tespit

Gecikme arıza başlangıcından ilk alarma kadar ölçülür (altimetrede: altimetrenin ilk ölçümünden).

| Arıza | Tespit oranı | Doğru sensör | Medyan gecikme | En kötü gecikme |
|---|---|---|---|---|
| itki kaybı | %98 | %100 | 3.04 s | 15.58 s |
| GNSS konum sıçraması | %100 | %100 | 0.25 s | 0.30 s |
| ivmeölçer sapması | %100 | %100 | 0.83 s | 1.49 s |
| altimetre sapması | %100 | %100 | 0.20 s | 0.20 s |

## Yanlış alarm

| Senaryo | Yöntem | Alarm veren senaryo | Başarı (FDIR yok → FDIR) |
|---|---|---|---|
| arıza yok (100) | PID | 0 | %87 → %87 |
| arıza yok (100) | G-FOLD | 0 | %99 → %99 |
| saçılım + GNSS kesintisi (200) | PID | 0 | %87.0 → %87.0 |
| saçılım + GNSS kesintisi (200) | G-FOLD | 0 | %98.5 → %98.5 |
