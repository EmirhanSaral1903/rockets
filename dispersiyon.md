# Saçılım analizi (200 senaryo)

Gerçek roket parametreleri nominalden rastgele saptırıldı; kontrolcü nominal modeli kullandı. Senaryoların ~%30'unda GNSS 2–6 s kesildi.

| Parametre | Sapma aralığı |
|---|---|
| kuru kütle | ±5% |
| maks. itki | ±3% |
| özgül itki (Isp) | ±2% |
| sürükleme kats. | ±30% |
| gimbal gecikmesi | ±60% |
| itki ekseni kayması | ±0.5° |
| ortalama rüzgâr | 0–10 m/s |
| esinti şiddeti | 1–5 m/s |

## PID — genel başarı %82

| Faktör | Küçük sapma | Büyük sapma | Fark |
|---|---|---|---|
| ortalama rüzgâr | %91 | %75 | -16 |
| esinti şiddeti | %87 | %72 | -15 |
| maks. itki | %85 | %81 | -4 |
| sürükleme kats. | %87 | %82 | -4 |
| kuru kütle | %82 | %79 | -3 |
| itki ekseni kayması | %84 | %82 | -1 |
| GNSS kesintisi | %81 | %84 | +3 |
| özgül itki (Isp) | %76 | %82 | +6 |
| gimbal gecikmesi | %75 | %87 | +12 |

## G-FOLD — genel başarı %94

| Faktör | Küçük sapma | Büyük sapma | Fark |
|---|---|---|---|
| ortalama rüzgâr | %97 | %87 | -10 |
| esinti şiddeti | %99 | %91 | -7 |
| itki ekseni kayması | %97 | %91 | -6 |
| maks. itki | %97 | %93 | -4 |
| GNSS kesintisi | %96 | %92 | -4 |
| özgül itki (Isp) | %94 | %91 | -3 |
| sürükleme kats. | %96 | %93 | -3 |
| kuru kütle | %93 | %96 | +3 |
| gimbal gecikmesi | %93 | %96 | +3 |

## Başarısızlık sınırı: itki ekseni kayması

| Değer | PID | G-FOLD |
|---|---|---|
| -1.50° | %80 | %80 |
| -1.00° | %80 | %95 |
| -0.50° | %80 | %95 |
| +0.00° | %80 | %100 |
| +0.50° | %80 | %100 |
| +1.00° | %80 | %100 |
| +1.50° | %80 | %95 |
