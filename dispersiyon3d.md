# 3D saçılım analizi (200 senaryo)

Gerçek roket parametreleri nominalden rastgele saptırıldı; kontrolcü ve kestirici nominal modeli kullandı. Senaryoların ~%30'unda GNSS 2–6 s kesildi. Tüm koşular sensörler + hata-durumlu EKF ile.

| Parametre | Sapma aralığı |
|---|---|
| kuru kütle | ±5% |
| maks. itki | ±3% |
| özgül itki (Isp) | ±2% |
| sürükleme kats. | ±30% |
| gimbal gecikmesi | ±60% |
| RCS torku | ±30% |
| itki ekseni kayması | ±0.5° (yön rastgele) |
| ortalama rüzgâr | 0–10 m/s, yön rastgele |
| esinti şiddeti | 1–5 m/s |

## Özet

| Yöntem | Nominal | Saçılım altında | Medyan ıskalama | Medyan yakıt |
|---|---|---|---|---|
| PID | %84.5 | %85.5 | 3.95 m | 3887 kg |
| PID + rüzgâr kest. | %91.5 | %92.5 | 3.57 m | 3884 kg |
| G-FOLD | %95.0 | %95.5 | 2.18 m | 4294 kg |
| G-FOLD + rüzgâr kest. | %98.5 | %97.0 | 1.88 m | 4069 kg |

## Eşleştirilmiş karşılaştırmalar

| Karşılaştırma | Düzelen | Bozulan | McNemar p |
|---|---|---|---|
| PID: nominal → saçılım | 6 | 4 | 0.754 |
| PID + rüzgâr kest.: nominal → saçılım | 5 | 3 | 0.727 |
| G-FOLD: nominal → saçılım | 4 | 3 | 1.000 |
| G-FOLD + rüzgâr kest.: nominal → saçılım | 1 | 4 | 0.375 |
| PID: rüzgâr kestirimi (saçılım altında) | 15 | 1 | 0.001 |
| G-FOLD: rüzgâr kestirimi (saçılım altında) | 5 | 2 | 0.453 |

## PID + rüzgâr kest. — saçılım altında %92.5

| Faktör | Küçük sapma | Büyük sapma | Fark |
|---|---|---|---|
| ortalama rüzgâr | %97 | %84 | -13 |
| özgül itki (Isp) | %94 | %90 | -4 |
| itki ekseni kayması | %94 | %90 | -4 |
| esinti şiddeti | %94 | %91 | -3 |
| gimbal gecikmesi | %96 | %93 | -3 |
| kuru kütle | %94 | %93 | -1 |
| maks. itki | %90 | %93 | +3 |
| sürükleme kats. | %91 | %94 | +3 |
| GNSS kesintisi | %91 | %95 | +3 |
| RCS torku | %87 | %96 | +9 |

## G-FOLD + rüzgâr kest. — saçılım altında %97.0

| Faktör | Küçük sapma | Büyük sapma | Fark |
|---|---|---|---|
| ortalama rüzgâr | %100 | %94 | -6 |
| itki ekseni kayması | %100 | %96 | -4 |
| esinti şiddeti | %99 | %94 | -4 |
| maks. itki | %99 | %96 | -3 |
| kuru kütle | %99 | %97 | -1 |
| sürükleme kats. | %99 | %97 | -1 |
| gimbal gecikmesi | %99 | %97 | -1 |
| GNSS kesintisi | %97 | %97 | -1 |
| özgül itki (Isp) | %97 | %99 | +1 |
| RCS torku | %96 | %97 | +1 |

## Başarısızlık nedenleri (saçılım altında)

| Yöntem | Neden (senaryo sayısı) |
|---|---|
| PID | platformu ıskaladı (29), yatay hız çok yüksek (9) |
| PID + rüzgâr kest. | platformu ıskaladı (15), yatay hız çok yüksek (6) |
| G-FOLD | platformu ıskaladı (5), yatay hız çok yüksek (4), dikey hız çok yüksek (2), roket çok eğik (2), yakıt bitti (2) |
| G-FOLD + rüzgâr kest. | yatay hız çok yüksek (4), dikey hız çok yüksek (3), yakıt bitti (3), roket çok eğik (1), platformu ıskaladı (1) |
