# Rüzgâr kestirimi (200 saçılım senaryosu)

Senaryolar `dispersiyon.md` ile aynıdır (model belirsizliği + GNSS kesintisi).

| Yöntem | Başarı | 0–3.3 m/s | 3.3–6.7 m/s | 6.7–10 m/s |
|---|---|---|---|---|
| PID | %82 | %91 (75) | %82 (55) | %73 (70) |
| PID + rüzgâr kestirimi | %87 | %93 (75) | %87 (55) | %80 (70) |
| G-FOLD | %94 | %97 (75) | %100 (55) | %87 (70) |
| G-FOLD + rüzgâr kestirimi | %98 | %100 (75) | %98 (55) | %97 (70) |

Parantez içinde dilimdeki senaryo sayısı.

## Eşleştirilmiş karşılaştırma

| | Düzelen | Bozulan | McNemar p |
|---|---|---|---|
| PID | 11 | 1 | 0.006 |
| G-FOLD | 10 | 2 | 0.039 |

Nominal modelde kestirim hatası (örnek senaryo): RMS 1.1 m/s.
