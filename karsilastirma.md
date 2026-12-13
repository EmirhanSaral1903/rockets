# Yöntem karşılaştırması (100 rastgele senaryo)

| Yöntem | Başarı | Medyan ıskalama | Medyan yakıt | Hesaplama |
|---|---|---|---|---|
| PID / ham sensör | 88/100 (%88) | 3.63 m | 3854 kg | 5 s |
| PID / Kalman | 87/100 (%87) | 3.60 m | 3846 kg | 17 s |
| PID / ham sensör, 3× gürültü | 86/100 (%86) | 3.56 m | 3846 kg | 4 s |
| PID / Kalman, 3× gürültü | 87/100 (%87) | 3.59 m | 3843 kg | 17 s |
| PID + aero / Kalman | 87/100 (%87) | 3.67 m | 3883 kg | 46 s |
| G-FOLD / Kalman | 99/100 (%99) | 1.29 m | 4065 kg | 82 s |
| G-FOLD + aero / Kalman | 96/100 (%96) | 1.79 m | 4038 kg | 142 s |
| RL (PPO) / Kalman | 11/100 (%11) | 26.94 m | 4879 kg | 56 s |
