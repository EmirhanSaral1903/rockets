## 2D (100 rastgele senaryo)

| Yöntem | Başarı | Medyan ıskalama | Medyan yakıt | Hesaplama |
|---|---|---|---|---|
| PID / ham sensör | 88/100 (%88) | 3.63 m | 3854 kg | 33 s |
| PID / Kalman | 87/100 (%87) | 3.60 m | 3846 kg | 96 s |
| PID / ham sensör, 3× gürültü | 86/100 (%86) | 3.56 m | 3846 kg | 24 s |
| PID / Kalman, 3× gürültü | 87/100 (%87) | 3.59 m | 3843 kg | 68 s |
| PID + aero / Kalman | 87/100 (%87) | 3.67 m | 3883 kg | 176 s |
| G-FOLD / Kalman | 100/100 (%100) | 1.50 m | 4041 kg | 229 s |
| G-FOLD + aero / Kalman | 94/100 (%94) | 1.85 m | 4073 kg | 333 s |
| RL: G-FOLD taklidi (BC) / Kalman | 94/100 (%94) | 2.86 m | 4549 kg | 83 s |
| RL: taklit + PPO / Kalman | 92/100 (%92) | 3.05 m | 3248 kg | 34 s |

## 3D (50 rastgele senaryo)

| Yöntem | Başarı | Medyan ıskalama | Medyan yakıt |
|---|---|---|---|
| PID 3D | 41/50 (%82) | 4.45 m | 3955 kg |
| G-FOLD 3D | 49/50 (%98) | 2.40 m | 4320 kg |
