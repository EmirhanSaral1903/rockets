# Roket İticisinin Dikey İnişi için Güdüm, Kestirim ve Kontrol Yöntemlerinin Karşılaştırılması

*Teknik rapor — simülasyon çalışması*

## Özet

Bu çalışmada, yeniden kullanılabilir bir roket iticisinin rüzgâr ve gürültülü
sensörler altında iniş platformuna dikey olarak inmesi problemi 2D ve 3D (6
serbestlik dereceli) simülasyonlarla incelenmiştir. Üç güdüm yaklaşımı —
kademeli PID, G-FOLD tipi konveks optimizasyon ve pekiştirmeli öğrenme (PPO) —
aynı tutum kontrolcüsü ve aynı rastgele senaryolar üzerinde karşılaştırılmıştır.
Durum kestirimi için IMU, GNSS ve radar altimetre verisini birleştiren bir Kalman
filtresi kullanılmıştır. Yakıt-optimal G-FOLD güdümü 2D'de %100, 3D'de %98
başarıya ulaşırken PID %82–88 aralığında kalmıştır. Sıfırdan eğitilen PPO ajanı
%11'de kalmış, G-FOLD'u taklit eden ajan %94'e ulaşmış, PPO ile ince ayar
yapılan sürümü ise %92 başarıyla G-FOLD'dan ~%20 daha az yakıt harcamıştır.
Model belirsizliği ve GNSS kesintisi altında yapılan saçılım analizinde G-FOLD
%94, PID %82 başarı göstermiş; başarısızlıkların baskın nedeninin model
parametreleri değil rüzgâr olduğu görülmüştür. PID kontrolcü ESP32 için C++'a
taşınmış ve döngüde-yazılım (SIL) testinde Python sürümüyle aynı sonuçları
vermiştir. Ardından ivmeölçer ve sürükleme modelinden rüzgâr kestirilip G-FOLD
planına ve terminal faza beslenmiş; aynı saçılım senaryolarında G-FOLD başarısı
%94.5'ten %98.5'e, PID %82'den %87'ye çıkmıştır (eşleştirilmiş McNemar testinde
anlamlı). 3D modele 15 durumlu hata-durumlu EKF eklenmiş, sensörlerle de G-FOLD
3D başarısı korunmuştur (%100). Rüzgâr kestirimi iki yatay eksenle 3D'ye de
taşınmış; güçlü rüzgâr senaryolarında 3D G-FOLD %85'ten %95'e, 3D PID %64'ten
%81'e çıkmıştır. 3D saçılım analizinde (200 senaryo) model belirsizliği ve
GNSS kesintisinin başarıya ölçülebilir etkisi bulunmamış, baskın etkenin yine
rüzgâr olduğu doğrulanmıştır; G-FOLD + rüzgâr kestirimi saçılım altında %97
başarı göstermiştir. Son olarak Kalman inovasyonlarına dayanan bir arıza
tespit, ayırma ve toparlanma (FDIR) katmanı eklenmiştir. GNSS konum sıçraması,
ivmeölçer sapması ve altimetre hatası %100 oranında, doğru sensörle ve en geç
1.5 s içinde tespit edilmiş, başarı arızasız düzeye (G-FOLD %99) geri
dönmüştür; arızasız ve saçılım senaryolarında yanlış alarm görülmemiştir.
Kapıya takılmayan, yavaş kayan bir GNSS sahte sinyalinin tek IMU ile ivmeölçer
arızasından ayırt edilemediği gösterilmiştir: tek IMU'lu FDIR yanlış sensörü
suçlayıp sonucu kötüleştirmiştir (1 m/s'de %34 → %12). Yedek IMU ile oylama
ve geri sarma eklenince 1–4 m/s sürüklenmede başarı %10–34'ten %90'a çıkmıştır.
Fark edilemeyen sürüklenme hızlarında ise kestirim hatası ~3 m'de kalmış ve
başarı etkilenmemiştir.

## 1. Problem

Roket, 800–1800 m irtifada, platformdan 200 m'ye kadar yatay uzaklıkta ve
80–160 m/s düşüş hızıyla başlar. Ortalama 10 m/s'ye kadar rüzgâr ve buna eklenen
rastgele esinti (Ornstein–Uhlenbeck süreci) vardır. İniş başarılı sayılır, eğer:

| Ölçüt | Sınır |
|---|---|
| Dikey temas hızı | < 3 m/s |
| Yatay temas hızı | < 2 m/s |
| Eğim açısı | < 5° |
| Platform merkezine uzaklık | < 10 m |
| Yakıt | bitmemiş olmalı |

Araç parametreleri Falcon 9 birinci kademesinin ölçeklenmiş bir versiyonudur:
20 t kuru kütle, 6 t yakıt, 845 kN tek motor, %20 minimum gaz, ±8° gimbal.
Minimum gaz sınırı nedeniyle araç yere yakın havada asılı kalamaz (itki/ağırlık
oranı en düşük gazda bile ~0.75'tir); bu, problemi gerçekçi biçimde zorlaştırır.

## 2. Model

**Fizik (2D).** Konum, hız, eğim açısı, açısal hız ve yakıt kütlesi. Motor
itkisi gimbal açısıyla yönlendirilir; gimbal birinci dereceden gecikmeli bir
aktüatördür. Sürükleme gövde eksenlerinde ayrı ayrı hesaplanır (eksenel ve yanal
katsayılar); yanal kuvvet basınç merkezinde tork oluşturur. Hava yoğunluğu
irtifayla üstel azalır.

**Fizik (3D).** Tutum birim kuaterniyonla tutulur; dönme dinamiği Euler
denklemiyle (`I·ω̇ = τ − ω × Iω`) hesaplanır. Motor iki eksende yönlendirilir.
Motor itkisi aracın kendi ekseni etrafındaki dönüşü (roll) kontrol edemediği
için soğuk gaz iticileri (RCS) eklenmiştir.

**Sensörler.** IMU (100 Hz ivmeölçer ve jiroskop, sabit sapmalı), GNSS (10 Hz
konum ve hız), radar altimetre (20 Hz, 300 m altında), tutum referansı (10 Hz).

## 3. Yöntemler

Kontrol yapısı iki katmanlıdır: **güdüm** istenen ivme vektörünü üretir;
**tahsis ve tutum** katmanı bunu eğim referansına, gaz koluna ve gimbal açısına
çevirir. Tüm güdüm yöntemleri aynı tahsis ve tutum katmanını kullanır.

**3.1 PID güdüm.** Yükseklikten bir dikey hız profili (`v = −√(2·a·h)`) ve
yatay konumdan bir yatay hız referansı üretilir. Profilin gerektirdiği frenleme
ivmesi ileri besleme (feedforward) olarak eklenir; PI kontrolcü yalnızca hatayı
düzeltir. Son 20 m sabit 1.5 m/s ile alçalınır.

**3.2 Kalman filtresi.** Her yatay/dikey eksen için `[konum, hız, ivmeölçer
sapması]`, tutum için `[açı, jiroskop sapması]` durumları kestirilir. Tahmin
adımı IMU verisiyle 100 Hz'de, düzeltme adımları gelen her ölçümle yapılır.

**3.3 Aerodinamik-farkında tahsis.** Hızlı düşen bir roket eğildiğinde gövdeye
çarpan hava, itkinin yanal bileşenine ters kuvvet uygular. Tahsis katmanı her
aday eğim açısı için itki ve sürükleme toplamını hesaplar, istenen ivmeye en
yakın olanı seçer.

**3.4 G-FOLD (yakıt-optimal güdüm).** Açıkmeşe ve Ploen'in (2007) kayıpsız
konveksleştirme yöntemi uygulanmıştır. Minimum itki sınırı konveks değildir; bir
gevşetme değişkeni ve `z = ln(m)` dönüşümüyle problem bir ikinci derece koni
programına (SOCP) çevrilir. Kısıtlar: dinamik, itki sınırları, eğim konisi,
süzülme eğimi, son konum ve hız. Uçuş süresi taranarak en az yakıt harcayan
çözüm seçilir. CVXPY'nin parametrik derlemesi (DPP) ile tek çözüm ~8 ms sürer;
plan her saniye güncel durumdan yeniden çözülür. Plan, platformun 100 m üstünde
sona erer; son kısım terminal PID ile tamamlanır.

**3.5 Pekiştirmeli öğrenme.** Ajan yalnızca güdüm katmanını öğrenir: her
0.1 s'de istenen ivme vektörünü seçer. Ödül; platforma yaklaşma ve yavaşlama için
potansiyel tabanlı şekillendirme, yakıt cezası, başarı ödülü ve temas hatası
cezasından oluşur. İki yaklaşım denenmiştir: (a) sıfırdan PPO, (b) önce G-FOLD
uzmanının 400 inişinden taklit öğrenmesi (behavior cloning), sonra PPO ile ince
ayar. Taklit aşamasında politika ağının yanında değer ağı da uzman getirileriyle
önceden eğitilmiştir.

**3.6 Saçılım analizi.** Gerçek roketin parametreleri her senaryoda nominal
değerlerden rastgele saptırılır; kontrolcü ise nominal modeli kullanmaya devam
eder (model uyumsuzluğu). Senaryoların ~%30'unda GNSS 2–6 s kesilir.

| Parametre | Sapma aralığı |
|---|---|
| Kuru kütle | ±%5 |
| Maksimum itki | ±%3 |
| Özgül itki (Isp) | ±%2 |
| Sürükleme katsayıları | ±%30 |
| Gimbal gecikmesi | ±%60 |
| İtki ekseni kayması | ±0.5° |
| Ortalama rüzgâr / esinti | 0–10 m/s / 1–5 m/s |

Her faktör için, sapma büyüklüğüne göre en küçük ve en büyük üçte birlik
dilimlerdeki başarı oranı karşılaştırılır. En kritik model parametresi için
ayrıca, varsayılan aralığın üç katına kadar sistematik tarama yapılır.

**3.7 C++ kontrolcü ve SIL/HIL.** PID güdüm, tahsis ve tutum kontrolcüsü C++'a
taşınmıştır (`float`, ESP32'nin tek duyarlıklı FPU'su için). Aynı kaynak kod hem
ESP32 yazılımına hem de bilgisayarda çalışan bir sürece derlenir. Simülasyon ile
kontrolcü, satır tabanlı bir metin protokolüyle (seri port veya stdin/stdout)
konuşur. (Donanım adımı kapsam dışında bırakılmış, çalışma yazılım tarafında
sürdürülmüştür.)

**3.8 Rüzgâr kestirimi.** İvmeölçer toplam özgül kuvveti ölçer; itki gaz kolu,
gimbal açısı, tutum kestirimi ve kütleden bilinir. Aradaki fark aerodinamik
kuvvettir ve bağıl hıza (`v − w`) bağlıdır. Rüzgâr `w` tek durumlu genişletilmiş
Kalman filtresiyle kestirilir: durum rastgele yürüyüştür, ölçüm modeli
`h(w) = F_aero,x(θ, v_x − w, v_y, h) / m`, ölçüm Jacobian'ı sayısal türevle
alınır. Bağıl hız küçükken sürükleme rüzgâra duyarsızdır (`H ≈ 0`) ve filtre
ölçüme kendiliğinden daha az güvenir. Modellenmemiş yanal kuvvetler (itki ekseni
kayması, sürükleme katsayısı hatası) "eşdeğer rüzgâr" olarak kestirime girer.

Kestirim iki yerde kullanılır:
- *G-FOLD:* yanal sürükleme `a_x = −k (v_x − w)`, `k = ½ ρ C_n A_yan |v_bağıl| / m`
  biçiminde doğrusallaştırılır ve dinamik kısıtına eklenir. Dinamik doğrusal
  kaldığı için problem hâlâ bir SOCP'dir ve DPP uyumludur; `k` ve `w` her yeniden
  planlamada güncellenir.
- *PID / terminal faz:* rüzgârın yarattığı ek kuvvet
  (`F_aero(v − w) − F_aero(v)`) ileri besleme olarak çıkarılır; integral terim
  yalnızca kalan model hatasını düzeltir.

**3.9 3D hata-durumlu EKF.** 3D'de gövde eksenli IMU (ivmeölçer ve jiroskop,
sapmalı), GNSS, radar altimetre ve tutum referansı modellenmiştir. Nominal durum
(konum, hız, kuaterniyon, sapmalar) IMU ile doğrusal olmayan denklemlerle
ilerletilir; filtre 15 boyutlu hata durumunu
`[δp, δv, δθ, δb_a, δb_g]` kestirir. Tutum hatası 3 bileşenli küçük dönme
vektörüdür; düzeltmeden sonra `q ← q ⊗ exp(δθ)` ile nominal kuaterniyona eklenir
ve hata sıfırlanır. Böylece kuaterniyon birim normunu korur ve kovaryans tekil
olmaz. Kovaryans güncellemesinde sayısal kararlılık için Joseph biçimi kullanılır.

**3.10 3D rüzgâr kestirimi.** 3.8'deki yöntem iki yatay eksene genişletilmiştir.
Gövde eksenindeki (sapması çıkarılmış) ivmeölçerden itki vektörü çıkarılır; kalan
3 bileşenli aerodinamik ivme, `h(w) = F_aero(Rᵀ(v − [wx, wy, 0])) / m` ölçüm
modeliyle 2 durumlu bir EKF'ye verilir. Tutum ve hız EKF kestirimleri kullanılır.
Kestirim 3D G-FOLD planına (her iki yatay eksende doğrusal sürükleme) ve 3D
PID'e (ileri besleme) beslenir.

**3.11 3D saçılım analizi.** 3.6'daki yöntem 3D'ye uygulanmıştır. Saptırılan
parametrelere RCS roll torku (±%30) eklenmiş, itki ekseni kayması iki eksenli
yapılmıştır (büyüklük ±0.5°, gövdedeki yönü rastgele). Rüzgâr yönü rastgeledir,
kontrolcü her zaman sensörler + hata-durumlu EKF ile çalışır. 2D analizden farklı
olarak her yöntem aynı senaryolarda (aynı başlangıç ve rüzgâr) bir de nominal
parametrelerle ve GNSS kesintisi olmadan çalıştırılmıştır; böylece model
belirsizliğinin etkisi eşleştirilmiş testle rüzgârdan ayrılabilir. 4 yöntem ×
2 mod × 200 senaryo = 1600 simülasyon paralel olarak ~8 dakikada çalışır.

**3.12 Arıza tespiti, ayırma ve toparlanma (FDIR).** Uçuş sırasında başlayan dört
arıza modellenmiştir: itki kaybı (%10–25), GNSS konum sıçraması (20–60 m),
ivmeölçer sapma değişimi (0.3–1.0 m/s²) ve altimetre sabit hatası (±10–30 m).
Tespit, Kalman filtresinin inovasyon istatistiklerine dayanır; sağlıklı bir
filtrede normalize inovasyon `ν/√S` sıfır ortalamalı ve birim varyanslıdır
(bu, arızasız uçuşlarda ölçülerek doğrulanmıştır):
- *Kapı testi:* `NIS = νᵀS⁻¹ν` GNSS konumu için 25'i (2 sd., p ≈ 4·10⁻⁶),
  altimetre için 16'yı (1 sd., p ≈ 6·10⁻⁵) aşarsa ölçüm filtreye uygulanmadan
  reddedilir. GNSS için 3, altimetre için 5 ardışık ret sensörü kalıcı olarak
  dışlar. Bozuk ölçüm filtreye girmeden reddedildiği için kestirim bozulmaz ve
  ayırma kendiliğinden yapılır: tahminle çelişen sensör suçludur.
- *CUSUM:* ivmeölçer sapmasındaki küçük bir değişim tek tek ölçümlerde kapıdan
  geçer, ancak GNSS hız inovasyonları sürekli aynı işaretli olur (gözlenen
  kayma ≈ −3σ). İki taraflı CUSUM (`k = 1σ`, `h = 12`) bunu yakalar. Tek IMU
  dışlanamayacağı için toparlanma, sapma durumunun kovaryansını büyütmek
  (0.6 m/s²) ve rüzgâr filtresini sıfırlamaktır; filtre yeni sapmayı yeniden
  öğrenir.
- *İtki verimi (tanı):* `η = gerçek itki / nominal itki`, ivmeölçerin gövde ekseni
  bileşeninden (`a_eksen = (η·T·cos δ + F_aero,eksen)/m`) tek durumlu bir Kalman
  filtresiyle kestirilir. Filtre yalnızca eksenel sürükleme itkinin %5'inden
  küçükken öğrenir. 1 − η, %10'u ve 4σ'yı 1.5 s boyunca aşarsa alarm verilir.
  İvmeölçer sapması alarmında η filtresi sıfırlanır (girdisi bozuktu).
Kontrolcü ve güdüm değiştirilmemiştir; toparlanma tamamen kestirim katmanındadır.

**3.13 Yavaş kayan GNSS sahte sinyali.** Dikkatli bir sahte sinyal kapıya
takılmamak için konumu sıçratmaz: GNSS konumunu ve hızını tutarlı biçimde,
yumuşakça sürükler (sürüklenme hızı 10 s'de 0'dan son değere çıkar; 0.25–4 m/s,
yön rastgele, başlangıç 5–20 s). Bu durumda GNSS hızı ile IMU arasındaki fark,
ivmeölçer sapması değişimiyle **aynı imzayı** verir: tek IMU ve tek GNSS ile
yatay eksende ikisi birbirinden ayırt edilemez (gözlemlenemezlik). Çözüm
havacılıktaki standart yaklaşımdır: yedek IMU ile oylama.
- *Oylama:* İki IMU'nun farkı izlenir (başlangıçtaki fark iki sapmanın farkıdır,
  0.5 s'lik ortalamayla). CUSUM alarm verdiğinde IMU'lar birbiriyle uyumluysa
  (fark < 0.15 m/s²) suçlu GNSS'tir; uyumsuzsa ivmeölçer arızası (3.12'deki
  toparlanma).
- *Geri sarma:* GNSS dışlandığında filtre sahte sinyali bir süre izlemiş
  olduğundan kirlenmiştir. Filtre durumu her 0.5 s kaydedilir. Arızanın başlangıcı
  daha hassas (k = 0.25), alarm vermeyen ikinci bir CUSUM'un son kez sıfır olduğu
  andan kestirilir. Bu andan 1 s önceki kayda dönülür ve o zamandan beri gelen IMU
  ve altimetre ölçümleriyle yeniden hesaplanır. Sonrası yalnızca IMU + altimetre
  ile ölü hesaptır.
- *Altimetre / GNSS hakemliği:* Sürüklenmenin dikey bileşeni filtreyi kaydırır.
  Altimetre 300 m altında devreye girdiğinde filtreyle çelişir ve doğru sensör
  dışlanırdı. Altimetre dışlanmadan önce 5–30 s önceki kayıtlardan yalnızca IMU
  ile irtifa yeniden hesaplanır. Altimetre bu ölü hesapla uyumlu **ve** GNSS
  destekli kestirim ölü hesapla çelişiyorsa (NIS > 9) suçlu GNSS'tir. İkinci koşul
  olmadan, belirsizliği büyük bir ölü hesap gerçek altimetre arızalarını da
  "uyumlu" buluyordu (bkz. 5. bölüm, ders 14).

## 4. Sonuçlar

**4.1 2D** (aynı 100 senaryo, Kalman filtresi, tipik sensör gürültüsü):

| Yöntem | Başarı | Medyan ıskalama | Medyan yakıt |
|---|---|---|---|
| PID | %87 | 3.60 m | 3846 kg |
| PID, 3× sensör gürültüsü | %87 | 3.59 m | 3843 kg |
| PID, Kalman yerine ham sensör | %88 | 3.63 m | 3854 kg |
| PID + aerodinamik-farkında tahsis | %87 | 3.67 m | 3883 kg |
| **G-FOLD** | **%100** | **1.50 m** | 4041 kg |
| G-FOLD + aerodinamik-farkında tahsis | %94 | 1.85 m | 4073 kg |
| RL: G-FOLD taklidi (BC) | %94 | 2.86 m | 4549 kg |
| RL: taklit + PPO ince ayarı | %92 | 3.05 m | **3248 kg** |
| RL: sıfırdan PPO (2M adım)¹ | %11 | 26.9 m | 4879 kg |

¹ Eylem aralığı genişletilmeden önceki eğitime aittir; tarihsel kayıt.

![Karşılaştırma](karsilastirma.png)

**4.2 Pekiştirmeli öğrenme eğitim süreci** (eğitim ortamında, gerçek durum
bilgisiyle, 40–50 senaryoluk ara değerlendirmeler):

| Aşama | Başarı |
|---|---|
| Sıfırdan PPO, 2M adım boyunca | %0–12 |
| Yalnızca taklit (BC) | %92 |
| Taklit + PPO, ilk 250k adım | %22–90 (dalgalı) |
| Taklit + PPO, 1M adım sonu | %85–92 |

**4.3 3D** (aynı 50 senaryo, 6 serbestlik derecesi, gerçek durum bilgisi):

| Yöntem | Başarı | Medyan ıskalama | Medyan yakıt |
|---|---|---|---|
| PID 3D | %82 | 4.45 m | 3955 kg |
| **G-FOLD 3D** | **%98** | **2.40 m** | 4320 kg |
| PID 3D + EKF (sensörler) | %82 | 4.54 m | 3951 kg |
| G-FOLD 3D + EKF (sensörler) | %100 | 2.18 m | 4305 kg |
| PID 3D + EKF + rüzgâr kestirimi | %88 | 4.44 m | 3946 kg |
| **G-FOLD 3D + EKF + rüzgâr kestirimi** | **%100** | **1.61 m** | **4192 kg** |

EKF kestirim hatası (RMS): konum ~0.4 m (ham GNSS ~2.6 m), hız ~0.05 m/s, gövde
ekseni ~0.07° (ham tutum referansı 0.3°). Gerçek durum yerine kestirim
kullanmak başarıyı düşürmemiştir; G-FOLD'daki 49 → 50 farkı tek senaryodur ve
gürültü düzeyindedir.

**4.4 Saçılım analizi** (200 senaryo, model belirsizliği + GNSS kesintisi):

| Yöntem | Nominal | Saçılım altında |
|---|---|---|
| PID | %87 | %82 |
| G-FOLD | %100 | %94 |

Faktörlere göre başarı (küçük sapma dilimi → büyük sapma dilimi):

| Faktör | PID | G-FOLD |
|---|---|---|
| Ortalama rüzgâr | %91 → %75 | %97 → %87 |
| Esinti şiddeti | %87 → %72 | %99 → %91 |
| İtki ekseni kayması | %84 → %82 | %97 → %91 |
| Maksimum itki | %85 → %81 | %97 → %93 |
| GNSS kesintisi (yok → var) | %81 → %84 | %96 → %92 |
| Diğer model parametreleri | −4 … +12 puan | −3 … +3 puan |

Her dilimde ~67 senaryo bulunduğundan, ~±6 puanlık farklar istatistiksel gürültü
düzeyindedir. Tutarlı ve büyük etki yalnızca rüzgârda görülmüştür. PID'in büyük
gimbal gecikmesinde daha başarılı görünmesi (+12) fiziksel bir etki değil,
örneklem gürültüsüdür.

![Saçılım analizi](dispersiyon.png)

İtki ekseni kayması varsayılan aralığın üç katına (±1.5°) kadar tarandığında
(20 senaryo/nokta) PID'in başarısı değişmemiş (%80); G-FOLD ±1°'ye kadar
%95–100'de kalmış, yalnızca −1.5°'de %80'e düşmüştür.

![Başarısızlık sınırı](dispersiyon_tarama.png)

**4.5 SIL doğrulaması** (20 senaryo, C++ `float` kontrolcü ↔ Python `double`):

| Ölçüm | Değer |
|---|---|
| Aynı iniş sonucu | 20/20 |
| Maks. gaz kolu farkı | 3.5·10⁻⁵ |
| Tur süresi (p99, iletişim dahil) | 0.4 ms (100 Hz bütçesi: 10 ms) |

**4.6 Rüzgâr kestirimi** (4.4'teki 200 saçılım senaryosunun aynısı):

| Yöntem | Başarı | Rüzgâr 0–3.3 m/s | 3.3–6.7 m/s | 6.7–10 m/s |
|---|---|---|---|---|
| PID | %82 | %91 | %82 | %73 |
| PID + rüzgâr kestirimi | %87 | %93 | %87 | %80 |
| G-FOLD | %94.5 | %97 | %100 | %87 |
| **G-FOLD + rüzgâr kestirimi** | **%98.5** | %100 | %98 | **%97** |

Eşleştirilmiş karşılaştırma (aynı senaryo, kestirim kapalı → açık):

| | Düzelen | Bozulan | McNemar p |
|---|---|---|---|
| PID | 11 | 1 | 0.006 |
| G-FOLD | 10 | 2 | 0.039 |

![Rüzgâr kestirimi sonuçları](ruzgar.png)

Nominal modelde kestirim hatası ~1 m/s RMS'tir; 2–4.5 m/s standart sapmalı
esintiler izlenebilmektedir. Saçılım altında kestirim, itki ekseni kayması ve
sürükleme katsayısı hatası nedeniyle 1–4 m/s sapmalı olabilir; bu sapma gerçek
yanal kuvveti temsil ettiği için güdüme zarar vermez.

![Rüzgâr kestirimi örneği](ruzgar_kestirim.png)

Kalan başarısızlıklarda esinti 15–25 m/s'ye ulaşır. En az gazdaki itkinin eğim
sınırı içindeki yanal bileşeni bu rüzgârın kuvvetinden küçüktür; bu bir kontrol
değil, fiziksel yetenek sınırıdır.

**4.7 3D rüzgâr kestirimi.** 3D rüzgâr kestiriminin hatası 0.7–1.1 m/s RMS'tir
ve sapmasızdır. Standart 50 senaryoda (4.3) G-FOLD zaten %100 olduğundan kazanç
ıskalama (2.18 → 1.61 m) ve yakıtta (4305 → 4192 kg) görülür; PID'deki
%82 → %88 farkı (3 düzelen, 0 bozulan, p = 0.25) anlamlı değildir. Bu nedenle
aynı başlangıç koşullarıyla güçlü rüzgâr senaryoları (ortalama 6–12 m/s, esinti
1–5 m/s, 100 senaryo) ayrıca çalıştırılmıştır:

| Yöntem | Başarı | Medyan ıskalama | Medyan yakıt | Düzelen / bozulan | McNemar p |
|---|---|---|---|---|---|
| PID 3D | %64 | 7.07 m | 3901 kg | | |
| PID 3D + rüzgâr kestirimi | %81 | 4.47 m | 3897 kg | 17 / 0 | < 0.001 |
| G-FOLD 3D | %85 | 3.41 m | 4376 kg | | |
| **G-FOLD 3D + rüzgâr kestirimi** | **%95** | **2.09 m** | **4239 kg** | 12 / 2 | 0.013 |

Sonuç 2D ile tutarlıdır: kestirim en çok güçlü rüzgârda işe yarar ve yakıt
tüketimini de azaltır (plan rüzgârı baştan hesaba kattığı için düzeltme
manevraları azalır).

**4.8 3D saçılım analizi** (200 senaryo, sensörler + EKF):

| Yöntem | Nominal | Saçılım altında | Medyan ıskalama | Medyan yakıt |
|---|---|---|---|---|
| PID | %84.5 | %85.5 | 3.95 m | 3887 kg |
| PID + rüzgâr kestirimi | %91.5 | %92.5 | 3.57 m | 3884 kg |
| G-FOLD | %95.0 | %95.5 | 2.18 m | 4294 kg |
| **G-FOLD + rüzgâr kestirimi** | **%98.5** | **%97.0** | **1.88 m** | **4069 kg** |

Eşleştirilmiş karşılaştırmalar:

| Karşılaştırma | Düzelen | Bozulan | McNemar p |
|---|---|---|---|
| PID: nominal → saçılım | 6 | 4 | 0.754 |
| PID + rüzgâr kest.: nominal → saçılım | 5 | 3 | 0.727 |
| G-FOLD: nominal → saçılım | 4 | 3 | 1.000 |
| G-FOLD + rüzgâr kest.: nominal → saçılım | 1 | 4 | 0.375 |
| PID: rüzgâr kestirimi (saçılım altında) | 15 | 1 | 0.001 |
| G-FOLD: rüzgâr kestirimi (saçılım altında) | 5 | 2 | 0.453 |

![3D saçılım analizi](dispersiyon3d.png)

Bulgular:
- Model parametreleri ve GNSS kesintisi hiçbir yöntemde başarıyı anlamlı biçimde
  değiştirmemiştir. Bu, 2D analizdeki "parametre etkileri gürültü düzeyinde"
  bulgusunu daha temiz bir deneyle (aynı senaryoların nominal sürümüyle eşleştirme)
  doğrular.
- Rüzgâr hâlâ en etkili faktördür (güçlü rüzgâr diliminde PID + kestirim
  %97 → %84, G-FOLD + kestirim %100 → %94).
- Rüzgâr kestirimi saçılım altında PID'i anlamlı biçimde iyileştirir
  (%85.5 → %92.5). G-FOLD'da başarı farkı anlamlı değildir (taban zaten %95.5),
  ancak medyan ıskalama 2.18 → 1.88 m, medyan yakıt 4294 → 4069 kg (~%5) iner.
- G-FOLD + rüzgâr kestiriminde kalan 6 başarısızlıktan yalnızca biri platformu
  ıskalamadır; diğerleri temas hızı, eğim ve yakıt bitmesidir. Rüzgârla
  sürüklenme büyük ölçüde çözülmüş, kalan sınır itki ve yakıt payıdır.

**4.9 Arıza toleransı** (arıza türü başına 100 senaryo, rüzgâr kestirimli güdüm):

| Arıza | PID: FDIR yok → FDIR | G-FOLD: FDIR yok → FDIR |
|---|---|---|
| arıza yok | %87 → %87 | %99 → %99 |
| itki kaybı (%10–25) | %87 → %87 | %94 → %94 |
| GNSS konum sıçraması (20–60 m) | %32 → **%87** | %29 → **%99** |
| ivmeölçer sapması (0.3–1.0 m/s²) | %46 → **%86** | %58 → **%99** |
| altimetre sapması (±10–30 m) | %67 → **%87** | %55 → **%99** |

![Arıza toleransı](ariza.png)

| Arıza | Tespit | Doğru sensör | Medyan gecikme | En kötü |
|---|---|---|---|---|
| itki kaybı (yalnızca tanı) | %98 | %100 | 3.04 s | 15.58 s |
| GNSS konum sıçraması | %100 | %100 | 0.25 s | 0.30 s |
| ivmeölçer sapması | %100 | %100 | 0.83 s | 1.49 s |
| altimetre sapması | %100 | %100 | 0.20 s | 0.20 s |

Gecikme arıza başlangıcından ilk alarma kadardır; altimetrede altimetrenin ilk
ölçümünden (300 m altı) itibaren ölçülür.

- Üç sensör arızasında FDIR başarıyı arızasız düzeye geri getirmiştir (eşleştirilmiş
  testlerde p ≤ 0.001; G-FOLD'da GNSS sıçramasında 70 düzelen, 0 bozulan).
- 100 arızasız ve 200 saçılım (model belirsizliği + GNSS kesintisi) senaryosunda
  hiç yanlış alarm oluşmamıştır; FDIR, arıza yokken sonucu hiçbir senaryoda
  değiştirmemiştir.
- İtki kaybı %98 oranında tanılanmış, yanlış sensör suçlanmamıştır; tanı kontrolü
  değiştirmediği için başarı aynıdır (PID %87, G-FOLD %94). Tanının geç gelebilmesi
  (en kötü 15.6 s), filtrenin yalnızca sürükleme küçükken öğrenmesindendir.
- PID'de altimetre arızasında FDIR 26 senaryoyu düzeltmiş, 6'sını bozmuştur;
  toplam başarı arızasız düzeydedir (%87). Bozulan senaryolar sapmalı
  altimetreyle tesadüfen başarılı olan senaryolardır.
- Yedek IMU oylaması ve altimetre hakemliği eklendikten sonra bu tablolar
  yeniden üretilmiş ve birebir aynı çıkmıştır. Yani bu iki ekleme mevcut
  arızalarda ve yanlış alarmlarda hiçbir şeyi değiştirmemiştir.

**4.10 Yavaş kayan GNSS sahte sinyali** (G-FOLD + rüzgâr kestirimi, sürüklenme
hızı başına aynı 50 senaryo; `python drift_analysis.py`, ayrıntılar
[suruklenme.md](suruklenme.md)):

| Sürüklenme (m/s) | FDIR yok | FDIR, tek IMU | FDIR, yedek IMU | Düzelen / bozulan¹ | p |
|---|---|---|---|---|---|
| 0 (arızasız) | %98 | %98 | %98 | 0 / 0 | 1.00 |
| 0.25 | %98 | %98 | %98 | 0 / 0 | 1.00 |
| 0.5 | %80 | %66 | %90 | 6 / 1 | 0.13 |
| 1 | %34 | %12 | **%90** | 29 / 1 | < 0.001 |
| 2 | %12 | %0 | **%90** | 40 / 1 | < 0.001 |
| 4 | %10 | %0 | **%90** | 41 / 1 | < 0.001 |

¹ Yedek IMU'lu FDIR, FDIR yok'a göre.

![Yavaş kayan GNSS sahte sinyali](suruklenme.png)

- **Tek IMU'lu FDIR durumu kötüleştirir.** Sürüklenmeyi yakalar (1 m/s'de
  50/50, medyan 3.4 s), ama tüm alarmlarda ivmeölçeri suçlar. Ardından sapmayı
  GNSS'e göre "yeniden öğrenir" ve sahte sinyali daha hızlı izler. 1 m/s'de
  başarı FDIR yokken %34, tek IMU'lu FDIR ile %12'dir; temas anındaki kestirim
  hatası 12.7 m'den 18.5 m'ye çıkar. Bazı senaryolarda doğru çalışan altimetreyi
  de dışlar.
- **Yedek IMU ile** suçlu sensör %90–100 oranında GNSS olarak bulunur. Temas
  anındaki medyan kestirim hatası 0.5–4 m/s aralığında 1.0–1.4 m'dir.
- **Fark edilemeyen sürüklenme zararsızdır.** 0.25 m/s'de senaryoların %40'ında
  alarm yoktur, ama kestirim hatası ~3 m'de kalır ve başarı arızasız düzeydedir
  (%98). 0.5 m/s'deki iyileşme (%80 → %90) anlamlı değildir (p = 0.13).
- **Kalan %10 başarısızlığın sınırı ölü hesaptır.** Sahte sinyal uçuşun başında
  (t ≈ 5–7 s) başladığında GNSS doğru biçimde erken dışlanır. Ama inişe ~30 s
  yalnızca IMU ile kalınır ve yatay hata 10–20 m'ye çıkar. Bu, IMU kalitesinin
  sınırıdır; GNSS'ten bağımsız bir yatay referans (ör. görsel/radar platform
  takibi) gerekir.

## 5. Mühendislik dersleri

Bu bölüm, sonuçlardan çok, sonuçlara ulaşırken karşılaşılan sorunları ve
çözümlerini anlatır.

1. **Geri besleme tek başına yetmez.** İlk PID sürümünde roket yere 7 m/s ile
   çarptı. Hız referansı sürekli değiştiği için, yalnızca hataya tepki veren bir
   kontrolcü hep geride kalır. Profilin gerektirdiği ivmenin ileri besleme
   olarak eklenmesi temas hızını 1.5 m/s'ye düşürdü.

2. **İç döngü dış döngüden hızlı olmalı.** Düşük gazda (%26) gimbal torku
   küçüldüğü için tutum döngüsü yavaşladı ve yatay hız döngüsü onu "geçti";
   roket platform üstünde salınmaya başladı. Kazanç taraması, asıl suçlunun
   yatay döngüdeki fazla integral kazancı olduğunu gösterdi.

3. **Gecikme de bir hatadır.** Ham sensörle yükseklik hatası yüksek hızda
   10 m'ye çıktı: GNSS 0.1 s'de bir gelir ve bu sürede roket 12 m düşer. Kalman
   filtresi IMU'yu entegre ederek bu gecikmeyi kapatır ve kestirimi ~8 kat
   iyileştirir. Yine de bu senaryoda başarı oranı değişmedi: PID kazançları zaten
   düşük olduğu için gürültüye dayanıklıydı. Daha iyi kestirim, her zaman daha
   iyi sonuç anlamına gelmez; darboğazın nerede olduğuna bakmak gerekir.

4. **Optimal plan, uygulanabilir plan değildir.** G-FOLD'un ilk sürümü %65'te
   kaldı. Plan platformun kendisini hedeflediği için en sert frenleme yere en
   yakın anda yapılıyordu; tam orada ise güvenlik nedeniyle eğim sınırı
   daralıyordu. Planın 100 m yukarıda bitirilmesi, takipçi integralinin terminal
   faza aktarılması ve eğim sınırının yalnızca son 15 m'de daraltılması başarıyı
   %98–100'e çıkardı. Son değişiklik PID'i etkilemedi: darboğaz yöntemden yönteme
   farklıydı.

5. **Pekiştirmeli öğrenme ödül fonksiyonunu "hackler".** İlk ajan havada asılı
   kalıp yakıtı bitirmeyi öğrendi: yavaş olmak ödüllendiriliyor, yakıt pahalı
   değildi. Ödül düzeltildikten sonra inmeyi öğrendi ama platforma yönelmeyi
   öğrenemedi (%11). Uzman taklidiyle başlatmak, aynı ağ mimarisiyle %94'e
   ulaştı. Ardından yapılan PPO ince ayarı ise başarıyı önce düşürdü: rastgele
   keşif ve değer tahminindeki hatalar öğrenilen davranışı bozdu. Toparlandıktan
   sonra başarıyı artırmadı (%92), ama ödüldeki yakıt cezası sayesinde
   öğretmeninden (G-FOLD) ~%20 daha az yakıt harcayan bir iniş buldu. Pratik
   sonuç: güçlü bir klasik çözüm varken RL'nin en verimli kullanımı onu taklit
   edip, klasik yöntemin optimize etmediği bir ölçütte iyileştirmektir.

6. **Dayanıklılığı ölçmeden "iyi" denemez.** Nominal koşullarda %100 olan G-FOLD,
   model belirsizliği ve GNSS kesintisi altında %94'e düştü. Saçılım analizi,
   kontrolcünün parametre hatalarına oldukça toleranslı olduğunu, asıl zayıf
   noktanın rüzgâr olduğunu gösterdi. Bu, bir sonraki iyileştirmenin nereye
   yapılması gerektiğini (rüzgâr kestirimi) doğrudan söylüyor. Ayrıca bazı
   faktörlerde "ters" görünen etkiler (ör. PID'in büyük gimbal gecikmesinde daha
   iyi görünmesi) örneklem gürültüsünden kaynaklanıyordu; küçük örneklemlerde
   her farkı yorumlamak yanıltıcıdır.

7. **Aynı kodu iki yerde doğrula.** Kontrolcü C++'a taşınırken, ESP32'ye
   yüklenecek kaynak kod değiştirilmeden bilgisayarda da derlendi ve Python
   sürümüyle karşılaştırıldı. Tek duyarlıklı hesaplamanın etkisi (~10⁻⁵)
   ölçülebilir ama sonuca etkisizdir. Donanıma geçmeden önce yazılım hatalarını
   ayıklamanın en ucuz yolu budur.

8. **Arızayı teşhis et, sonra çöz.** Rüzgârlı başarısızlıkların yörüngeleri
   incelendiğinde sorun "rüzgâr güçlü" değil, "rüzgâr geç fark ediliyor" idi:
   integral terimi rüzgârı öğrenene kadar roket sürükleniyor, terminal faza
   geçişte yatay hız ±10 m/s salınıyordu. Yeni bir sensör eklemeden, zaten var
   olan ivmeölçer verisi ve sürükleme modeliyle rüzgâr gözlenebilir hâle geldi.
   Önceki denemede aerodinamik-farkında tahsis rüzgârı bilmediği için kazanç
   sağlamamıştı; eksik olan model değil, modelin girdisiydi.

9. **İyileşmeyi eşleştirilmiş testle doğrula.** Aynı senaryolarda kestirim açık
   ve kapalı çalıştırılıp düzelen ve bozulan senaryolar sayıldı. %94.5 → %98.5
   gibi bir fark tek başına gürültü olabilirdi; 10'a 2 düzelen/bozulan oranı
   (McNemar p = 0.04) bunun gerçek olduğunu gösterir.

10. **Etkiyi ayırmak için deneyi tasarla.** 2D saçılım analizinde nominal ve
    saçılım sonuçları farklı senaryolardan geliyordu; düşüşün ne kadarının
    parametrelerden, ne kadarının daha sert esintilerden kaynaklandığı
    ayrılamıyordu. 3D'de aynı senaryolar nominal parametrelerle de koşturuldu ve
    model belirsizliğinin etkisinin ölçülemeyecek kadar küçük olduğu gösterildi.

11. **Filtre zaten bir arıza dedektörüdür.** Kalman filtresi her ölçümden önce
    ne beklediğini ve bundan ne kadar emin olduğunu bilir. Bu bilgiyle yeni bir
    sensör ya da model eklemeden üç arıza türü tespit edildi. Ön koşul, filtrenin
    tutarlı (kovaryansın gerçek hatayı yansıtması) olmasıdır; bu yüzden eşikler
    seçilmeden önce arızasız uçuşlarda normalize inovasyonların birim varyanslı
    olduğu ölçüldü. Ayrıca yanlış alarm oranı da bir başarı ölçütü olarak
    raporlandı; hiç yanlış alarm vermeyen ama arızayı geç bulan bir dedektör ile
    çok erken ama sık yanlış alarm veren bir dedektör farklı sistemlerdir.

12. **Doğru kestirim, faydalı kontrol demek değildir.** İtki verimi kestirimi
    doğru çalıştı (%20 kayıp → 0.80, 0.04 s), ama gaz kolunu ve G-FOLD'un itki
    sınırını buna göre uyarlamak başarıyı artırmadı (G-FOLD %94 → %93, 3 düzelen /
    4 bozulan). Kalan başarısızlıklar yakıt yetersizliğiydi; plana "itki azaldı"
    bilgisi verilince plan daha temkinli olup marjinal senaryolarda yakıtı
    bitirdi. Ayrıca ilk sürüm saçılım senaryolarında %6–9 yanlış alarm verdi ve
    ivmeölçer arızalarının %17'sini itki kaybı sandı. İki ders çıktı: (a) sürükleme
    katsayısı hatası gibi *sabit* bir model hatası ölçüm gürültüsüne eklenemez,
    çünkü filtre onu yüzlerce örnekte "ortalayıp" aşırı emin olur; doğru çözüm
    modelin güvenilmez olduğu bölgede öğrenmeyi durdurmaktır, (b) tespit eşiği
    model belirsizliğinden büyük olmalıdır (kütle ±%5 ve itki ±%3 tek başına η'yı
    ~%8 kaydırır, eşik %10). Sonuçta kestirim yalnızca tanı olarak tutuldu: sıfır
    yanlış alarm, %98 tespit, %100 doğru ayırma.

13. **Kaynak tüketimini de ölç.** Paralel analizler ilk çalıştırıldığında 18 işçi
    süreç toplam ~67 GB bellek kullandı. Neden, numpy/scipy'nin OpenBLAS'ının her
    süreçte 20 çekirdek için iş parçacığı belleği ayırmasıydı (süreç başına
    ~3.7 GB). Tek iş parçacığıyla süreç başına ~100 MB'a indi; çözüm tüm paralel
    betiklerin kullandığı ortak bir modüle (`landing/parallel.py`) taşındı.

14. **Gözlemlenemeyen bir arızayı ayırmaya çalışmak, ayırmamaktan kötüdür.** Tek
    IMU'lu FDIR yavaş kayan GNSS sahte sinyalini tespit etti, ama ivmeölçeri suçladı.
    Toparlanma olarak da sahte sinyali daha hızlı izledi: FDIR yokken %34 olan
    başarı %12'ye düştü. Tek IMU ve tek GNSS ile bu iki arıza aynı imzayı verir;
    eşik ayarı bunu çözemez. Çözüm algoritma değil, sensör mimarisi oldu: yedek
    IMU ile oylama. İkinci bir ders de hakemlik tasarımından çıktı. "Altimetre IMU
    ile uyumlu mu?" diye sormak yetmedi, çünkü belirsizliği büyük bir ölü hesap her
    şeyle "uyumludur". İlk sürüm gerçek altimetre arızalarının neredeyse hepsini
    GNSS'e yükledi ve G-FOLD'un başarısı %99'dan %6'ya düştü. Suçlamak için
    çelişki de gerekir: GNSS destekli kestirim ölü hesapla anlamlı biçimde
    çelişmelidir. Bu hata, mevcut arıza analizinin her değişiklikten sonra
    yeniden çalıştırılıp eski sonuçlarla karşılaştırılmasıyla yakalandı.

## 6. Sınırlamalar

- Aerodinamik model basittir (sabit katsayılar, ızgara kanatçık yok).
- 3D'de rüzgâr ayrı bir filtreyle kestirilir; EKF durumuna katılmamıştır.
- 3D saçılım analizinde yeniden planlama süresi, sensör gecikmesi ve aktüatör
  arızaları saptırılmamıştır.
- FDIR yalnızca 2D'dedir ve her uçuşta tek bir arıza varsayar; aynı anda birden
  fazla arıza test edilmemiştir.
- Yavaş kayan GNSS sahte sinyalinin ayrımı yedek IMU varsayar; iki IMU'nun aynı
  anda aynı yönde bozulması (ortak neden arızası) yakalanmaz. Sahte sinyal
  uçuşun başında başlarsa kalan uçuş yalnızca IMU ile ölü hesaptır ve yatay hata
  10–20 m'ye çıkabilir.
- İtki kaybı yalnızca tanılanır, telafi edilmez; gimbal takılması gibi aktüatör
  arızaları modellenmemiştir.
- Rüzgâr kestirimi yalnızca yatay rüzgârı ve sürüklemenin doğrusallaştırılmış
  hâlini kullanır; dikey rüzgâr ve rüzgâr kayması (yükseklikle değişim) yoktur.
- Motor yeniden ateşleme, yakıt çalkantısı ve yapısal esneklik modellenmemiştir.
- RL ajanı yalnızca güdümü öğrenir; tutum kontrolü klasiktir.
- ESP32 yazılımı yalnızca SIL ile doğrulanmıştır; donanım testi kapsam dışıdır.
- Saçılım analizinde dilim başına ~67 senaryo vardır; küçük etkiler ayırt edilemez.

## 7. Sonraki adımlar

- İtki kaybında yakıt tahminine dayalı iniş kararı (iptal / hedef değiştirme);
  telafi yerine karar, çünkü sınır yakıttır.
- FDIR'i 3D EKF'ye taşımak; çoklu arıza.
- GNSS'ten bağımsız yatay referans (görsel / radar platform takibi): sahte sinyal
  erken başladığında ölü hesap sınırını kaldırır.
- Kalan başarısızlıklar için yakıt / itki payını hesaba katan iniş kararı
  (ör. yakıt tahminine göre plan süresini kısaltma veya iptal).
- Çok güçlü esintiler için iniş penceresi / iptal mantığı.
- Rüzgârı 3D EKF'nin durumuna katmak (ayrı filtre yerine birleşik).

## Kaynaklar

1. B. Açıkmeşe, S. R. Ploen, "Convex Programming Approach to Powered Descent
   Guidance for Mars Landing", *Journal of Guidance, Control, and Dynamics*,
   30(5), 2007.
2. L. Blackmore, B. Açıkmeşe, D. P. Scharf, "Minimum-Landing-Error Powered-Descent
   Guidance for Mars Landing Using Convex Optimization", *JGCD*, 33(4), 2010.
3. R. E. Kalman, "A New Approach to Linear Filtering and Prediction Problems",
   *Journal of Basic Engineering*, 82(1), 1960.
4. J. Schulman ve ark., "Proximal Policy Optimization Algorithms",
   arXiv:1707.06347, 2017.
5. S. Diamond, S. Boyd, "CVXPY: A Python-Embedded Modeling Language for Convex
   Optimization", *JMLR*, 17(83), 2016.
6. A. Raffin ve ark., "Stable-Baselines3: Reliable Reinforcement Learning
   Implementations", *JMLR*, 22(268), 2021.

Kod: `README.md` dosyasındaki talimatlarla tüm sonuçlar yeniden üretilebilir.
