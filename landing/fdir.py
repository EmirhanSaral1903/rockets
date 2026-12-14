"""Arıza tespiti, ayırma ve toparlanma (FDIR) — Kalman filtresi inovasyonlarıyla.

Fikir: Kalman filtresi her ölçümden önce o ölçümün ne olması gerektiğini ve bu
tahminin belirsizliğini (S) bilir. Sağlıklı bir sistemde normalize inovasyon
ν/√S ortalaması 0, standart sapması 1 olan bir dağılım izler. Bir sensör
bozulduğunda bu istatistik bozulur. Üç test kullanılır:

1. Kapı (gating) — ani sıçramalar için.
   NIS = νᵀ S⁻¹ ν bir eşiği aşarsa ölçüm filtreye UYGULANMADAN reddedilir.
   Arka arkaya birkaç ret, sensörün kalıcı olarak bozulduğu anlamına gelir ve
   sensör dışlanır (ayırma). Filtre bozuk ölçümü hiç görmediği için durum
   kestirimi temiz kalır; hangi sensörün değiştiği de bellidir.
     - GNSS konumu (2 serbestlik derecesi): GNSS sahte sinyal / alıcı hatası
     - Radar altimetre: sabit hata

2. CUSUM — küçük ama kalıcı kaymalar için.
   Tek tek ölçümler kapıdan geçebilir ama normalize inovasyonlar sürekli aynı
   işaretlidir. Kümülatif toplam (CUSUM) bunu birkaç örnekte yakalar.
     - GNSS hız inovasyonu → ivmeölçer sapması değişti

   Ayrıca itki verimi η ayrı bir filtreyle kestirilir (estimation.ThrustKF);
   η belirgin ve sürekli biçimde 1'in altında kalırsa "itki kaybı" alarmı
   verilir. Bu yalnızca tanıdır (kontrolcü kullanmaz). Eşik %10'dur: kütle (±%5)
   ve itki (±%3) model belirsizliği tek başına η'yı ~%8 kaydırabilir.

3. Toparlanma
     - Dışlanan sensör bir daha kullanılmaz (GNSS hızı ve IMU kalır).
     - İvmeölçer sapması için sensör dışlanamaz (tek IMU); bunun yerine sapma
       durumunun kovaryansı büyütülür ve filtre yeni sapmayı hızla yeniden
       öğrenir (kovaryans şişirme).
     - İtki kaybı için toparlanma yoktur: geri besleme ve plandaki itki payı
       kaybı zaten karşılar; kalan başarısızlıklar yakıt yetersizliğidir.

Eşikler, arızasız 200 senaryoda yanlış alarm ölçülerek seçilmiştir
(bkz. fault_analysis.py).
"""

from dataclasses import dataclass, field


@dataclass
class FDIRConfig:
    gnss_nis: float = 25.0      # 2 sd. ki-kare, p ≈ 4·10⁻⁶
    gnss_isolate: int = 3       # arka arkaya ret → GNSS konumu dışla (0.3 s)
    alt_nis: float = 16.0       # 1 sd. ki-kare, p ≈ 6·10⁻⁵
    alt_isolate: int = 5        # arka arkaya ret → altimetreyi dışla (0.25 s)
    cusum_k: float = 1.0        # CUSUM kayma payı (σ)
    cusum_h: float = 12.0       # CUSUM alarm eşiği
    bias_reset_sigma: float = 0.6   # alarmda ivmeölçer sapması belirsizliği (m/s²)
    thrust_loss: float = 0.10       # itki kaybı alarmı: η < 1 - bu değer ...
    thrust_sigmas: float = 4.0      # ... ve 1 - η > bu kadar standart sapma ...
    thrust_persist: float = 1.5     # ... bu kadar saniye kesintisiz


@dataclass
class FaultMonitor:
    cfg: FDIRConfig = field(default_factory=FDIRConfig)
    t: float = 0.0
    gnss_pos_ok: bool = True
    alt_ok: bool = True
    events: list = field(default_factory=list)      # (zaman, açıklama)
    first_alt_t: float = None   # altimetrenin ilk ölçüm anı (300 m altı)
    thrust_alarm: bool = False
    _thrust_t: float = 0.0
    _gnss_rej: int = 0
    _alt_rej: int = 0
    _cusum: dict = field(default_factory=lambda: {"x": [0.0, 0.0], "y": [0.0, 0.0]})

    def _event(self, msg):
        self.events.append((round(self.t, 2), msg))

    def check_gnss_pos(self, innov: tuple, S: tuple) -> bool:
        """True: ölçümü kullan."""
        if not self.gnss_pos_ok:
            return False
        nis = sum(i * i / s for i, s in zip(innov, S))
        if nis <= self.cfg.gnss_nis:
            self._gnss_rej = 0
            return True
        self._gnss_rej += 1
        if self._gnss_rej >= self.cfg.gnss_isolate:
            self.gnss_pos_ok = False
            self._event(f"GNSS konumu dışlandı (NIS {nis:.0f})")
        return False

    def check_alt(self, innov: float, S: float) -> bool:
        if self.first_alt_t is None:
            self.first_alt_t = self.t
        if not self.alt_ok:
            return False
        nis = innov * innov / S
        if nis <= self.cfg.alt_nis:
            self._alt_rej = 0
            return True
        self._alt_rej += 1
        if self._alt_rej >= self.cfg.alt_isolate:
            self.alt_ok = False
            self._event(f"altimetre dışlandı (hata ~{innov:+.1f} m)")
        return False

    def check_thrust(self, eta: float, sd: float, dt: float):
        loss = 1.0 - eta
        if loss > self.cfg.thrust_loss and loss > self.cfg.thrust_sigmas * sd:
            self._thrust_t += dt
        else:
            self._thrust_t = 0.0
        if not self.thrust_alarm and self._thrust_t >= self.cfg.thrust_persist:
            self.thrust_alarm = True
            self._event(f"itki kaybı tespit edildi (verim %{100 * eta:.0f})")

    def cusum_vel(self, axis: str, z: float) -> bool:
        """z: normalize GNSS hız inovasyonu. True: ivmeölçer sapması değişti."""
        c, k = self._cusum[axis], self.cfg.cusum_k
        c[0] = max(0.0, c[0] + z - k)
        c[1] = max(0.0, c[1] - z - k)
        if max(c) > self.cfg.cusum_h:
            self._event(f"ivmeölçer sapması değişti ({axis} ekseni), yeniden öğreniliyor")
            c[0] = c[1] = 0.0
            return True
        return False
