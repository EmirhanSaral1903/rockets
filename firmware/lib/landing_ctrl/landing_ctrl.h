// İniş kontrolcüsü — Python'daki landing/controller.py'nin (PID güdüm +
// basit tahsis + tutum PD) C++ karşılığı.
//
// Aynı dosya hem ESP32 yazılımında (firmware/) hem de bilgisayarda
// döngüde-yazılım (SIL) testinde (sil/) derlenir: donanımda çalışan kod ile
// bilgisayarda doğrulanan kod birebir aynıdır.
//
// Varsayılan sayı tipi float'tır (ESP32'nin donanım FPU'su tek duyarlıklıdır;
// double işlemleri yazılımla yapılır ve ~10 kat yavaştır).
#pragma once

#ifndef LANDING_REAL
#define LANDING_REAL float
#endif

namespace landing {

using real = LANDING_REAL;

struct State {
    real x, y, vx, vy, theta, omega, fuel;
};

struct Output {
    real throttle;
    real gimbal;
};

struct Params {
    real dry_mass = 20000.0f;
    real max_thrust = 845e3f;
    real min_throttle = 0.2f;
    real height = 40.0f;
    real gimbal_arm = 15.0f;
    real max_gimbal = 0.13962634f;   // 8 derece
};

struct Gains {
    real a_brake = 5.0f, v_touch = 1.5f, h_final = 20.0f;
    real kv_p = 1.5f, kv_i = 0.3f;
    real kx = 0.12f, vx_max = 15.0f;
    real kh_p = 0.5f, kh_i = 0.05f;
    real max_tilt = 0.26179939f;     // 15 derece
    real tilt_h = 15.0f, tilt_min_frac = 0.3f;
    real k_att = 2.0f, d_att = 2.5f;
    real i_limit = 10.0f;
};

class Controller {
public:
    Controller(const Params& p = Params(), const Gains& g = Gains());
    Output update(const State& s, real dt);
    void reset();

private:
    Params p_;
    Gains g_;
    real iv_ = 0, ih_ = 0;   // dikey ve yatay hız integralleri
};

}  // namespace landing
