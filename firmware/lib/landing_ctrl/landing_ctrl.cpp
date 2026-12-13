#include "landing_ctrl.h"

#include <math.h>

namespace landing {

namespace {
constexpr real G0 = 9.81f;

inline real clip(real v, real lo, real hi) { return v < lo ? lo : (v > hi ? hi : v); }
inline real rmax(real a, real b) { return a > b ? a : b; }
}  // namespace

Controller::Controller(const Params& p, const Gains& g) : p_(p), g_(g) {}

void Controller::reset() { iv_ = ih_ = 0; }

Output Controller::update(const State& s, real dt) {
    const Gains& g = g_;
    const real h = rmax(s.y, 0);
    const real m = p_.dry_mass + rmax(s.fuel, 0);

    // 1) Dikey güdüm: frenleme profili + ileri besleme + PI
    const real h_rel = rmax(h - g.h_final, 0);
    const real v_prof = sqrtf(2.0f * g.a_brake * h_rel);
    const real v_ref = -rmax(g.v_touch, v_prof);
    const real a_ff = v_prof > g.v_touch ? g.a_brake : 0;
    const real ev = v_ref - s.vy;
    iv_ = clip(iv_ + ev * dt, -g.i_limit, g.i_limit);
    const real az = rmax(G0 + a_ff + g.kv_p * ev + g.kv_i * iv_, 0);

    // 2) Yatay güdüm: konumdan hız referansı + PI
    const real vx_ref = clip(-g.kx * s.x, -g.vx_max, g.vx_max);
    const real eh = vx_ref - s.vx;
    ih_ = clip(ih_ + eh * dt, -g.i_limit, g.i_limit);
    const real ax = g.kh_p * eh + g.kh_i * ih_;

    // 3) Tahsis: istenen ivme -> eğim referansı (yere yakın daralan sınır)
    const real tilt_lim = g.max_tilt * clip(h / g.tilt_h, g.tilt_min_frac, 1.0f);
    const real theta_ref = clip(atan2f(ax, az), -tilt_lim, tilt_lim);

    // 4) İtki
    const real thrust = m * az / rmax(cosf(s.theta), 0.5f);
    const real throttle = clip(thrust / p_.max_thrust, p_.min_throttle, 1.0f);

    // 5) Tutum PD -> gimbal
    const real alpha = g.k_att * (theta_ref - s.theta) - g.d_att * s.omega;
    const real inertia = m * p_.height * p_.height / 12.0f;
    const real t_actual = throttle * p_.max_thrust;
    const real lim = sinf(p_.max_gimbal);
    const real sin_d = clip(-inertia * alpha / (t_actual * p_.gimbal_arm), -lim, lim);

    return Output{throttle, asinf(sin_d)};
}

}  // namespace landing
