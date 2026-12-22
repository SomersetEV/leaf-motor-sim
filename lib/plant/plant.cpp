#include "plant.h"

#include <math.h>

namespace plant {

static constexpr float RAD_S_TO_RPM = 60.0f / (2.0f * 3.14159265358979f);
static constexpr float DEG_TO_RAD_F = 3.14159265358979f / 180.0f;
// Bounds that keep the shaft's fastest mode within the inner step's reach
static constexpr float JMOT_MIN      = 0.01f;    // kg·m²
static constexpr float KSHAFT_MAX    = 2000.0f;  // Nm/rad
static constexpr float SHAFT_STEP_MAX = 0.2f;    // rad of the mode's phase per inner step
static constexpr int   INNER_MAX     = 8;

void Plant::set_params(const PlantParams &p) {
    p_ = p;
    if (p_.j_kgm2 < J_MIN) p_.j_kgm2 = J_MIN;
    if (p_.tau_ms < 0.0f) p_.tau_ms = 0.0f;
    if (p_.tmax_nm < 0.0f) p_.tmax_nm = 0.0f;
    if (p_.pmax_kw < 0.0f) p_.pmax_kw = 0.0f;
    if (p_.tregen_nm < 0.0f) p_.tregen_nm = 0.0f;
    if (p_.jmot_kgm2 < JMOT_MIN) p_.jmot_kgm2 = JMOT_MIN;
    if (p_.kshaft_nm > KSHAFT_MAX) p_.kshaft_nm = KSHAFT_MAX;
    if (p_.kshaft_nm < 1.0f) p_.kshaft_nm = 1.0f;
    p_.shaft_zeta = p_.shaft_zeta < 0.0f ? 0.0f : (p_.shaft_zeta > 2.0f ? 2.0f : p_.shaft_zeta);
}

void Plant::reset() {
    w_ = t_cmd_ = t_motor_ = t_load_ = 0.0f;
    w_load_ = twist_ = t_shaft_ = 0.0f;
    contact_ = Contact::Rigid;
    clipping_ = false;
}

float Plant::rpm() const { return w_ * RAD_S_TO_RPM; }

float Plant::torque_limit_nm(float w) const {
    float aw = fabsf(w);
    float pmax_w = p_.pmax_kw * 1000.0f;
    if (aw * p_.tmax_nm <= pmax_w) return p_.tmax_nm;
    return pmax_w / aw;
}

float Plant::request_limit_nm(float t_req, float w) const {
    float lim = torque_limit_nm(w);
    bool regen = fabsf(w) >= W_EPS && t_req * w < 0.0f;
    return (regen && p_.tregen_nm < lim) ? p_.tregen_nm : lim;
}

void Plant::substep(float t_req, const TickLoads &loads, float dt) {
    // Torque envelope, and the regen limit for requests opposing rotation
    float lim = request_limit_nm(t_req, w_);
    clipping_ = fabsf(t_req) > lim;
    t_cmd_ = t_req > lim ? lim : (t_req < -lim ? -lim : t_req);

    // First-order torque lag, exact for a constant command over dt
    if (p_.tau_ms > 0.0f)
        t_motor_ += (t_cmd_ - t_motor_) * (1.0f - expf(-dt * 1000.0f / p_.tau_ms));
    else
        t_motor_ = t_cmd_;

    if (two_mass()) {
        two_mass_step(loads, dt);
        return;
    }

    // Inertia, with friction able to hold the shaft at standstill (section 6)
    float aw      = fabsf(w_);
    float t_drive = t_motor_ - loads.t_active_nm;
    float t_res   = p_.tc_nm + p_.b_nms * aw + p_.c_nms2 * aw * aw + loads.t_res_nm;
    if (aw < W_EPS && fabsf(t_drive) <= t_res) {
        w_ = 0.0f;
        t_load_ = loads.t_active_nm + t_drive;  // friction balances the drive
    } else {
        float dir   = (aw >= W_EPS) ? copysignf(1.0f, w_) : copysignf(1.0f, t_drive);
        float w_new = w_ + (t_drive - dir * t_res) / p_.j_kgm2 * dt;
        if (aw >= W_EPS && w_new * w_ < 0.0f) w_new = 0.0f;  // friction cannot reverse the shaft
        w_ = w_new;
        t_load_ = loads.t_active_nm + dir * t_res;
    }
    // Rigid: both sides together, at mid-gap if backlash is switched on later
    w_load_ = w_;
    twist_ = t_shaft_ = 0.0f;
    contact_ = Contact::Rigid;
}

// One inertia for dt: the same standstill rule as the rigid shaft. Returns the
// signed resistance that acted.
static float advance(float &w, float t_drive, float t_res, float j, float dt) {
    float aw = fabsf(w);
    if (aw < Plant::W_EPS && fabsf(t_drive) <= t_res) {
        w = 0.0f;
        return t_drive;
    }
    float dir   = (aw >= Plant::W_EPS) ? copysignf(1.0f, w) : copysignf(1.0f, t_drive);
    float w_new = w + (t_drive - dir * t_res) / j * dt;
    if (aw >= Plant::W_EPS && w_new * w < 0.0f) w_new = 0.0f;
    w = w_new;
    return dir * t_res;
}

// The motor side carries its own friction (what the tractor shows in neutral);
// the road load, viscous and quadratic drag and every load act beyond the gap.
void Plant::two_mass_step(const TickLoads &loads, float dt) {
    const float jm = p_.jmot_kgm2, jl = p_.j_kgm2 - p_.jmot_kgm2;
    const float half = 0.5f * p_.backlash_deg * DEG_TO_RAD_F;
    const float k = p_.kshaft_nm;
    const float w_mode = sqrtf(k * (1.0f / jm + 1.0f / jl));
    const float c = 2.0f * p_.shaft_zeta * k / w_mode;  // zeta of the free-free mode
    const float tc_m = p_.tc_motor_nm < p_.tc_nm ? p_.tc_motor_nm : p_.tc_nm;
    const float tc_l = p_.tc_nm - tc_m;

    int n = (int)ceilf(w_mode * dt / SHAFT_STEP_MAX);
    n = n < 1 ? 1 : (n > INNER_MAX ? INNER_MAX : n);
    const float h = dt / n;
    float load_sum = 0.0f;
    for (int i = 0; i < n; i++) {
        twist_ += (w_ - w_load_) * h;
        float dw = w_ - w_load_;
        if (twist_ > half) {
            t_shaft_ = k * (twist_ - half) + c * dw;
            if (t_shaft_ < 0.0f) t_shaft_ = 0.0f;  // faces push, never pull
            contact_ = Contact::Drive;
        } else if (twist_ < -half) {
            t_shaft_ = k * (twist_ + half) + c * dw;
            if (t_shaft_ > 0.0f) t_shaft_ = 0.0f;
            contact_ = Contact::Coast;
        } else {
            t_shaft_ = 0.0f;
            contact_ = Contact::Gap;
        }
        load_sum += advance(w_, t_motor_ - t_shaft_, tc_m, jm, h);
        float awl = fabsf(w_load_);
        float res = tc_l + p_.b_nms * awl + p_.c_nms2 * awl * awl + loads.t_res_nm;
        load_sum += advance(w_load_, t_shaft_ - loads.t_active_nm, res, jl, h);
    }
    t_load_ = loads.t_active_nm + load_sum / n;
}

} // namespace plant
