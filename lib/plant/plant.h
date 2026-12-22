// Motor and driveline model: a single rotating inertia driven by a
// torque-limited, lagged motor and opposed by friction and loads. With
// backlash_deg above 0 the inertia splits in two, the motor side and the rest,
// joined by a springy shaft with a dead angle (M11, plan section 14).
// See docs/SIMULATOR_PLAN.md section 6.
//
// Plain C++. Interfaces use rpm, Nm, kg·m², kW and ms; the model state is in
// rad/s.
#pragma once

#include <stdint.h>

namespace plant {

// Tregen at or above every possible envelope: no separate regen limit. It is
// the top of the parameter's range, so the default never binds, whatever Tmax
// is set to, and every result from before M5e is unchanged.
constexpr float TREGEN_NONE_NM = 1000.0f;

// Two-mass driveline (M11), all referred to the motor shaft: a gap at the
// wheels is multiplied by the gear ratio (about 54 in 4 low), and a stiffness
// there is divided by its square. Stiffness and damping are the weak best fit
// to the torque steps of the 22 Nov 2026 road log, which rule out a soft or
// ringing shaft (docs/bench/M11_simulator_additions.md). The gap is unmeasured.
constexpr float JMOT_DEFAULT_KGM2   = 0.055f;  // measured: the shaft in neutral, 14 Nov 2026
constexpr float KSHAFT_DEFAULT      = 1200.0f;  // Nm/rad
constexpr float SHAFT_ZETA_DEFAULT  = 0.3f;    // damping ratio of the shaft while in contact
constexpr float TC_MOTOR_DEFAULT_NM = 4.8f;    // measured friction in neutral, 14 Nov 2026

struct PlantParams {
    float j_kgm2;    // total inertia referred to the motor shaft
    float tc_nm;     // constant friction torque
    float b_nms;     // viscous coefficient, Nm·s/rad
    float c_nms2;    // quadratic coefficient, Nm·s²/rad²
    float tau_ms;    // motor torque lag time constant
    float tmax_nm;   // motor torque limit
    float pmax_kw;   // motor power limit
    // Limit on torque that opposes rotation (regen), applied with the
    // envelope before the lag (M5e, plan section 16). The tractor's inverter
    // gives almost none in neutral (V9).
    float tregen_nm = TREGEN_NONE_NM;
    // Total free angle between the motor side and the rest of the driveline,
    // degrees at the motor shaft. 0 = rigid, the single inertia.
    float backlash_deg = 0.0f;
    float jmot_kgm2    = JMOT_DEFAULT_KGM2;  // part of j_kgm2 on the motor side of the gap
    float kshaft_nm    = KSHAFT_DEFAULT;     // shaft stiffness in contact, Nm/rad
    float shaft_zeta   = SHAFT_ZETA_DEFAULT; // damping ratio of the shaft's own mode
    float tc_motor_nm  = TC_MOTOR_DEFAULT_NM; // part of tc_nm on the motor side; not a console parameter
};

// Which face of the gap is touching
enum class Contact : uint8_t { Rigid = 0, Drive = 1, Coast = 2, Gap = 3 };

// Loads beyond base friction, held constant across the sub-steps of a tick.
// Filled in by lib/loads from M5.
struct TickLoads {
    float t_res_nm    = 0.0f;  // extra resistive torque, >= 0, always opposes rotation
    float t_active_nm = 0.0f;  // signed active torque (gradient); positive opposes forward
};

class Plant {
public:
    static constexpr float W_EPS = 0.01f;     // rad/s, below this the shaft can be held
    static constexpr float J_MIN = 0.001f;    // kg·m², guards against divide by zero

    explicit Plant(const PlantParams &p) { set_params(p); }
    void set_params(const PlantParams &p);
    const PlantParams &params() const { return p_; }
    // Changes only the inertia, e.g. per tick for load inertia changes. With
    // backlash the change is on the load side.
    void set_inertia(float j_kgm2) { p_.j_kgm2 = j_kgm2 < J_MIN ? J_MIN : j_kgm2; }

    // Advances the model by dt_s with torque request t_req_nm.
    void substep(float t_req_nm, const TickLoads &loads, float dt_s);

    void reset();

    float w_rad_s() const { return w_; }           // motor shaft, what the inverter reports
    float w_load_rad_s() const { return w_load_; } // beyond the gap; equal to w when rigid
    float t_shaft_nm() const { return t_shaft_; }  // through the shaft; 0 when rigid or in the gap
    Contact contact() const { return contact_; }
    float rpm() const;
    float t_cmd_nm() const { return t_cmd_; }      // request after the envelope
    float t_motor_nm() const { return t_motor_; }  // after the lag
    float t_load_nm() const { return t_load_; }    // signed total load on the shaft
    bool  clipping() const { return clipping_; }   // request exceeded the envelope

    // Torque limit at speed w: min(Tmax, Pmax / |w|).
    float torque_limit_nm(float w_rad_s) const;
    // Limit for request t_req at speed w: torque_limit_nm, and Tregen as well
    // when the request opposes rotation. At standstill (|w| < W_EPS) every
    // request counts as motoring.
    float request_limit_nm(float t_req_nm, float w_rad_s) const;

private:
    bool two_mass() const { return p_.backlash_deg > 0.0f && p_.j_kgm2 - p_.jmot_kgm2 >= J_MIN; }
    void two_mass_step(const TickLoads &loads, float dt_s);

    PlantParams p_{};
    float w_       = 0.0f;
    float t_cmd_   = 0.0f;
    float t_motor_ = 0.0f;
    float t_load_  = 0.0f;
    bool  clipping_ = false;
    // Two-mass state
    float w_load_  = 0.0f;
    float twist_   = 0.0f;  // motor angle less load angle, rad, 0 at mid-gap
    float t_shaft_ = 0.0f;
    Contact contact_ = Contact::Rigid;
};

} // namespace plant
