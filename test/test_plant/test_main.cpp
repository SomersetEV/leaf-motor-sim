// Tests for lib/plant against closed-form results.

#include <math.h>
#include <unity.h>

#include "plant.h"

using namespace plant;

static constexpr float DT = 0.001f;  // 1 ms sub-step, as in the firmware
static constexpr float RPM_PER_RAD_S = 60.0f / (2.0f * 3.14159265358979f);

void setUp() {}
void tearDown() {}

// No friction, no lag, large limits: a pure inertia.
static PlantParams ideal(float j) {
    return PlantParams{j, 0.0f, 0.0f, 0.0f, 0.0f, 1000.0f, 1000.0f};
}

static void run(Plant &p, float t_req, float seconds, const TickLoads &l = {}) {
    int n = (int)lroundf(seconds / DT);
    for (int i = 0; i < n; i++) p.substep(t_req, l, DT);
}

static void test_pure_inertia_acceleration() {
    Plant p(ideal(0.3f));
    run(p, 30.0f, 1.0f);  // 30 Nm / 0.3 kg·m² = 100 rad/s² for 1 s
    TEST_ASSERT_FLOAT_WITHIN(0.1f, 100.0f, p.w_rad_s());
    TEST_ASSERT_FLOAT_WITHIN(1.0f, 100.0f * RPM_PER_RAD_S, p.rpm());
    TEST_ASSERT_FALSE(p.clipping());
}

static void test_negative_direction_symmetric() {
    Plant p(ideal(0.3f));
    run(p, -30.0f, 1.0f);
    TEST_ASSERT_FLOAT_WITHIN(0.1f, -100.0f, p.w_rad_s());
}

static void test_torque_lag_time_constant() {
    PlantParams pp = ideal(1000.0f);  // huge inertia, speed barely moves
    pp.tau_ms = 30.0f;
    Plant p(pp);
    run(p, 100.0f, 0.030f);
    TEST_ASSERT_FLOAT_WITHIN(0.5f, 100.0f * (1.0f - expf(-1.0f)), p.t_motor_nm());
    run(p, 100.0f, 0.270f);  // 10 time constants in total
    TEST_ASSERT_FLOAT_WITHIN(0.01f, 100.0f, p.t_motor_nm());
}

static void test_torque_limit_at_standstill() {
    PlantParams pp = ideal(1000.0f);
    pp.tmax_nm = 280.0f;
    pp.pmax_kw = 80.0f;
    Plant p(pp);
    p.substep(512.0f, {}, DT);  // 100 % request at 0.25 Nm per bit
    TEST_ASSERT_TRUE(p.clipping());
    TEST_ASSERT_EQUAL_FLOAT(280.0f, p.t_cmd_nm());
    p.substep(-512.0f, {}, DT);
    TEST_ASSERT_EQUAL_FLOAT(-280.0f, p.t_cmd_nm());
}

static void test_power_limit_at_speed() {
    PlantParams pp = ideal(0.05f);
    pp.tmax_nm = 280.0f;
    pp.pmax_kw = 10.0f;
    Plant p(pp);
    // Corner speed 10 kW / 280 Nm = 35.7 rad/s; at 200 rad/s the limit is 50 Nm.
    TEST_ASSERT_FLOAT_WITHIN(0.01f, 50.0f, p.torque_limit_nm(200.0f));
    TEST_ASSERT_FLOAT_WITHIN(0.01f, 50.0f, p.torque_limit_nm(-200.0f));
    TEST_ASSERT_EQUAL_FLOAT(280.0f, p.torque_limit_nm(30.0f));
    run(p, 280.0f, 2.0f);
    TEST_ASSERT_TRUE(p.clipping());
    TEST_ASSERT_FLOAT_WITHIN(20.0f, 10000.0f, p.t_cmd_nm() * p.w_rad_s());
    TEST_ASSERT_TRUE(p.t_cmd_nm() * p.w_rad_s() <= 10000.0f * 1.001f);
}

static void test_friction_holds_shaft_below_breakaway() {
    PlantParams pp = ideal(0.3f);
    pp.tc_nm = 5.0f;
    Plant p(pp);
    for (int i = 0; i < 1000; i++) {
        p.substep(4.9f, {}, DT);
        TEST_ASSERT_EQUAL_FLOAT(0.0f, p.w_rad_s());
    }
    for (int i = 0; i < 1000; i++) {
        p.substep(-4.9f, {}, DT);
        TEST_ASSERT_EQUAL_FLOAT(0.0f, p.w_rad_s());
    }
}

static void test_breakaway_above_friction() {
    PlantParams pp = ideal(0.3f);
    pp.tc_nm = 5.0f;
    Plant p(pp);
    run(p, 8.0f, 1.0f);  // (8 - 5) / 0.3 = 10 rad/s²
    TEST_ASSERT_FLOAT_WITHIN(0.05f, 10.0f, p.w_rad_s());
}

static void test_coast_down_stops_without_reversing() {
    PlantParams pp = ideal(0.3f);
    pp.tc_nm = 5.0f;
    pp.b_nms = 0.02f;
    Plant p(pp);
    run(p, 60.0f, 1.0f);
    TEST_ASSERT_TRUE(p.w_rad_s() > 100.0f);
    // Release: the shaft must reach exactly zero and stay there.
    bool stopped = false;
    for (int i = 0; i < 60000; i++) {
        p.substep(0.0f, {}, DT);
        TEST_ASSERT_TRUE(p.w_rad_s() >= 0.0f);
        if (stopped) TEST_ASSERT_EQUAL_FLOAT(0.0f, p.w_rad_s());
        if (p.w_rad_s() == 0.0f) stopped = true;
    }
    TEST_ASSERT_TRUE(stopped);
}

static void test_viscous_decay() {
    PlantParams pp = ideal(0.3f);
    pp.b_nms = 0.03f;  // time constant J / b = 10 s
    Plant p(pp);
    run(p, 30.0f, 1.0f);  // about 100 rad/s; viscous drag slows it slightly
    float w0 = p.w_rad_s();
    run(p, 0.0f, 10.0f);
    TEST_ASSERT_FLOAT_WITHIN(w0 * 0.01f, w0 * expf(-1.0f), p.w_rad_s());
}

static void test_steady_state_torque_balance() {
    PlantParams pp = ideal(0.03f);
    pp.tc_nm = 5.0f;
    pp.b_nms = 0.02f;
    pp.c_nms2 = 0.0001f;
    pp.tau_ms = 30.0f;
    Plant p(pp);
    run(p, 10.0f, 30.0f);
    // 10 = 5 + 0.02 w + 0.0001 w², so w = (-0.02 + sqrt(0.0024)) / 0.0002 = 144.95 rad/s
    float w = p.w_rad_s();
    TEST_ASSERT_FLOAT_WITHIN(0.5f, 144.95f, w);
    TEST_ASSERT_FLOAT_WITHIN(0.05f, 10.0f, p.t_load_nm());
}

static void test_extra_resistive_load() {
    PlantParams pp = ideal(0.3f);
    Plant p(pp);
    TickLoads l;
    l.t_res_nm = 10.0f;
    run(p, 40.0f, 1.0f, l);  // (40 - 10) / 0.3 = 100 rad/s²
    TEST_ASSERT_FLOAT_WITHIN(0.1f, 100.0f, p.w_rad_s());
    TEST_ASSERT_FLOAT_WITHIN(0.01f, 10.0f, p.t_load_nm());
}

static void test_active_load_drives_shaft() {
    PlantParams pp = ideal(0.3f);
    pp.tc_nm = 5.0f;
    Plant p(pp);
    TickLoads l;
    l.t_active_nm = -20.0f;  // overrunning load pushing forward
    run(p, 0.0f, 1.0f, l);   // (20 - 5) / 0.3 = 50 rad/s²
    TEST_ASSERT_FLOAT_WITHIN(0.1f, 50.0f, p.w_rad_s());
    // A smaller active load than friction cannot move it.
    Plant q(pp);
    l.t_active_nm = -4.0f;
    run(q, 0.0f, 1.0f, l);
    TEST_ASSERT_EQUAL_FLOAT(0.0f, q.w_rad_s());
}

// ---- Regen limit (M5e) ----------------------------------------------------

static void test_regen_limit_default_never_binds() {
    PlantParams pp = ideal(0.3f);
    TEST_ASSERT_EQUAL_FLOAT(TREGEN_NONE_NM, pp.tregen_nm);
    Plant p(pp);
    run(p, 30.0f, 1.0f);                 // about 100 rad/s forward
    p.substep(-900.0f, {}, DT);
    TEST_ASSERT_EQUAL_FLOAT(-900.0f, p.t_cmd_nm());
}

static void test_regen_limit_clamps_only_opposing_torque() {
    PlantParams pp = ideal(0.3f);
    pp.tregen_nm = 10.0f;
    Plant p(pp);
    run(p, 30.0f, 1.0f);                 // motoring is not limited
    TEST_ASSERT_FLOAT_WITHIN(0.1f, 100.0f, p.w_rad_s());
    TEST_ASSERT_EQUAL_FLOAT(30.0f, p.t_cmd_nm());
    p.substep(-50.0f, {}, DT);           // regen: clamped to Tregen
    TEST_ASSERT_EQUAL_FLOAT(-10.0f, p.t_cmd_nm());
    TEST_ASSERT_TRUE(p.clipping());
    TEST_ASSERT_EQUAL_FLOAT(10.0f, p.request_limit_nm(-50.0f, 100.0f));
    TEST_ASSERT_EQUAL_FLOAT(1000.0f, p.request_limit_nm(50.0f, 100.0f));
    // Reverse rotation: positive torque is the regen direction
    TEST_ASSERT_EQUAL_FLOAT(10.0f, p.request_limit_nm(50.0f, -100.0f));
    TEST_ASSERT_EQUAL_FLOAT(1000.0f, p.request_limit_nm(-50.0f, -100.0f));
    // The envelope still wins when it is lower than Tregen
    pp.tmax_nm = 5.0f;
    Plant q(pp);
    TEST_ASSERT_EQUAL_FLOAT(5.0f, q.request_limit_nm(-50.0f, 100.0f));
}

static void test_regen_limit_through_zero_speed() {
    PlantParams pp = ideal(0.3f);
    pp.tregen_nm = 6.0f;
    Plant p(pp);
    run(p, 30.0f, 0.2f);                 // about 20 rad/s forward
    float w0 = p.w_rad_s();
    TEST_ASSERT_TRUE(w0 > 19.0f);
    // -30 Nm requested: only -6 Nm until the shaft stops (6 / 0.3 = 20 rad/s²)
    run(p, -30.0f, 0.5f);
    TEST_ASSERT_FLOAT_WITHIN(0.2f, w0 - 10.0f, p.w_rad_s());
    // Through zero: the full request once the shaft is held or reversing
    bool reversed = false;
    for (int i = 0; i < 2000 && !reversed; i++) {
        p.substep(-30.0f, {}, DT);
        reversed = p.w_rad_s() < -1.0f;
    }
    TEST_ASSERT_TRUE(reversed);
    TEST_ASSERT_EQUAL_FLOAT(-30.0f, p.t_cmd_nm());
    // At standstill every request counts as motoring
    Plant s(pp);
    s.substep(-30.0f, {}, DT);
    TEST_ASSERT_EQUAL_FLOAT(-30.0f, s.t_cmd_nm());
}

// ---- Backlash (M11) -------------------------------------------------------

static PlantParams lashed(float gap_deg, float jm, float jl, float k) {
    PlantParams pp = ideal(jm + jl);
    pp.jmot_kgm2 = jm;
    pp.backlash_deg = gap_deg;
    pp.kshaft_nm = k;
    pp.shaft_zeta = 0.1f;
    return pp;
}

static void test_backlash_off_by_default() {
    PlantParams pp = ideal(0.56f);
    TEST_ASSERT_EQUAL_FLOAT(0.0f, pp.backlash_deg);
    Plant p(pp);
    pp.kshaft_nm = 50.0f;  // no effect without a gap
    pp.jmot_kgm2 = 0.2f;
    Plant q(pp);
    for (int i = 0; i < 500; i++) {
        p.substep(20.0f, {}, DT);
        q.substep(20.0f, {}, DT);
        TEST_ASSERT_TRUE(p.w_rad_s() == q.w_rad_s());
    }
    TEST_ASSERT_TRUE(p.contact() == Contact::Rigid);
    TEST_ASSERT_TRUE(p.w_load_rad_s() == p.w_rad_s());
}

static void test_backlash_gap_crossing_time() {
    // From mid-gap the motor side alone turns half the gap: t = sqrt(2 (g/2) Jm / T)
    Plant p(lashed(60.0f, 0.05f, 0.5f, 300.0f));
    int n = 0;
    do {
        p.substep(2.0f, {}, DT);
        n++;
    } while (p.contact() == Contact::Gap && n < 5000);
    TEST_ASSERT_TRUE(p.contact() == Contact::Drive);
    float half = 30.0f / 180.0f * 3.14159265f;
    TEST_ASSERT_FLOAT_WITHIN(0.003f, sqrtf(2.0f * half * 0.05f / 2.0f), n * DT);
}

static void test_backlash_settles_to_total_inertia() {
    // Long enough for the shaft to stop ringing: both sides at T / (Jm + Jl),
    // the shaft carrying the load side's share
    Plant p(lashed(3.0f, 0.055f, 0.505f, 300.0f));
    run(p, 28.0f, 3.0f);
    float w0 = p.w_rad_s();
    run(p, 28.0f, 1.0f);
    TEST_ASSERT_FLOAT_WITHIN(0.5f, 50.0f, p.w_rad_s() - w0);
    TEST_ASSERT_FLOAT_WITHIN(0.2f, 28.0f * 0.505f / 0.56f, p.t_shaft_nm());
    TEST_ASSERT_TRUE(p.contact() == Contact::Drive);
    // Regen drives through the other face
    run(p, -28.0f, 0.5f);
    TEST_ASSERT_TRUE(p.t_shaft_nm() < 0.0f);
    TEST_ASSERT_TRUE(p.contact() == Contact::Coast);
}

static void test_backlash_conserves_momentum() {
    // No friction or loads: only the motor's impulse changes total momentum,
    // through several impacts
    Plant p(lashed(20.0f, 0.05f, 0.1f, 500.0f));
    float impulse = 0.0f;
    for (int i = 0; i < 1000; i++) {
        float t = (i / 100) % 2 ? -8.0f : 10.0f;
        p.substep(t, {}, DT);
        impulse += t * DT;
    }
    TEST_ASSERT_FLOAT_WITHIN(0.002f, impulse, 0.05f * p.w_rad_s() + 0.1f * p.w_load_rad_s());
}

static void test_backlash_mode_frequency_and_decay() {
    // In contact under a steady torque, the shaft rings at sqrt(k (1/Jm + 1/Jl))
    // and decays: count zero crossings of the speed difference
    Plant p(lashed(0.01f, 0.05f, 0.5f, 300.0f));
    int crossings = 0;
    float last = 0.0f, peak_early = 0.0f, peak_late = 0.0f;
    p.substep(100.0f, {}, DT);
    for (int i = 0; i < 600; i++) {
        p.substep(100.0f, {}, DT);
        float d = p.w_rad_s() - p.w_load_rad_s();
        if (i < 300 && d * last < 0.0f) crossings++;
        if (i < 100) peak_early = fmaxf(peak_early, fabsf(d));
        if (i >= 500) peak_late = fmaxf(peak_late, fabsf(d));
        last = d;
    }
    float hz = sqrtf(300.0f * (20.0f + 2.0f)) / (2.0f * 3.14159265f);  // 12.9 Hz
    TEST_ASSERT_INT_WITHIN(1, (int)(2.0f * hz * 0.3f), crossings);
    TEST_ASSERT_TRUE(peak_late < 0.1f * peak_early);
}

static void test_backlash_friction_holds_and_stays_stable() {
    PlantParams pp = lashed(10.0f, 0.055f, 0.505f, 300.0f);
    pp.tc_nm = 22.0f;  // 4.8 on the motor side, 17.2 beyond the gap
    Plant p(pp);
    run(p, 4.0f, 1.0f);
    TEST_ASSERT_EQUAL_FLOAT(0.0f, p.w_rad_s());       // motor side held
    run(p, 15.0f, 2.0f);
    TEST_ASSERT_FLOAT_WITHIN(0.01f, 0.0f, p.w_load_rad_s());  // takes up the gap, load held
    TEST_ASSERT_TRUE(p.contact() == Contact::Drive);
    run(p, 40.0f, 1.0f);
    TEST_ASSERT_TRUE(p.w_load_rad_s() > 10.0f);
    run(p, 0.0f, 5.0f);
    TEST_ASSERT_FLOAT_WITHIN(0.01f, 0.0f, p.w_rad_s());       // coasts to rest, no creep
    // The stiffest, lightest corner of the parameter range stays finite
    Plant s(lashed(1.0f, 0.01f, Plant::J_MIN, 2000.0f));
    for (int i = 0; i < 2000; i++) s.substep(i / 50 % 2 ? 20.0f : -20.0f, {}, DT);
    TEST_ASSERT_TRUE(isfinite(s.w_rad_s()) && fabsf(s.w_rad_s() - s.w_load_rad_s()) < 500.0f);
}

static void test_reset_and_param_guards() {
    PlantParams pp = ideal(0.0f);  // zero inertia is clamped
    pp.tau_ms = -5.0f;
    Plant p(pp);
    TEST_ASSERT_EQUAL_FLOAT(Plant::J_MIN, p.params().j_kgm2);
    TEST_ASSERT_EQUAL_FLOAT(0.0f, p.params().tau_ms);
    run(p, 1.0f, 0.1f);
    TEST_ASSERT_TRUE(isfinite(p.w_rad_s()));
    p.reset();
    TEST_ASSERT_EQUAL_FLOAT(0.0f, p.w_rad_s());
    TEST_ASSERT_EQUAL_FLOAT(0.0f, p.t_motor_nm());
}

int main(int, char **) {
    UNITY_BEGIN();
    RUN_TEST(test_pure_inertia_acceleration);
    RUN_TEST(test_negative_direction_symmetric);
    RUN_TEST(test_torque_lag_time_constant);
    RUN_TEST(test_torque_limit_at_standstill);
    RUN_TEST(test_power_limit_at_speed);
    RUN_TEST(test_friction_holds_shaft_below_breakaway);
    RUN_TEST(test_breakaway_above_friction);
    RUN_TEST(test_coast_down_stops_without_reversing);
    RUN_TEST(test_viscous_decay);
    RUN_TEST(test_steady_state_torque_balance);
    RUN_TEST(test_extra_resistive_load);
    RUN_TEST(test_active_load_drives_shaft);
    RUN_TEST(test_regen_limit_default_never_binds);
    RUN_TEST(test_regen_limit_clamps_only_opposing_torque);
    RUN_TEST(test_regen_limit_through_zero_speed);
    RUN_TEST(test_backlash_off_by_default);
    RUN_TEST(test_backlash_gap_crossing_time);
    RUN_TEST(test_backlash_settles_to_total_inertia);
    RUN_TEST(test_backlash_conserves_momentum);
    RUN_TEST(test_backlash_mode_frequency_and_decay);
    RUN_TEST(test_backlash_friction_holds_and_stays_stable);
    RUN_TEST(test_reset_and_param_guards);
    return UNITY_END();
}
