#include "presets.h"

#include <string.h>

#include "json_flat.h"
#include "param_table.h"

namespace simcore {

const char *const BUILTIN_PRESET_NAMES[BUILTIN_PRESET_COUNT] = {
    "noload", "topper", "baler", "pto_step", "default", "neutral", "road_a", "road_b", "road_c"};

// noload: the tractor parked in neutral with the PTO out, fitted from the
// 13 Nov 2026 R1/R2/R4 captures (docs/tractor/R1R2R4_2026-11-13.md).
constexpr float NEUTRAL_J_KGM2 = 0.055f;
constexpr float NEUTRAL_TC_NM = 4.8f;
constexpr float NEUTRAL_B_NMS = 0.045f;

// neutral: the same shaft with the inverter as it behaves in neutral (V9,
// M5e): a 28 Nm cap, a 60 ms lag and no regen. Reproduces R4 on 14 Nov and the
// govFlt 4 run on 22 Nov; at govFlt 2 (N1, 22 Nov) the tractor hunted about
// half as wide as this model (docs/tractor/road_2026-11-22.md, section 6).
constexpr float NEUTRAL_INV_TMAX_NM = 28.0f;
constexpr float NEUTRAL_INV_TAU_MS = 60.0f;
constexpr float NEUTRAL_INV_TREGEN_NM = 0.0f;

// Road presets: the tractor in gear on a level road, from the 22 Nov 2026 road
// runs (docs/tractor/road_2026-11-22.md). J from torque steps; the road load
// (rolling plus driveline drag at the motor) as constant friction; the road
// oscillation (2.4-2.6 Hz, the tractor moving on its tyres) as band-limited
// noise on the reported speed, fitted with analyse_tractor.py roadnoise so the
// governor's filter passes the tractor's figure within 17 % at shifts 4 and 2.
// A is 5 high (15 mph at 1800 rpm), B 4 high (7 mph), C 4 low.
struct RoadGear {
    float j_kgm2, tc_nm, noise_rpm, noise_fc_hz, noise_bw_hz;
};
constexpr RoadGear ROAD_A = {3.5f, 37.0f, 11.6f, 2.5f, 1.25f};
constexpr RoadGear ROAD_B = {0.85f, 25.0f, 37.4f, 2.6f, 0.75f};
constexpr RoadGear ROAD_C = {0.56f, 22.0f, 33.9f, 2.4f, 0.75f};

static void set_road(SimParams &p, const RoadGear &r) {
    p.plant.j_kgm2 = r.j_kgm2;
    p.plant.tc_nm = r.tc_nm;
    p.plant.b_nms = 0.0f;
    p.plant.c_nms2 = 0.0f;
    p.noise_rpm = r.noise_rpm;
    p.noise_fc_hz = r.noise_fc_hz;
    p.noise_bw_hz = r.noise_bw_hz;
}

static void set_name(Preset &p, const char *name) {
    strncpy(p.name, name, sizeof(p.name) - 1);
    p.name[sizeof(p.name) - 1] = '\0';
}

// noload is measured; topper, baler and pto_step are placeholders (plan
// section 6) built on the defaults until R3, R5-R7 are fitted. default is the
// compiled defaults with no loads: what noload was before 14 Nov 2026, kept
// so sweeps and scripts written against it still run the same model.
bool builtin_preset(const char *name, const SimParams &base, Preset &out) {
    out = Preset{};
    out.params = base;
    out.loads = loads::LoadConfig{};
    set_name(out, name);

    if (strcmp(name, "noload") == 0) {
        out.id = 1;  // neutral, PTO out, no loads
        out.params.plant.j_kgm2 = NEUTRAL_J_KGM2;
        out.params.plant.tc_nm = NEUTRAL_TC_NM;
        out.params.plant.b_nms = NEUTRAL_B_NMS;
        out.params.plant.c_nms2 = 0.0f;
    } else if (strcmp(name, "topper") == 0) {
        out.id = 2;  // blades: added inertia, quadratic drag, draft noise
        out.params.plant.j_kgm2 = 0.60f;
        out.params.plant.c_nms2 = 0.0004f;
        out.loads.noise_on = true;
        out.loads.noise_nm = 3.0f;
        out.loads.noise_hz = 2.0f;
    } else if (strcmp(name, "baler") == 0) {
        out.id = 3;  // plunger: periodic half-sine pulse
        out.params.plant.j_kgm2 = 0.90f;
        out.params.plant.tc_nm = 10.0f;
        out.loads.pulse_on = true;
        out.loads.pulse_nm = 150.0f;
        out.loads.pulse_period_ms = 700.0f;
        out.loads.pulse_duty_pct = 40.0f;
    } else if (strcmp(name, "pto_step") == 0) {
        out.id = 4;  // PTO engagement: torque ramp, inertia added at its end
        out.loads.step_on = true;
        out.loads.step_nm = 60.0f;
        out.loads.step_ramp_ms = 500.0f;
        out.loads.step_dj_kgm2 = 0.30f;
    } else if (strcmp(name, "default") == 0) {
        out.id = 5;  // compiled defaults, no loads
    } else if (strcmp(name, "neutral") == 0) {
        out.id = 6;  // noload's shaft with the neutral inverter
        out.params.plant.j_kgm2 = NEUTRAL_J_KGM2;
        out.params.plant.tc_nm = NEUTRAL_TC_NM;
        out.params.plant.b_nms = NEUTRAL_B_NMS;
        out.params.plant.c_nms2 = 0.0f;
        out.params.plant.tmax_nm = NEUTRAL_INV_TMAX_NM;
        out.params.plant.tau_ms = NEUTRAL_INV_TAU_MS;
        out.params.plant.tregen_nm = NEUTRAL_INV_TREGEN_NM;
    } else if (strcmp(name, "road_a") == 0) {
        out.id = 7;
        set_road(out.params, ROAD_A);
    } else if (strcmp(name, "road_b") == 0) {
        out.id = 8;
        set_road(out.params, ROAD_B);
    } else if (strcmp(name, "road_c") == 0) {
        out.id = 9;
        set_road(out.params, ROAD_C);
    } else {
        return false;
    }
    return true;
}

struct JsonCtx {
    Preset *p;
    const char *bad;
    char bad_key[32];
};

static bool apply_member(const char *key, float v, void *vctx) {
    JsonCtx &c = *(JsonCtx *)vctx;
    loads::LoadConfig &l = c.p->loads;
    int idx = param_index(key);
    bool ok = true;
    if (idx >= 0) {
        ok = param_set(c.p->params, idx, v);
        if (!ok) c.bad = "value out of range";
    } else if (strcmp(key, "step_nm") == 0) {
        l.step_nm = v; l.step_on = v > 0.0f;
    } else if (strcmp(key, "step_ramp_ms") == 0) {
        l.step_ramp_ms = v;
    } else if (strcmp(key, "step_dj") == 0) {
        l.step_dj_kgm2 = v;
    } else if (strcmp(key, "pulse_nm") == 0) {
        l.pulse_nm = v; l.pulse_on = v > 0.0f;
    } else if (strcmp(key, "pulse_period_ms") == 0) {
        l.pulse_period_ms = v;
    } else if (strcmp(key, "pulse_duty_pct") == 0) {
        l.pulse_duty_pct = v;
    } else if (strcmp(key, "noise_nm") == 0) {
        l.noise_nm = v; l.noise_on = v > 0.0f;
    } else if (strcmp(key, "noise_hz") == 0) {
        l.noise_hz = v;
    } else if (strcmp(key, "grad_nm") == 0) {
        l.grad_nm = v;
    } else {
        ok = false;
        c.bad = "unknown key";
    }
    if (!ok) {
        strncpy(c.bad_key, key, sizeof(c.bad_key) - 1);
        c.bad_key[sizeof(c.bad_key) - 1] = '\0';
    }
    return ok;
}

const char *preset_from_json(const char *name, const char *json, const SimParams &base,
                             Preset &out, char *bad_key, int bad_key_len) {
    if (!builtin_preset(name, base, out)) {
        out = Preset{};
        out.params = base;
        out.loads = loads::LoadConfig{};
        out.id = PRESET_ID_FILE;
        set_name(out, name);
    }
    JsonCtx ctx{&out, nullptr, {0}};
    const char *err = json_flat_parse(json, apply_member, &ctx);
    if (err && ctx.bad) err = ctx.bad;
    if (err && bad_key && bad_key_len > 0) {
        strncpy(bad_key, ctx.bad_key, bad_key_len - 1);
        bad_key[bad_key_len - 1] = '\0';
    }
    return err;
}

} // namespace simcore
