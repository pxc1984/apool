#!/usr/bin/env python3
"""Emit `sim/src/radial_params.rs` from the CAD article `pyr68_radial`.

The simulator must not carry its own copy of the prototype's mass, stroke or
drive constants: they are derived in `src/apool/{params,mass,radial}.py`, and a
hand-copied number drifts from the model the moment the model is edited. This
script reads the same functions the report and the drawings read and writes one
Rust file of `f32` constants with a provenance header.

    python3 sim/tools/emit_radial_params.py          # (re)write
    python3 sim/tools/emit_radial_params.py --check  # exit 1 if stale

`cargo test -p apool-sim` runs the `--check` form, so a stale file fails the
suite instead of quietly feeding the sweep old numbers.
"""

import pathlib
import sys

ROOT = pathlib.Path(__file__).resolve().parents[2]
sys.path.insert(0, str(ROOT / "src"))

from apool import mass, params as P, radial  # noqa: E402

SPEC = P.ARTICLES["pyr68_radial"]
OUT = ROOT / "sim" / "src" / "radial_params.rs"


def num(x, fmt=".9g"):
    """Deterministic Rust float literal (always with a dot, no '-0')."""
    s = format(x, fmt)
    if s.startswith("-0") and float(s) == 0.0:
        s = s[1:]
    if "e" in s or "E" in s:
        mant, exp = s.lower().split("e")
        if "." not in mant:
            mant += ".0"
        return "%se%d" % (mant, int(exp))
    if "." not in s:
        s += ".0"
    return s


def main():
    check = "--check" in sys.argv[1:]
    s = SPEC
    k = mass.motor_k()
    # The simulator carries the load as a separate rigid body: the shell body
    # must be the article MINUS the carriage, otherwise the pair weighs
    # 281 + 62.8 g. The model's inertia parts split the same way.
    parts = mass.inertia_parts(s)
    m_load = mass.load_mass_g(s) / 1000.0
    c_load = next(c for n, _, c in parts if n.startswith("груз"))
    m_tot = sum(m for _, m, _ in parts)
    w_tot = sum(m * c for _, m, c in parts)
    m_shell = m_tot - m_load
    c_shell = (w_tot - m_load * c_load) / m_shell
    r_m = mass.ball_d_mm(s) / 2000.0
    load_i = m_load * mass.load_inertia(s)[2] * 1e-6  # k2, mm^2 -> m^2
    r_ohm = mass.motor_r_ohm()
    i0 = P.MS_MOTOR_IDLE_A
    v_nom = P.MS_BATT_V
    v_sag = 3.0
    dead = mass.radial_dead_zone_deg(s)
    # Dead zone is two bands of +-dead around 0 and 180 deg; the fraction of a
    # half-turn that still steers is 1 - 2*dead/180 (the sign of the drift does
    # not matter: either far corner pots).
    coverage = 1.0 - 2.0 * dead / 180.0
    rows = [
        # ball and load
        ("BALL_M_KG", mass.ball_mass_g(s) / 1000.0,
         "mass.ball_mass_g(pyr68_radial): the article, load included"),
        ("SHELL_M_KG", m_shell,
         "mass.inertia_parts minus the load: the shell rigid body"),
        ("BALL_R_M", r_m, "mass.ball_d_mm/2"),
        ("BALL_I_KGM2", c_shell * m_shell * r_m ** 2,
         "shell-body I/(mR^2) (load excluded; the load is a separate body)"),
        ("LOAD_I_KGM2", load_i, "load inertia about its own centre, m*k2"),
        ("C_ROLL", w_tot / m_tot,
         "mass.inertia_ratio(roll) of the whole assembly at full stroke"),
        ("LOAD_KG", mass.load_mass_g(s) / 1000.0,
         "mass.load_mass_g: steel cylinder D22 x 21.78 with a D4 bore"),
        ("STROKE_M", s.stroke_mm / 1000.0, "params.stroke_mm"),
        # statics
        ("E_PARK_MM", mass.com_offset_mm(s), "mass.com_offset_mm (load at centre)"),
        ("E_FULL_MM", mass.com_offset_with_load_mm(s),
         "mass.com_offset_with_load_mm (load at full stroke)"),
        ("TORQUE_FULL_NM", mass.torque_nm(s), "mass.torque_nm"),
        ("ACCEL_FULL_MPS2", mass.accel_axis_mps2(s), "mass.accel_axis_mps2"),
        ("DEAD_ZONE_DEG", dead, "mass.radial_dead_zone_deg (brute force)"),
        ("COVERAGE", coverage, "1 - 2*dead_zone/180"),
        ("THRUST_GAIN_REQUIRED", mass.thrust_gain_required(s),
         "mass.thrust_gain_required"),
        # drive
        ("MOVING_KG", radial.moving_mass_kg(s),
         "radial.moving_mass_kg: load + carriage + rack + magnet + J_pinion/r^2"),
        ("SPRING_N_PER_MM", radial.spring_n_per_mm(s),
         "radial.spring_n_per_mm = spring_max_n / stroke_mm"),
        ("DETENT_N", s.detent_n, "params.detent_n (magnet at centre)"),
        ("GUIDE_FRIC_N", s.guide_fric_n, "params.guide_fric_n (dry)"),
        ("DETENT_DECAY_MM", 0.6,
         "radial._resist_n literal: detent decays to zero over 0.6 mm"),
        ("PINION_R_M", s.pinion_r_mm / 1000.0, "params.pinion_r_mm"),
        ("DRIVE_EFF", s.drive_eff, "params.drive_eff"),
        ("MOTOR_K", k, "mass.motor_k"),
        ("MOTOR_R_OHM", r_ohm, "mass.motor_r_ohm"),
        ("MOTOR_I0_A", i0, "params.MS_MOTOR_IDLE_A"),
        ("V_NOM", v_nom, "params.MS_BATT_V (1S, charged 3.7 V)"),
        ("V_SAG", v_sag, "[дано] sagged 1S bus, the scenario in the task"),
        ("F_STALL_N", mass.motor_torque_nm(v_nom, 0.0) / (s.pinion_r_mm / 1000.0) * s.drive_eff,
         "rack force at stall, 3.7 V: tau(0)/r*eff"),
        ("F_SAG_N", (mass.motor_torque_nm(v_sag, 0.0) / (s.pinion_r_mm / 1000.0) * s.drive_eff),
         "rack force at stall, 3.0 V"),
        # times (model reference; the Rust drive integrates the same ODE)
        ("T_STROKE_NOM_MS", radial.stroke_time_s(s, v_nom) * 1000.0,
         "radial.stroke_time_s(3.7 V)"),
        ("T_STROKE_SAG_MS", radial.stroke_time_s(s, v_sag) * 1000.0,
         "radial.stroke_time_s(3.0 V)"),
        ("T_STROKE_MAX_MS", radial.stroke_time_s(s, 4.2) * 1000.0,
         "radial.stroke_time_s(4.2 V)"),
        ("T_RETURN_MS", radial.return_time_s(s) * 1000.0,
         "radial.return_time_s (spring, no current)"),
        ("CYCLE_MS", radial.cycle_time_ms(s, v_nom),
         "radial.cycle_time_ms(3.7 V) = stroke + return"),
        ("CYCLE_LIMIT_MS", P.RADIAL_CYCLE_LIMIT_MS,
         "params.RADIAL_CYCLE_LIMIT_MS (dose window ceiling)"),
        ("REPEAT_SPREAD_MS", radial.stroke_time_s(s, 4.2) * 1000.0
         - radial.stroke_time_s(s, v_sag) * 1000.0,
         "stroke(4.2 V) - stroke(3.0 V): open-loop battery spread"),
    ]
    body = [
        "// @generated by `sim/tools/emit_radial_params.py` from the CAD article",
        "// `pyr68_radial`; do not edit by hand.  `cargo test` runs the generator",
        "// with `--check` and fails if this file has drifted from the model.",
        "//",
        "// Every constant below is printed from src/apool/params.py,",
        "// src/apool/mass.py or src/apool/radial.py; the comment says which.",
        "",
    ]
    for name, value, why in rows:
        body.append("/// %s" % why)
        body.append("pub const %s: f32 = %s;" % (name, num(value)))
        body.append("")
    text = "\n".join(body).rstrip() + "\n"

    if check:
        old = OUT.read_text() if OUT.exists() else ""
        if old != text:
            print("STALE: %s differs from the model; run %s"
                  % (OUT, pathlib.Path(__file__).name))
            return 1
        print("ok: %s matches the model" % OUT.relative_to(ROOT))
        return 0

    OUT.write_text(text)
    print("wrote %s (%d constants)" % (OUT.relative_to(ROOT), len(rows)))
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
