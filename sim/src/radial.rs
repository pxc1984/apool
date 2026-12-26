//! `pyr68_radial` as built: the CAD carriage and the rack + spring drive.
//!
//! The constants live in `radial_params.rs`, which is generated from
//! `src/apool/{params,mass,radial}.py` by `sim/tools/emit_radial_params.py`
//! (and checked by a test). Nothing here may be typed by hand: the old rail in
//! `sim.rs` (60 g, ±24 mm, velocity servo) is kept only as the historical
//! idealization it14 measured, and is labelled as such.
//!
//! The drive is the 1-DOF equation of `src/apool/radial.py`:
//!
//!     m_eff·a = F_motor(V, v/r) − k·x − F_detent(x) − F_friction
//!
//! * `F_motor = τ(V, ω)/r · η`, with the N20 torque-speed line
//!   `τ = K·((V − K·ω)/R − I0)`. At 3.7 V the stall force is 3.83 N, but the
//!   no-load speed (0.264 m/s at the carriage) and the 1.2 N spring + 1.2 N
//!   detent are what set the 61.5 ms stroke, not the force ceiling.
//! * the spring always pulls to the centre; the detent is a magnet at the
//!   centre that decays over 0.6 mm. On the way back the motor is off
//!   (current 0): the spring does the return in 44 ms.
//! * the carriage stops against the joint limit at ±`STROKE_M` — the hard stop
//!   is the prismatic joint's limit, so the load physically cannot leave.
//!
//! Simplifications, quantified:
//!
//! * the guide is treated as the horizontal 1-DOF of `radial.py`: gravity along
//!   the rail is not applied to the carriage (`gravity_scale = 0`). In the
//!   rolling shell the rail turns, and at a vertical rail gravity adds up to
//!   `m·g = 0.617 N` along it — 16 % of the 3.83 N available and 51 % of the
//!   1.2 N spring. That shifts the stroke time; it is **not** in this sweep.
//! * the detent is modelled as a real central force (so it helps the last
//!   0.6 mm of the return); `radial.return_time_s` ignores it, hence its 44 ms
//!   is an upper bound and the sim's return is ~1 ms shorter.
//! * no backlash (N20 1–2° = 0.08–0.16 mm at the pinion), no encoder lag, no
//!   inductance, no current limit beyond the torque-speed line.
//! * the carriage is a rigid body with the model's mass and its own inertia
//!   `m·k2`; the shell is the article minus the carriage, so the pair weighs
//!   281.000 g — the model's nominal, not 281 + 63.

use crate::radial_params as P;
use rapier3d::prelude::Vector;

pub use crate::radial_params::*;

/// Motor torque at shaft speed `omega`, N·m. Same law as `mass.motor_torque_nm`.
pub fn motor_torque(v_bus: f32, omega: f32) -> f32 {
    let i = (v_bus - P::MOTOR_K * omega) / P::MOTOR_R_OHM;
    if i <= P::MOTOR_I0_A {
        0.0
    } else {
        P::MOTOR_K * (i - P::MOTOR_I0_A)
    }
}

/// Force the rack can put on the carriage at relative speed `v_rel`, N.
pub fn available_force(v_bus: f32, v_rel: f32) -> f32 {
    let omega = v_rel.abs() / P::PINION_R_M;
    (motor_torque(v_bus, omega) / P::PINION_R_M * P::DRIVE_EFF).max(0.0)
}

/// Spring force along +axis, N: always toward the centre.
fn spring_force(off: f32) -> f32 {
    -P::SPRING_N_PER_MM * 1000.0 * off
}

/// Detent force along +axis, N: a magnet at the centre, decays to zero at
/// `DETENT_DECAY_MM`. It resists leaving the centre and helps the return.
fn detent_force(off: f32) -> f32 {
    let decay = P::DETENT_DECAY_MM / 1000.0;
    let a = off.abs();
    if a >= decay {
        0.0
    } else {
        -off.signum() * P::DETENT_N * (1.0 - a / decay)
    }
}

/// Encoder deadband of the position loop, m. AS5600 on the pinion: 0.09° ×
/// r 4.5 mm = 0.007 mm; 0.02 mm is a conservative loop band.
const HOLD_BAND: f32 = 2.0e-5;
/// Stiffness and damping of the current loop that holds the carriage at the
/// commanded offset against the spring (N/m, N·s/m). The real driver is a
/// current loop on the encoder; these keep the discrete model from chattering.
const HOLD_K: f32 = 800.0;
const HOLD_C: f32 = 4.0;
/// Below this relative speed the friction is static (N·s/m threshold).
const V_EPS: f32 = 1.0e-3;

/// Net force along the rail on the carriage, N.
///
/// `cmd` is the commanded offset (0 = motor off, the spring parks the load),
/// `off` the measured offset, `v_rel` the carriage speed **relative to the
/// rail** (the shell moves too). All four terms of `radial.py` are here.
pub fn carriage_force(cmd: f32, off: f32, v_rel: f32, v_bus: f32) -> f32 {
    let target = cmd.clamp(-P::STROKE_M, P::STROKE_M);
    let mut f_motor = 0.0;
    if target.abs() > 1.0e-9 {
        let err = target - off;
        if err.abs() > HOLD_BAND {
            f_motor = err.signum() * available_force(v_bus, v_rel);
        } else {
            // Holding against the spring: balance it, plus a stiff PD on the
            // encoder error. This is the "постоянный ток" the report asks for.
            f_motor = -spring_force(off) - detent_force(off)
                + HOLD_K * err
                - HOLD_C * v_rel;
        }
    }
    let f_other = f_motor + spring_force(off) + detent_force(off);
    let fric = if v_rel.abs() > V_EPS {
        -v_rel.signum() * P::GUIDE_FRIC_N
    } else {
        -f_other.clamp(-P::GUIDE_FRIC_N, P::GUIDE_FRIC_N)
    };
    f_other + fric
}

/// Integrate the same 1-DOF equation the model integrates, at a fine step, and
/// return the stroke time, s. Used by the test that pins the Rust drive to
/// `radial.stroke_time_s`; the engine itself uses `carriage_force` at 1/240.
pub fn stroke_time_s(v_bus: f32, dt: f32, limit_s: f32) -> f32 {
    let m = P::MOVING_KG;
    let (mut x, mut v, mut t) = (0.0f32, 0.0f32, 0.0f32);
    while x < P::STROKE_M && t < limit_s {
        let a = carriage_force(P::STROKE_M, x, v, v_bus) / m;
        v = (v + a * dt).max(0.0);
        x += v * dt;
        t += dt;
    }
    t
}

/// Spring return from full stroke to the centre, motor off, s.
pub fn return_time_s(dt: f32, limit_s: f32) -> f32 {
    let m = P::MOVING_KG;
    let (mut x, mut v, mut t) = (P::STROKE_M, 0.0f32, 0.0f32);
    while x > 0.0 && t < limit_s {
        let a = carriage_force(0.0, x, v, P::V_NOM) / m;
        v += a * dt;
        x += v * dt;
        t += dt;
    }
    t
}

/// Lateral offset of the centre of mass when the carriage sits at `off`, mm:
/// the parking number the model prints (`mass.com_offset_with_load_mm`).
pub fn com_offset_mm(off: f32) -> f32 {
    let m = P::LOAD_KG * off.abs() * 1000.0; // g·mm
    let u0 = P::E_PARK_MM * P::BALL_M_KG; // g·mm of the residual
    (u0 * u0 + m * m).sqrt() / P::BALL_M_KG
}

/// Vector helper: unit direction of the rail in world space.
pub fn along(axis: Vector) -> Vector {
    axis
}

#[cfg(test)]
mod tests {
    use super::*;

    /// The generated constants must come from the model, not from this file.
    /// Runs the generator with `--check`; a stale file fails the suite.
    #[test]
    fn radial_params_match_model() {
        let out = std::process::Command::new("python3")
            .arg("tools/emit_radial_params.py")
            .arg("--check")
            .current_dir(env!("CARGO_MANIFEST_DIR"))
            .output()
            .expect("python3 must be available: the simulator reads its model from it");
        assert!(
            out.status.success(),
            "radial_params.rs is stale:\n{}\n{}",
            String::from_utf8_lossy(&out.stdout),
            String::from_utf8_lossy(&out.stderr)
        );
    }

    /// The ball + carriage pair must weigh the model's 281.000 g, not 281 + 63,
    /// and their combined inertia at full stroke must be the model's c.
    #[test]
    fn cue_plus_carriage_weighs_the_model_ball() {
        let total = P::SHELL_M_KG + P::LOAD_KG;
        assert!(
            (total - P::BALL_M_KG).abs() < 5.0e-4,
            "pair mass {:.6} kg vs {:.6}",
            total,
            P::BALL_M_KG
        );
        let i_tot = P::BALL_I_KGM2
            + P::LOAD_I_KGM2
            + P::LOAD_KG * P::STROKE_M * P::STROKE_M;
        let c = i_tot / (P::BALL_M_KG * P::BALL_R_M * P::BALL_R_M);
        assert!(
            (c - P::C_ROLL).abs() < 0.01 * P::C_ROLL,
            "assembly c = {c:.4} vs model {:.4}",
            P::C_ROLL
        );
    }

    /// The Rust drive must reproduce the python model's stroke times: 61.5 ms
    /// at 3.7 V and 86.7 ms at 3.0 V. This is what makes the sag scenario real.
    #[test]
    fn drive_reproduces_model_stroke_times() {
        let dt = 1.0e-5;
        let nom = stroke_time_s(P::V_NOM, dt, 2.0) * 1000.0;
        let sag = stroke_time_s(P::V_SAG, dt, 2.0) * 1000.0;
        assert!(
            (nom - P::T_STROKE_NOM_MS).abs() < 0.02 * P::T_STROKE_NOM_MS,
            "nominal stroke {nom:.2} ms vs model {:.2}",
            P::T_STROKE_NOM_MS
        );
        assert!(
            (sag - P::T_STROKE_SAG_MS).abs() < 0.02 * P::T_STROKE_SAG_MS,
            "sag stroke {sag:.2} ms vs model {:.2}",
            P::T_STROKE_SAG_MS
        );
        assert!(sag > nom + 15.0, "sag must cost time: {nom:.1} -> {sag:.1}");
    }

    /// The spring alone gets the carriage home: motor off, no current, and the
    /// residual `e` at the centre is the model's parking number.
    #[test]
    fn spring_return_parks_the_load_at_the_model_offset() {
        let t = return_time_s(1.0e-5, 2.0) * 1000.0;
        assert!(
            (t - P::T_RETURN_MS).abs() < 0.10 * P::T_RETURN_MS,
            "return {t:.2} ms vs model {:.2} (detent aids the last 0.6 mm)",
            P::T_RETURN_MS
        );
        let e_at_rest = com_offset_mm(0.0);
        assert!(
            (e_at_rest - P::E_PARK_MM).abs() < 1.0e-4,
            "parking e {e_at_rest:.4} mm vs model {:.4}",
            P::E_PARK_MM
        );
    }

    /// Engine test, not constants: drive the carriage to the stop and hold. The
    /// joint must clamp at ±12.05 mm — the load cannot leave the rail even
    /// though the motor keeps pushing. `max_off` over 0.6 s is the answer.
    #[test]
    fn the_load_stays_inside_the_rail() {
        use crate::sim::{Sim, SimCfg};
        let mut s = Sim::new(
            0.0,
            0.0,
            SimCfg { radial: true, ..SimCfg::default() },
        );
        s.set_cmd(P::STROKE_M);
        let mut max_off = 0.0f32;
        for _ in 0..(0.6 / s.dt) as usize {
            s.step();
            max_off = max_off.max(s.state().off.abs());
        }
        assert!(
            max_off <= P::STROKE_M + 1.0e-3,
            "carriage reached {:.4} mm, stroke is {:.4} mm",
            max_off * 1000.0,
            P::STROKE_M * 1000.0
        );
        // It must actually get there, or the clamp is vacuous.
        assert!(
            max_off >= 0.98 * P::STROKE_M,
            "carriage only reached {:.3} mm of {:.3}",
            max_off * 1000.0,
            P::STROKE_M * 1000.0
        );
    }

    /// Engine test: from full stroke with the motor off, the spring brings the
    /// carriage back — but not all the way. Dry friction (0.135 N) exceeds the
    /// spring at 1.35 mm, and the detent only starts pulling inside 0.6 mm, so
    /// the carriage stalls at ~0.7 mm: the detent never captures. The model's
    /// `return_time_s` integrates to x = 0 and does not see this. What must
    /// hold is that the stall is inside the friction band and the parked `e`
    /// stays small enough not to bias the roll-out.
    #[test]
    fn spring_return_parks_the_engine_inside_the_friction_band() {
        use crate::sim::{Sim, SimCfg};
        let mut s = Sim::new(
            0.0,
            0.0,
            SimCfg { radial: true, ..SimCfg::default() },
        );
        s.set_cmd(P::STROKE_M);
        while s.t < 0.30 && s.state().off < 0.99 * P::STROKE_M {
            s.step();
        }
        assert!(s.state().off > 0.98 * P::STROKE_M, "did not reach the stop");
        s.set_cmd(0.0);
        for _ in 0..(0.30 / s.dt) as usize {
            s.step();
        }
        let off_mm = s.state().off * 1000.0;
        let stall_mm = P::GUIDE_FRIC_N / P::SPRING_N_PER_MM;
        assert!(
            off_mm.abs() <= stall_mm + 0.05,
            "carriage parked at {off_mm:.3} mm, outside the {stall_mm:.2} mm friction band"
        );
        assert!(
            off_mm.abs() >= 0.6,
            "carriage reached the detent ({off_mm:.3} mm): the design changed"
        );
        let e = com_offset_mm(s.state().off);
        assert!(
            e <= 0.25,
            "parking e {e:.3} mm vs model {:.3}: too much roll-out bias",
            P::E_PARK_MM
        );
    }
}
