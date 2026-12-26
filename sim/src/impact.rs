//! Analytic ball-ball impact (Coriolis / Dr. Dave), injected into the engine as
//! post-impact velocities.
//!
//! Why this module exists. Measured in `rnd/spike/spike.md`, rapier's contact
//! solver gets the tangential response of a cut shot wrong: at 30° and 2 m/s it
//! gives the target a spin of 3.17 rad/s against the analytic 5.50 (2.85x too
//! small) and a throw of −4.62° against −2.86°, and the error does not shrink
//! with the step (24.11° at dt = 1/7680 against 27.14°) nor with solver
//! iterations (4…64 converge to the same place). Angular momentum about the
//! contact point is not conserved by the contact model: the tangential impulse
//! it delivers is 1.64x the Coulomb limit while the spin it delivers is 0.35x
//! of what that same impulse requires.
//!
//! So the strike is computed here in closed form and handed to the engine as
//! initial velocities. The engine then only carries the balls: rolling, cloth
//! friction, spin, geometry. That is the split the spike recommended, and it
//! makes throw and spin exact *by construction* — the remaining engine error is
//! confined to what happens after the strike.

use rapier3d::prelude::*;

/// One ball as the impact sees it: mass and inertia about the vertical axis.
#[derive(Clone, Copy, Debug)]
pub struct Ball {
    pub m: f32,
    pub i: f32,
}

impl Ball {
    pub fn new(m: f32, i: f32) -> Self {
        Ball { m, i }
    }
    /// c = I/(m R²)
    pub fn c(&self, r: f32) -> f32 {
        self.i / (self.m * r * r)
    }
}

/// Post-impact state of the pair plus the impulses that produced it.
#[derive(Clone, Copy, Debug, Default)]
pub struct ImpactOut {
    pub v_cue: Vector,
    pub v_tgt: Vector,
    /// spin about +Y, rad/s
    pub om_cue: f32,
    pub om_tgt: f32,
    /// normal impulse, N·s
    pub j_n: f32,
    /// tangential impulse on the target, N·s, signed along `t = ŷ × n`
    pub j_t: f32,
    /// true when the tangential impulse hit the Coulomb ceiling (slip survives)
    pub sliding: bool,
    /// throw angle of the target, rad: signed angle from `n` to `v_tgt`,
    /// positive towards `t` (so it is negative when the target is thrown
    /// towards the cue's line, which is the usual case on a cut shot)
    pub throw_rad: f32,
}

/// Two-ball impact in the horizontal plane.
///
/// `n` — unit line of centres, from the cue to the target (horizontal).
/// `t = ŷ × n` — tangential direction; `(n, t, ŷ)` is right-handed.
/// Spins are scalars about +Y.
///
/// Coriolis / Dr. Dave, unequal masses and inertias:
///
/// ```text
/// J_n   = (1+e)·v_n / (1/m1 + 1/m2)                       v_n = (v1−v2)·n
/// k_t   = 1/m1 + 1/m2 + R²/I1 + R²/I2
/// s     = (v1−v2)·t + R·(ω1 + ω2)                         contact-point slip
/// J_t   = clamp(s/k_t, −μ·J_n, +μ·J_n)                    Coulomb ceiling
/// v1'   = v1 − (J_n·n + J_t·t)/m1      v2' = v2 + (J_n·n + J_t·t)/m2
/// ω1'   = ω1 − R·J_t/I1                ω2' = ω2 − R·J_t/I2
/// ```
///
/// The two spins get the *same* torque: the forces are equal and opposite at
/// the same contact point, so `r1 × F1 = (−r2) × (−F2)`. That is why a stun
/// shot leaves the cue and the target with the same spin.
pub fn ball_ball(
    b1: Ball,
    v1: Vector,
    om1: f32,
    b2: Ball,
    v2: Vector,
    om2: f32,
    n: Vector,
    r: f32,
    e: f32,
    mu: f32,
) -> ImpactOut {
    let n = Vector::new(n.x, 0.0, n.z).normalize();
    let t = Vector::new(0.0, 1.0, 0.0).cross(n);
    let vn = (v1 - v2).dot(n);
    let jn = if vn > 0.0 {
        (1.0 + e) * vn / (1.0 / b1.m + 1.0 / b2.m)
    } else {
        0.0
    };
    let slip = (v1 - v2).dot(t) + r * (om1 + om2);
    let k_t = 1.0 / b1.m + 1.0 / b2.m + r * r / b1.i + r * r / b2.i;
    let j_stop = if k_t > 0.0 { slip / k_t } else { 0.0 };
    let j_max = (mu * jn).abs();
    // μ < 0 is unphysical and only used by the sign test: it inverts the cone,
    // which must flip the sign of the throw without touching the normal part.
    let jt = if mu >= 0.0 {
        j_stop.clamp(-j_max, j_max)
    } else {
        -j_stop.clamp(-j_max, j_max)
    };
    let sliding = j_stop.abs() > j_max + 1e-12;

    let p = n * jn + t * jt;
    let v_cue = v1 - p / b1.m;
    let v_tgt = v2 + p / b2.m;
    let om_cue = om1 - r * jt / b1.i;
    let om_tgt = om2 - r * jt / b2.i;
    let throw_rad = v_tgt.dot(t).atan2(v_tgt.dot(n));
    ImpactOut {
        v_cue,
        v_tgt,
        om_cue,
        om_tgt,
        j_n: jn,
        j_t: jt,
        sliding,
        throw_rad,
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    /// Canonical cut shot of the spike: equal balls, c = 0.4516, 30° to the
    /// line of centres, v = 2 m/s, e = 0.95, μ_bb = 0.05.
    /// Reference numbers (rnd/spike/spike.md §3): |v_tgt| = 1.69086,
    /// angle 27.1376°, throw −2.8624°, ω_tgt = −5.4992, v_cue = 0.91659.
    #[test]
    fn matches_the_spike_canonical_cut() {
        let r = 0.034f32;
        let m = 0.281f32;
        let c = 0.4516f32;
        let b = Ball::new(m, c * m * r * r);
        let th = 30.0f32.to_radians();
        // n = +x, cue velocity at +30° towards +z (t = ŷ × x̂ = −ẑ, so the cue
        // slides along −t and the target is thrown towards +t).
        let v1 = Vector::new(2.0 * th.cos(), 0.0, 2.0 * th.sin());
        let o = ball_ball(b, v1, 0.0, b, Vector::ZERO, 0.0, Vector::X, r, 0.95, 0.05);
        let sp = o.v_tgt.length();
        assert!((sp - 1.69086).abs() < 2e-3, "|v_tgt| = {sp:.5}");
        let ang = o.throw_rad.to_degrees();
        assert!((ang + 2.8624).abs() < 0.02, "throw = {ang:.4}° (spike −2.8624)");
        assert!((o.om_tgt.abs() - 5.4992).abs() < 0.01, "ω_tgt = {:.4}", o.om_tgt);
        assert!((o.v_cue.length() - 0.91659).abs() < 2e-3, "v_cue = {:.5}", o.v_cue.length());
        assert!(o.sliding, "the spike's shot slides: J_t is Coulomb-limited");
        // equal balls get the same spin
        assert!((o.om_cue - o.om_tgt).abs() < 1e-5);
        // energy must not grow
        let e0 = 0.5 * m * v1.length_squared();
        let e1 = 0.5 * m * (o.v_cue.length_squared() + o.v_tgt.length_squared())
            + 0.5 * b.i * (o.om_cue * o.om_cue + o.om_tgt * o.om_tgt);
        assert!(e1 < e0, "energy grew: {e0:.5} -> {e1:.5}");
    }

    /// Flipping the sign of μ_bb must flip the sign of the throw.
    #[test]
    fn mu_sign_flips_throw() {
        let r = 0.034f32;
        let b = Ball::new(0.281, 0.4469 * 0.281 * r * r);
        let th = 30.0f32.to_radians();
        let v1 = Vector::new(2.0 * th.cos(), 0.0, 2.0 * th.sin());
        let a = ball_ball(b, v1, 0.0, b, Vector::ZERO, 0.0, Vector::X, r, 0.95, 0.05);
        let c = ball_ball(b, v1, 0.0, b, Vector::ZERO, 0.0, Vector::X, r, 0.95, -0.05);
        assert!(a.j_t * c.j_t < 0.0, "j_t signs: {} {}", a.j_t, c.j_t);
        assert!(a.om_tgt * c.om_tgt < 0.0, "spin signs: {} {}", a.om_tgt, c.om_tgt);
        assert!((a.om_tgt + c.om_tgt).abs() < 1e-6, "not antisymmetric");
        // the normal part must not move
        assert!((a.v_tgt.x - c.v_tgt.x).abs() < 1e-6);
    }

    /// Head-on with no spin: no tangential impulse at all, target leaves along
    /// +n at (1+e)/2·v, cue keeps the rest.
    #[test]
    fn head_on_is_pure_normal() {
        let r = 0.034f32;
        let b = Ball::new(0.281, 0.4469 * 0.281 * r * r);
        let o = ball_ball(
            b,
            Vector::new(2.0, 0.0, 0.0),
            0.0,
            b,
            Vector::ZERO,
            0.0,
            Vector::X,
            r,
            0.95,
            0.05,
        );
        assert!(o.j_t.abs() < 1e-9);
        assert!((o.v_tgt.x - 1.95).abs() < 1e-4, "v_tgt = {}", o.v_tgt.x);
        assert!((o.v_cue.x - 0.05).abs() < 1e-4, "v_cue = {}", o.v_cue.x);
        assert!(o.v_tgt.z.abs() < 1e-7 && o.om_tgt.abs() < 1e-7);
    }
}
