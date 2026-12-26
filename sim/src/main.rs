mod exp;
mod hinge;
mod impact;
mod radial;
mod radial_params;
mod report;
mod sim;

fn main() {
    let args: Vec<String> = std::env::args().collect();
    let cmd = args.get(1).map(|s| s.as_str()).unwrap_or("");
    match cmd {
        "roll" => exp::roll(),
        "steer" => exp::steer(),
        "pot" => exp::pot(),
        "oneaxis" => {
            exp::oneaxis();
        }
        "contact" => exp::contact(),
        "hinge" => {
            exp::hinge();
        }
        "radial" => {
            exp::radial();
        }

        "all" => {
            exp::roll();
            exp::steer();
            exp::pot();
            let rail = exp::oneaxis();
            exp::contact();
            let hinge = exp::hinge();
            let radial = exp::radial();
            // The owner table is composed from all sweeps in one place, so no
            // number in it can be typed by hand.
            exp::verdict(&rail, &hinge, &radial);
        }
        _ => {
            eprintln!(
                "usage: cargo run --release -- <roll|steer|pot|oneaxis|contact|hinge|radial|all>"
            );
            std::process::exit(2);
        }
    }
}

#[cfg(test)]
mod tests {
    use crate::sim::*;
    use rapier3d::prelude::*;

    /// The ball must not drift or sink while sitting still with the carriage centred.
    #[test]
    fn ball_at_rest_stays_put() {
        let mut s = Sim::new(0.0, 0.0, SimCfg::default());
        for _ in 0..240 {
            s.set_cmd(0.0);
            s.step();
        }
        let st = s.state();
        assert!(st.pos.x.abs() < 1e-3, "x drifted: {}", st.pos.x);
        assert!(st.pos.z.abs() < 1e-3, "z drifted: {}", st.pos.z);
        assert!((st.pos.y - R).abs() < 5e-4, "y = {} vs R = {}", st.pos.y, R);
        assert!(st.vel.length() < 1e-3, "still moving: {:?}", st.vel);
    }

    /// A head-on strike with the carriage centred must not steer the ball.
    #[test]
    fn symmetric_strike_does_not_steer() {
        let mut s = Sim::new(0.0, 0.0, SimCfg::default());
        s.set_strike(1.0);
        let tr = run_to(&mut s, Ctrl::Zero, 1.1667, 4.0, 4);
        let lat = tr.lat_at(1.1667).expect("trace");
        assert!(lat.abs() < 3e-3, "lateral drift {:+.3} mm", lat * 1000.0);
    }

    /// Flipping the sign of d must flip the sign of the lateral displacement.
    #[test]
    fn offset_sign_flips_lateral_displacement() {
        let mut a = Sim::new(0.0, 0.0, SimCfg::default());
        a.set_strike(1.0);
        let ta = run_to(&mut a, Ctrl::Hold { d: D_MAX }, 0.35, 4.0, 2);
        let mut b = Sim::new(0.0, 0.0, SimCfg::default());
        b.set_strike(1.0);
        let tb = run_to(&mut b, Ctrl::Hold { d: -D_MAX }, 0.35, 4.0, 2);
        let la = ta.lat_at(0.30).expect("a");
        let lb = tb.lat_at(0.30).expect("b");
        assert!(la.abs() > 0.005, "effect too small: {:.3} mm", la * 1000.0);
        assert!(la * lb < 0.0, "signs: {:.3} vs {:.3}", la, lb);
        assert!((la + lb).abs() < 0.15 * la.abs(), "not antisymmetric");
    }

    /// Rolling must stay slip-free enough for the analytic model to be meaningful.
    #[test]
    fn rolling_slip_is_small() {
        let mut s = Sim::new(0.0, 0.0, SimCfg::default());
        s.set_strike(1.0);
        let tr = run_to(&mut s, Ctrl::Zero, 1.1667, 4.0, 4);
        let mut max_ratio: f32 = 0.0;
        for r in &tr.recs {
            if r.v.abs() > 0.2 {
                let sl = (r.slip_long * r.slip_long + r.slip_lat * r.slip_lat).sqrt();
                max_ratio = max_ratio.max(sl / r.v.abs());
            }
        }
        assert!(max_ratio < 0.05, "slip ratio {:.1}%", max_ratio * 100.0);
    }

    /// A rail along the path cannot steer at all; a rail across it is the whole drive.
    #[test]
    fn rail_along_path_does_not_steer() {
        let mut s = Sim::new(0.0, 0.0, SimCfg { joint_axis: Vector::X, ..SimCfg::default() });
        s.set_strike(1.0);
        let tr = run_to(&mut s, Ctrl::Ramp { x_on: 0.02, x_end: 0.20, d: D_MAX }, 0.80, 4.0, 2);
        let along = tr.lat_at(0.75).expect("trace");
        assert!(along.abs() < 1e-4, "rail along x steered: {:+.4} mm", along * 1000.0);

        let mut t = Sim::new(0.0, 0.0, SimCfg { joint_axis: Vector::Z, ..SimCfg::default() });
        t.set_strike(1.0);
        let tr2 = run_to(&mut t, Ctrl::Ramp { x_on: 0.02, x_end: 0.20, d: D_MAX }, 0.80, 4.0, 2);
        let across = tr2.lat_at(0.75).expect("trace");
        assert!(across.abs() > 0.05, "rail across z did not steer: {:+.3} mm", across * 1000.0);
    }

    /// The lateral projection of a body-fixed rail does not change while the ball
    /// rolls: rolling is a rotation about that very axis. Only the along-track
    /// component turns, so there is no "phase" to wait for.
    ///
    /// The tolerance is 0.05 rather than 1e-3 because the *numerical* rolling
    /// axis wanders: measured u_z drift over 2.85 m is 0.029 at dt = 1/240,
    /// 0.006 at 1/960 and 0.004 at 1/3840 — first order in dt, i.e. an
    /// integration artifact, not a property of the geometry.
    #[test]
    fn rail_lateral_projection_is_roll_invariant() {
        for psi in [15.0f32, 30.0, 45.0, 60.0] {
            let p = psi.to_radians();
            let c = SimCfg { joint_axis: Vector::new(p.cos(), 0.0, p.sin()), ..SimCfg::default() };
            let mut s = Sim::new(0.0, 0.0, c);
            s.set_strike(1.5);
            let (mut uz_min, mut uz_max) = (f32::MAX, f32::MIN);
            let (mut ux_min, mut ux_max) = (f32::MAX, f32::MIN);
            for k in 0..(2.0 / s.dt) as usize {
                s.set_cmd(0.0);
                s.step();
                let st = s.state();
                uz_min = uz_min.min(st.axis.z);
                uz_max = uz_max.max(st.axis.z);
                if s.travel() < 1.0 {
                    ux_min = ux_min.min(st.axis.x);
                    ux_max = ux_max.max(st.axis.x);
                }
                let _ = k;
            }
            let want = p.sin();
            assert!(
                (uz_min - want).abs() < 5e-2 && (uz_max - want).abs() < 5e-2,
                "psi={psi}: |u_z| moved {uz_min:.4}..{uz_max:.4}, sin = {want:.4}"
            );
            assert!(
                ux_max - ux_min > 0.5 * p.cos().abs(),
                "psi={psi}: u_x never turned, spread {:.3}",
                ux_max - ux_min
            );
        }
    }

    /// The hinge steers with `u_z = sin θ` whatever the azimuth and however far
    /// the shell has rolled: the elevation trunnion is perpendicular to the arm
    /// and to the rolling axis and rides on the azimuth ring, so `φ` never
    /// enters the projection. The dynamic tolerance is wide (±20 %) because the
    /// ball's own yaw is itself a consequence of the drift; the point of the
    /// test is that the projection never collapses to zero, which is what a
    /// y-fixed trunnion (`|cos φ|·sin θ`) or the world-lateral mix-up would do.
    #[test]
    fn hinge_steering_projection_is_azimuth_and_roll_invariant() {
        use crate::hinge::Hinge;
        let elev = 24.0f32.to_radians();
        let want = elev.sin();

        // (1) Exact in the ball frame: neither φ nor a roll about z touches u_z.
        for phi in (0..360).step_by(30) {
            let h = Hinge::new(D_HINGE, M_LOAD, elev, (phi as f32).to_radians(), elev);
            assert!(
                (h.dir_local().z - want).abs() < 1e-6,
                "phi={phi}: dir_local().z = {:.6}, want sin 24 = {want:.6}",
                h.dir_local().z
            );
            for roll in (0..360).step_by(45) {
                let r = Rotation::from_axis_angle(Vector::Z, (roll as f32).to_radians());
                let uz = r.mul_vec3(h.dir_local()).z;
                assert!(
                    (uz - want).abs() < 1e-6,
                    "phi={phi}, roll={roll}: u_z = {uz:.6}, want {want:.6}"
                );
            }
        }

        // (2) Dynamic: rolling with the load held at full elevation. Absolute
        // u_z sags or grows a little because the shell yaws as it drifts, but the
        // projection must be the same at every ψ₀ — φ must not enter it at all.
        let mut means: Vec<f32> = Vec::new();
        for psi in (0..360).step_by(30) {
            let c = SimCfg {
                hinge: true,
                slider: false,
                hinge_phi_deg: psi as f32,
                hinge_elev_deg: 24.0,
                restitution: 0.0,
                ..SimCfg::default()
            };
            let mut s = Sim::new(0.0, 0.0, c);
            s.set_strike(1.2);
            s.set_cmd(D_HINGE * want);
            while s.travel() < 0.05 {
                s.step(); // skip the 13 ms slew out to 24°
            }
            let (mut lo, mut sum, mut n) = (f32::MAX, 0.0f32, 0usize);
            while s.travel() < 0.35 {
                s.step();
                let uz = s.state().axis.z;
                lo = lo.min(uz);
                sum += uz;
                n += 1;
            }
            let mean = sum / n as f32;
            assert!(
                (mean / want - 1.0).abs() < 0.25,
                "psi={psi}: mean u_z = {mean:.3} over 0.3 m, want sin 24 = {want:.3} ±25 %"
            );
            assert!(
                lo > 0.25 * want,
                "psi={psi}: projection collapsed to {lo:.3} — a φ-dependent trunnion looks like this"
            );
            means.push(mean);
        }
        let mn = means.iter().cloned().fold(f32::MAX, f32::min);
        let mx = means.iter().cloned().fold(f32::MIN, f32::max);
        assert!(
            mx / mn < 1.30,
            "u_z depends on ψ₀: means {mn:.3}…{mx:.3} over 12 azimuths"
        );
    }

    /// The rail invariant test must reject the rejected idealization: if the
    /// rail were re-projected onto world +z every step, `|u_z|` would be 1 at
    /// every ψ₀. Without this control, `rail_lateral_projection_is_roll_invariant`
    /// could pass on a substituted axis and prove nothing.
    #[test]
    fn rail_projection_test_rejects_world_lateral_substitution() {
        // Only ψ₀ where sin ψ is well below 1: there |u_z| = 1 is distinguishable
        // from the real projection, so the control actually has teeth.
        for psi in [10.0f32, 30.0, 45.0] {
            let p = psi.to_radians();
            let c = SimCfg {
                joint_axis: Vector::new(p.cos(), 0.0, p.sin()),
                world_lateral: true,
                ..SimCfg::default()
            };
            let mut s = Sim::new(0.0, 0.0, c);
            s.set_strike(1.5);
            let (mut lo, mut hi) = (f32::MAX, f32::MIN);
            for _ in 0..(2.0 / s.dt) as usize {
                s.set_cmd(0.0);
                s.step();
                let z = s.state().axis.z.abs();
                lo = lo.min(z);
                hi = hi.max(z);
            }
            assert!(
                lo > 0.95 && hi < 1.05,
                "world_lateral should hold |u_z| = 1, got {lo:.3}..{hi:.3}"
            );
            assert!(
                (lo - p.sin()).abs() > 0.15,
                "psi={psi}: the substitution kept sin ψ ({lo:.3}); the invariant test would not catch it"
            );
        }
    }

    /// With the axis re-projected onto world +z every step (the idealized
    /// two-axis drive), the shell's yaw at the strike is unobservable.
    #[test]
    fn two_axis_drive_ignores_shell_yaw() {
        let mut prev: Option<f32> = None;
        for psi in [0.0f32, 30.0, 60.0, 90.0, 120.0] {
            let p = psi.to_radians();
            let c = SimCfg {
                joint_axis: Vector::new(p.cos(), 0.0, p.sin()),
                world_lateral: true,
                ..SimCfg::default()
            };
            let mut s = Sim::new(0.0, 0.0, c);
            s.set_strike(1.0);
            let tr = run_to(&mut s, Ctrl::Ramp { x_on: 0.02, x_end: 0.20, d: D_MAX }, 0.80, 4.0, 2);
            let lat = tr.lat_at(0.75).expect("trace");
            if let Some(q) = prev {
                assert!(
                    (lat - q).abs() < 1e-5,
                    "two-axis lateral depends on psi={psi}: {:.6} vs {:.6}",
                    lat,
                    q
                );
            }
            prev = Some(lat);
        }
        assert!(prev.unwrap().abs() > 0.05, "two-axis drive did not steer");
    }

    /// The analytic ball-ball impact must be exact by construction: the delivered
    /// speeds are what `impact::ball_ball` returns, not a re-solve by the engine.
    #[test]
    fn analytic_strike_is_injected_verbatim() {
        let e = 0.95;
        let mut s =
            Sim::new(0.0, 0.0, SimCfg { slider: false, restitution: e, ..SimCfg::default() });
        let (tgt, _) = s.add_target(Vector::new(0.30, R, 0.0), e);
        s.set_strike(1.5);
        for _ in 0..(0.14 / s.dt) as usize {
            s.set_cmd(0.0);
            s.step();
        }
        let v_pre = s.state().vel.x;
        let out = s.inject_impact(tgt, e, MU_BB);
        let rb = s.world.bodies.get(tgt).unwrap();
        let (v, om) = (rb.linvel(), rb.angvel());
        assert!(
            (v.length() - out.v_tgt.length()).abs() < 1e-6,
            "|v_tgt| {:.6} injected as {:.6}",
            v.length(),
            out.v_tgt.length()
        );
        // equal masses, head-on: the target leaves at (1+e)/2·v, the cue keeps (1−e)/2·v
        let want_v = 0.5 * (1.0 + e) * v_pre;
        assert!(
            (v.length() - want_v).abs() < 2e-3,
            "e = 0.95 must give (1+e)/2·{v_pre:.3} = {want_v:.3}, got {:.3}",
            v.length()
        );
        assert!(om.y.abs() < 1e-6, "head-on spun the target: {:.3e}", om.y);
        assert!(out.throw_rad.abs() < 1e-6, "head-on throw {:.3e}", out.throw_rad);
        assert!(!out.sliding, "head-on must not slide tangentially");
    }

    /// A cut shot must deliver exactly the analytic throw and spin: what the
    /// engine stores is what `impact::ball_ball` says, recomputed independently
    /// from the pre-impact state.
    #[test]
    fn cut_shot_throw_and_spin_are_exact() {
        let e = 0.95;
        let b = crate::impact::Ball::new(M_BALL, I_BALL);
        let loc = 30.0f32.to_radians();
        let mut s =
            Sim::new(0.0, 0.0, SimCfg { slider: false, restitution: e, ..SimCfg::default() });
        let dirt = Vector::new(loc.cos(), 0.0, loc.sin()) * (2.0 * R * 1.02);
        let (tgt, _) = s.add_target(Vector::new(0.30, R, 0.0) + dirt, e);
        s.set_strike(1.5);
        for _ in 0..(0.14 / s.dt) as usize {
            s.set_cmd(0.0);
            s.step();
        }
        // independent analytic answer for the state the strike actually happens in
        let crb = s.world.bodies.get(s.cue).unwrap();
        let (cp, cv, com) = (crb.translation(), crb.linvel(), crb.angvel());
        let trb = s.world.bodies.get(tgt).unwrap();
        let (tp, tv, tom) = (trb.translation(), trb.linvel(), trb.angvel());
        let n = Vector::new(tp.x - cp.x, 0.0, tp.z - cp.z);
        let n = if n.length() > 1e-9 { n.normalize() } else { Vector::X };
        let want = crate::impact::ball_ball(b, cv, com.y, b, tv, tom.y, n, R, e, MU_BB);
        // the line of centres must really be off-axis, otherwise throw is trivial
        let cut = want.throw_rad.to_degrees().abs();
        assert!(cut > 0.5, "geometry not a cut: throw {cut:.3}°");

        let out = s.inject_impact(tgt, e, MU_BB);
        let rb = s.world.bodies.get(tgt).unwrap();
        assert!(
            (rb.linvel() - want.v_tgt).length() < 1e-6,
            "v_tgt {:?} vs analytic {:?}",
            rb.linvel(),
            want.v_tgt
        );
        assert!(
            (rb.angvel().y - want.om_tgt).abs() < 1e-6,
            "spin {:.5} vs analytic {:.5}",
            rb.angvel().y,
            want.om_tgt
        );
        assert!(
            (out.throw_rad - want.throw_rad).abs() < 1e-6,
            "throw {:.4}° vs analytic {:.4}°",
            out.throw_rad.to_degrees(),
            want.throw_rad.to_degrees()
        );
        // and the same spin must not be zero: a cut shot throws and spins
        assert!(rb.angvel().y.abs() > 1.0, "cut shot gave no spin: {:.3}", rb.angvel().y);
    }



    /// Rolling resistance: the steady deceleration must be μ_r·g/(1+I/(mR²)) — a
    /// constant, not a decay proportional to speed (which is what angular damping
    /// would give).
    #[test]
    fn rolling_resistance_decelerates_as_theory() {
        let c = SimCfg { slider: false, restitution: 0.0, mu_r: MU_R, ..SimCfg::default() };
        let mut s = Sim::new(0.0, 0.0, c);
        s.set_strike(1.2);
        let tr = run_to(&mut s, Ctrl::Zero, 1.0, 8.0, 2);
        // slope of v(t) over a window where the ball is still rolling fast
        let t0 = 0.15;
        let t1 = 0.55;
        let v0 = tr.recs.iter().find(|r| r.t >= t0).map(|r| r.v).unwrap();
        let v1 = tr.recs.iter().find(|r| r.t >= t1).map(|r| r.v).unwrap();
        let a_sim = (v0 - v1) / (t1 - t0);
        let a_th = MU_R * GRAV / (1.0 + I_BALL / (M_BALL * R * R));
        assert!(
            (a_sim - a_th).abs() < 0.02 * a_th,
            "deceleration {:.4} vs theory {:.4} m/s² ({:+.1}%)",
            a_sim,
            a_th,
            100.0 * (a_sim - a_th) / a_th
        );
    }
}
