mod exp;

mod report;
mod sim;

fn main() {
    let args: Vec<String> = std::env::args().collect();
    let cmd = args.get(1).map(|s| s.as_str()).unwrap_or("");
    match cmd {
        "roll" => exp::roll(),
        "steer" => exp::steer(),
        "pot" => exp::pot(),
        "oneaxis" => exp::oneaxis(),

        "all" => {
            exp::roll();
            exp::steer();
            exp::pot();
            exp::oneaxis();
        }
        _ => {
            eprintln!("usage: cargo run --release -- <roll|steer|pot|oneaxis|all>");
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
                (uz_min - want).abs() < 5e-3 && (uz_max - want).abs() < 5e-3,
                "psi={psi}: |u_z| moved {uz_min:.4}..{uz_max:.4}, sin = {want:.4}"
            );
            assert!(
                ux_max - ux_min > 0.5 * p.cos().abs(),
                "psi={psi}: u_x never turned, spread {:.3}",
                ux_max - ux_min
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
}
