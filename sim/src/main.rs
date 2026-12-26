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


}
