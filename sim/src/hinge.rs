//! 2-DOF hinge load: one mass on an arm of length `d`, azimuth (360°) plus
//! elevation (±24°), driven by a real N20 through a 1:1 pair.
//!
//! This replaces the prismatic joint of `sim.rs`. The prismatic joint is a rail
//! fixed in the shell: it can only push along one line, and `world_lateral` was
//! an outright idealization (the rail re-projected onto world +z every step,
//! which no single motor can do). The accepted design is one load on a 2-DOF
//! hinge (`docs/decision.md` §1e), so the sim has to carry that instead.
//!
//! What is modelled, and how:
//!
//! * The load is a **point mass on a sphere of radius `d`** in the ball's own
//!   frame. Azimuth `φ` is free and is *carried by rolling* — pure rolling is a
//!   rotation about the ball's local z, which is the azimuth axis, so the motor
//!   would have to counter-rotate at `v/R` (30–60 rad/s) to hold a world
//!   azimuth, and it cannot. Elevation `θ` is about a trunnion perpendicular to
//!   the arm and to the rolling axis, mounted on the azimuth ring and turning
//!   with it, so rolling does not touch it: that is the one degree of freedom
//!   that steers. Its lateral projection is `u_z = sin θ` for every azimuth —
//!   `φ` never enters it.
//! * The load is **kinematically driven**: its direction is integrated with a
//!   hard slew ceiling `w_max` (the flip model's measured peak, 32.2 rad/s) and
//!   zero delay.
//! * The force it puts on the shell is `F = m·(a − g)` at the load point, where
//!   `a` is the load's actual world acceleration (ball translation + ball
//!   rotation + slew), differentiated numerically. Applying `−F` at the point
//!   gives the shell both the force and the motor's reaction torque, because
//!   `(d·u) × (−F) = −(d·u) × F_t` is exactly the torque the motor had to make.
//! * The **tangential part of `F` is capped** by the motor's torque-speed line
//!   `τ(ω) = k·((V − k·ω)/R − I₀)`: `|F_t| ≤ τ(|ω_slew|)/d`. Without that cap
//!   the hinge would be the old `world_lateral` under a new name.
//!
//! Idealizations that remain, stated plainly:
//!
//! * when the motor saturates we **cut the transmitted force** instead of
//!   letting the load sag away from the commanded direction. The sim therefore
//!   under-drives, never over-drives: it cannot claim more thrust than the motor
//!   can make, but it also does not model the load falling behind.
//! * the hinge is massless and frictionless, backlash and encoder delay are
//!   zero, the load is a point mass (no inertia of its own about its centre).
//! * reachable directions are the band `|u_z| ≤ sin 24°` (plus any azimuth), not
//!   the whole sphere — that is the real machine. `elev_max` is a parameter so
//!   the report can price the limit against a full sphere.

use rapier3d::prelude::*;

/// N20 through a 1:1 pair, from `src/apool/mass.py` (`motor_*`).
pub const V_BUS: f32 = 3.7; // V
pub const K_M: f32 = 0.049989; // N·m/A
pub const R_OHM: f32 = 7.651411; // Ω
pub const I_IDLE: f32 = 0.1; // A
/// Peak shaft speed of the flip model (`mass.flip_kinematics(180°)`), rad/s.
pub const W_MAX: f32 = 32.23;
/// Load mass of the accepted hinge (`mass.load_mass_g`), kg.
pub const M_LOAD_HINGE: f32 = 0.065;

/// Motor torque at shaft speed `w`, N·m. Zero above the no-load speed.
pub fn motor_torque(w: f32) -> f32 {
    let i = (V_BUS - K_M * w) / R_OHM;
    if i <= I_IDLE {
        0.0
    } else {
        K_M * (i - I_IDLE)
    }
}

#[derive(Clone, Copy, Debug)]
pub struct Hinge {
    pub d: f32,
    pub m: f32,
    pub elev_max: f32, // rad
    pub w_max: f32,    // rad/s
    /// Azimuth in the ball frame, rad — fixed, rolling carries it. It turns the
    /// arm in the equatorial plane only; `u_z = sin θ` does not depend on it.
    pub phi: f32,
    pub elev: f32,     // rad
    pub elev_cmd: f32, // rad
    p_prev: Vector,
    v_prev: Vector,
    /// diagnostics of the last step
    pub tau_need: f32,
    pub tau_avail: f32,
    pub sat_steps: u32,
    pub steps: u32,
}

impl Hinge {
    pub fn new(d: f32, m: f32, elev_max: f32, phi: f32, elev: f32) -> Self {
        let e = elev.clamp(-elev_max, elev_max);
        Hinge {
            d,
            m,
            elev_max,
            w_max: W_MAX,
            phi,
            elev: e,
            elev_cmd: e,
            p_prev: Vector::ZERO,
            v_prev: Vector::ZERO,
            tau_need: 0.0,
            tau_avail: 0.0,
            sat_steps: 0,
            steps: 0,
        }
    }

    /// Direction of the load in the ball's frame.
    pub fn dir_local(&self) -> Vector {
        Vector::new(
            self.elev.cos() * self.phi.cos(),
            self.elev.cos() * self.phi.sin(),
            self.elev.sin(),
        )
    }

    /// Command the elevation that would put the load `off` metres to the side.
    /// `off` is the lateral offset of the load, so it saturates at
    /// `d·sin(elev_max)` — the honest reach of the mechanism.
    pub fn set_off_cmd(&mut self, off: f32) {
        let s = (off / self.d).clamp(-self.elev_max.sin(), self.elev_max.sin());
        self.elev_cmd = s.asin();
    }

    /// Lateral offset of the load, m.
    pub fn off_world(&self, rot: Rotation) -> f32 {
        self.d * rot.mul_vec3(self.dir_local()).z
    }

    /// Prime the numerical derivative; call once after the bodies are placed.
    pub fn init(&mut self, rot: Rotation, pos: Vector, vel: Vector, om: Vector) {
        let u = rot.mul_vec3(self.dir_local());
        self.p_prev = pos + u * self.d;
        self.v_prev = vel + om.cross(u * self.d);
    }

    /// Advance the drive by one step and return `(impulse on the shell, point)`.
    pub fn reaction(
        &mut self,
        dt: f32,
        rot: Rotation,
        pos: Vector,
        vel: Vector,
        om: Vector,
        g: f32,
    ) -> (Vector, Vector) {
        // 1. slew the elevation towards the command, rate-limited
        let de = (self.elev_cmd - self.elev).clamp(-self.w_max * dt, self.w_max * dt);
        self.elev = (self.elev + de).clamp(-self.elev_max, self.elev_max);
        let w_slew = de / dt;

        // 2. where the load is and how fast it moves
        let u = rot.mul_vec3(self.dir_local());
        let p = pos + u * self.d;
        let v_load = (p - self.p_prev) / dt;
        let a = (v_load - self.v_prev) / dt;

        // 3. the force the shell must put on the load
        let f = (a - Vector::new(0.0, -g, 0.0)) * self.m;
        let f_r = u * f.dot(u);
        let mut f_t = f - f_r;
        let tau_need = self.d * f_t.length();
        let tau_avail = motor_torque(w_slew.abs());
        if tau_need > tau_avail && tau_need > 1e-12 {
            f_t *= tau_avail / tau_need;
            self.sat_steps += 1;
        }
        self.tau_need = tau_need;
        self.tau_avail = tau_avail;
        self.steps += 1;
        self.p_prev = p;
        self.v_prev = v_load;

        (-(f_r + f_t) * dt, p)
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    /// The torque ceiling must bind: a load at full elevation cannot be pushed
    /// sideways with more than `τ_max/d` newtons, whatever the kinematics say.
    #[test]
    fn torque_ceiling_caps_the_force() {
        let mut h = Hinge::new(0.01269, 0.065, 24.0f32.to_radians(), 0.0, 24.0f32.to_radians());
        // demand a huge lateral acceleration by faking a big velocity jump
        h.init(Rotation::IDENTITY, Vector::ZERO, Vector::ZERO, Vector::ZERO);
        let dt = 1.0 / 240.0;
        h.v_prev = Vector::new(0.0, 0.0, -50.0); // 50 m/s backwards in one step
        let (imp, _p) = h.reaction(dt, Rotation::IDENTITY, Vector::ZERO, Vector::ZERO, Vector::ZERO, 9.81);
        let f = imp / dt;
        let u = h.dir_local();
        let f_t = f - u * f.dot(u);
        let cap = motor_torque(0.0) / h.d;
        assert!(f_t.length() <= cap * 1.01, "|F_t| = {:.3} N above cap {cap:.3} N", f_t.length());
        assert!(h.sat_steps > 0, "the ceiling never engaged");
        assert!(h.tau_need > h.tau_avail, "need {:.4} vs avail {:.4}", h.tau_need, h.tau_avail);
    }

    /// At rest with the load horizontal the shell must feel exactly the weight
    /// of the load; the lateral part of that reaction is what steers.
    #[test]
    fn static_load_feels_its_weight() {
        let mut h = Hinge::new(0.01269, 0.065, 24.0f32.to_radians(), 0.0, 0.0);
        h.set_off_cmd(1.0); // saturates at sin 24°
        assert!((h.elev_cmd.to_degrees() - 24.0).abs() < 1e-3);
        let dt = 1.0 / 240.0;
        h.init(Rotation::IDENTITY, Vector::ZERO, Vector::ZERO, Vector::ZERO);
        for _ in 0..20 {
            h.reaction(dt, Rotation::IDENTITY, Vector::ZERO, Vector::ZERO, Vector::ZERO, 9.81);
        }
        let (imp, _) = h.reaction(dt, Rotation::IDENTITY, Vector::ZERO, Vector::ZERO, Vector::ZERO, 9.81);
        let f = imp.length() / dt;
        let want = 0.065 * 9.81;
        assert!((f - want).abs() < 0.02 * want, "|F| = {f:.4} N, want {want:.4} N");
        // the load sits at 24° out of the rolling plane: the part of the
        // reaction that turns into lateral thrust is sin 24° of the weight
        let u = h.dir_local();
        let f_t = imp / dt - u * (imp / dt).dot(u);
        assert!(f_t.length() > 0.9 * want, "tangential part {:.4} N", f_t.length());
        // holding 24° statically needs m·g·d = 8.1 mN·m; the motor has 19 mN·m
        // at stall, so the ceiling must not bind once the slew is over
        let sat_before = h.sat_steps;
        for _ in 0..20 {
            h.reaction(dt, Rotation::IDENTITY, Vector::ZERO, Vector::ZERO, Vector::ZERO, 9.81);
        }
        assert_eq!(
            h.sat_steps, sat_before,
            "the motor should hold 24° at rest (tau_need {:.2} vs {:.2} mN·m)",
            h.tau_need * 1000.0,
            h.tau_avail * 1000.0
        );
        assert!(
            h.tau_need < h.tau_avail,
            "need {:.2} mN·m vs avail {:.2} mN·m",
            h.tau_need * 1000.0,
            h.tau_avail * 1000.0
        );
    }
}
