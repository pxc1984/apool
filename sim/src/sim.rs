//! Minimal rapier3d model of the apool ball: hollow sphere + internal load.
//!
//! World frame: +Y up, ball rolls along +X, spin about -Z (omega_z = -v/R),
//! lateral (sideways) direction is Z; `lat` is the ball's +Z displacement.
//!
//! Two drives are modelled, both with a real force/torque ceiling:
//!
//! * `slider` — the it10 prismatic joint: a 60 g carriage on a rail fixed in the
//!   shell. Kept for the `oneaxis` comparison, because that is the mechanism the
//!   earlier iterations measured. It is a **historical idealization**: 60 g and
//!   ±24 mm, driven by a velocity servo with a 1.2 N ceiling, which is neither
//!   the CAD carriage (62.844 g, ±12.05 mm) nor its rack. `radial = true`
//!   switches the same joint to the real article (`radial.rs`).
//! * `hinge` — the accepted design (`docs/decision.md` §1e): one 65 g load on a
//!   2-DOF hinge, azimuth + elevation, driven by an N20 with a torque-speed line
//!   and a slew ceiling. See `hinge.rs`.
//! * `radial` — `pyr68_radial` as drawn: the carriage mass, stroke and the
//!   rack + return-spring + detent drive from `src/apool/radial.py`, generated
//!   into `radial_params.rs`. See `radial.rs`.
//!
//! The engine is used for what the spike says it is good at — rolling, cloth
//! friction, geometry — and not for the strike: the ball-ball impact is computed
//! analytically (`impact.rs`) and injected as initial velocities. Rolling
//! resistance is applied as a torque `μ_r·N·R` every step, because rapier has
//! none at all and `angular_damping` is the wrong law (it is proportional to ω,
//! not constant).

use crate::hinge::{Hinge, M_LOAD_HINGE};
use crate::impact::{self, Ball};
use crate::radial;

use rapier3d::prelude::*;

pub const R: f32 = 0.034; // ball radius (D68 mm)
pub const M_BALL: f32 = 0.281; // shell mass, kg
/// I = c·m·R² with c = `mass.inertia_ratio()` = 0.44693 (`src/apool/mass.py`).
/// it10 used 1.318e-4 (c = 0.4057), which was 9 % below the model; the sim now
/// takes the model's number so the analytic formulas and the engine agree.
pub const I_BALL: f32 = 1.4518e-4; // kg m^2
pub const M_SLIDER: f32 = 0.060; // internal carriage of the old rail, kg
/// `pyr68_radial` as drawn (generated from the python model). The body that
/// slides is the model's *moving mass* — load 62.844 g plus rack, magnet and
/// reflected pinion inertia = 66.951 g — so the drive accelerates it exactly as
/// `radial.stroke_time_s` does. The shell carries the rest, `281 − 66.951` g, so
/// the pair still weighs the article's 281.000 g; inertia stays the tube's own.
pub const M_CARRIAGE_RADIAL: f32 = radial::MOVING_KG;
pub const M_SHELL_RADIAL: f32 = radial::BALL_M_KG - M_CARRIAGE_RADIAL;
pub const I_SHELL_RADIAL: f32 = radial::BALL_I_KGM2;
/// The steel load alone: what strikes the target face (`cue_impact_ball`).
pub const M_LOAD_RADIAL: f32 = radial::LOAD_KG;
pub const D_RADIAL: f32 = radial::STROKE_M;
pub const MU: f32 = 0.20; // cloth friction
pub const MU_R: f32 = 0.01; // rolling resistance, Ø68 on cloth
pub const MU_BB: f32 = 0.05; // ball-ball friction (throw)
pub const GRAV: f32 = 9.81;
pub const D_MAX: f32 = 0.024; // max carriage travel from centre
pub const SLIDER_R: f32 = 0.006;
/// Arm and load of the accepted 2-DOF hinge (`mass.max_offset_mm`,
/// `mass.load_mass_g`).
pub const D_HINGE: f32 = 0.01269;
pub const M_LOAD: f32 = M_LOAD_HINGE;
/// Elevation travel of the hinge, `mass.elevation_limit_deg` (the mechanical
/// limit is 28.45°; 24° is the design point with 0.715 mm clearance).
pub const ELEV_MAX_DEG: f32 = 24.0;

/// c = I / (m R^2)
pub fn c_ratio() -> f32 {
    I_BALL / (M_BALL * R * R)
}

/// Agreed analytic lateral acceleration: a = m_s g d / (1.4 m R)
/// where 1.4 == 1 + c, c taken from the given I.
pub fn a_analytic(ms: f32, d: f32) -> f32 {
    ms * GRAV * d / ((1.0 + c_ratio()) * M_BALL * R)
}

/// Same, but the load is folded into the body (m_tot, I_tot = I + m_s d^2).
/// This is the right formula for the hinge, where the load is rigidly attached
/// and therefore adds mass; the rail did not, because the carriage was free
/// along the rail.
pub fn a_analytic_total(ms: f32, d: f32) -> f32 {
    let m_tot = M_BALL + ms;
    let i_tot = I_BALL + ms * d * d;
    let c_t = i_tot / (m_tot * R * R);
    ms * GRAV * d / ((1.0 + c_t) * m_tot * R)
}

/// Linear actuator: proportional velocity servo with a hard force limit.
#[derive(Clone, Copy, Debug)]
pub struct Act {
    pub vmax: f32, // m/s, carriage speed ceiling
    pub prop: f32, // m, proportional band
    pub fmax: f32, // N, force ceiling (the real limit)
    pub damp: f32, // motor damping coefficient, N s/m
}

impl Default for Act {
    fn default() -> Self {
        // 60 g carriage, 1.2 N: 20 m/s^2, 48 mm stroke in ~70 ms, peak 0.7 m/s.
        Act { vmax: 0.7, prop: 0.002, fmax: 1.2, damp: 40.0 }
    }
}

#[derive(Clone, Copy, Debug, Default)]
pub struct BallState {
    pub pos: Vector,
    pub vel: Vector,
    pub om: Vector,
    pub rot: Rotation,
    pub off: f32,     // load offset along the steering direction (signed, m)
    pub lat: f32,     // +Z displacement from the start point, m
    pub axis: Vector, // steering direction in world space
}

#[derive(Clone, Copy, Debug)]
pub struct SimCfg {
    pub dt: f32,
    pub solver_iters: usize,
    pub restitution: f32,
    pub slider: bool,
    /// `pyr68_radial`: the CAD carriage (mass, ±12.05 mm) on a real rack +
    /// return spring + detent. Implies `slider`.
    pub radial: bool,
    /// Bus voltage of the drive, V. 3.7 = charged 1S, 3.0 = the sag scenario.
    pub v_bus: f32,
    /// Accepted design: 65 g load on a 2-DOF hinge instead of the rail.
    pub hinge: bool,
    /// Elevation travel of the hinge, degrees. 90° = the whole sphere, i.e. the
    /// idealization the real machine does not have.
    pub hinge_elev_deg: f32,
    /// Azimuth of the load in the ball frame at the strike, degrees. Rolling
    /// carries it, so this is the orientation ψ₀ the sweep varies.
    pub hinge_phi_deg: f32,
    pub joint_axis: Vector, // in the ball's local frame (rail only)
    /// Arbitrary roll/yaw the shell happens to have at the strike, as a scaled
    /// axis-angle.
    pub init_rot_axis: Vector,
    /// Idealized two-axis drive: the rail is re-projected onto world +Z every
    /// step. Kept only as the upper bound the old report compared against.
    pub world_lateral: bool,
    /// Rolling resistance coefficient (0 disables it, which is what rapier does
    /// by itself).
    pub mu_r: f32,
    /// Contact softness, Hz. rapier's default is 30 Hz, which lets the ball sink
    /// 0.575 mm into the cloth at dt = 1/240; 2000 Hz brings that to 0.090 mm.
    pub contact_hz: f32,
    /// `FrictionModel::Coulomb` (one constraint per contact point) instead of
    /// the default `Simplified` (one per manifold + a twist constraint).
    pub friction_coulomb: bool,
}

impl Default for SimCfg {
    fn default() -> Self {
        SimCfg {
            dt: 1.0 / 240.0,
            solver_iters: 16,
            restitution: 0.0,
            slider: true,
            radial: false,
            v_bus: radial::V_NOM,
            hinge: false,
            hinge_elev_deg: ELEV_MAX_DEG,
            hinge_phi_deg: 0.0,
            joint_axis: Vector::Z,
            init_rot_axis: Vector::ZERO,
            world_lateral: false,
            mu_r: MU_R,
            contact_hz: 2000.0,
            friction_coulomb: true,
        }
    }
}

pub struct Sim {
    pub world: PhysicsWorld,
    pub cue: RigidBodyHandle,
    pub slider: Option<RigidBodyHandle>,
    pub joint: Option<ImpulseJointHandle>,
    pub hinge: Option<Hinge>,
    /// Plain balls that also get rolling resistance (the target).
    pub extras: Vec<RigidBodyHandle>,
    pub dt: f32,
    pub act: Act,
    pub cmd: f32,
    pub t: f32,
    pub x0: f32,
    pub z0: f32,
    pub max_track_err: f32,
    pub cmd_hold: u32,
    /// Carriage axis in the ball's own frame. It is fixed in the shell, so the
    /// world direction is rotation * axis_local and turns as the ball rolls.
    pub joint_axis_local: Vector,
    /// Keep the joint axis on world +Z every step (idealized two-axis drive).
    pub world_lateral: bool,
    pub mu_r: f32,
    /// `pyr68_radial` drive on the same prismatic joint (`radial.rs`).
    pub radial: bool,
    pub v_bus: f32,
    /// Mass and inertia of the shell body alone (the load is a second body).
    pub cue_mass: f32,
    pub cue_inertia: f32,
}

const G_GROUND: Group = Group::GROUP_1;
const G_BALL: Group = Group::GROUP_2;
const G_GHOST: Group = Group::GROUP_3;
const G_TGT: Group = Group::GROUP_4;

fn ground_groups() -> InteractionGroups {
    InteractionGroups::new(G_GROUND, G_GROUND | G_BALL | G_TGT, InteractionTestMode::And)
}
fn ball_groups() -> InteractionGroups {
    InteractionGroups::new(G_BALL, G_GROUND | G_BALL | G_TGT, InteractionTestMode::And)
}
fn target_groups() -> InteractionGroups {
    InteractionGroups::new(G_TGT, G_GROUND | G_BALL, InteractionTestMode::And)
}
/// After the analytic strike the pair must not be solved again by the engine.
fn target_groups_after() -> InteractionGroups {
    InteractionGroups::new(G_TGT, G_GROUND, InteractionTestMode::And)
}
fn ghost_groups() -> InteractionGroups {
    InteractionGroups::new(G_GHOST, Group::empty(), InteractionTestMode::And)
}

/// Insert a plain ball (no load) and return its handles. `interact` = false
/// makes it invisible to the cue, which is what the analytic strike needs.
pub fn insert_plain_ball(
    world: &mut PhysicsWorld,
    pos: Vector,
    restitution: f32,
    interact: bool,
) -> (RigidBodyHandle, ColliderHandle) {
    let mp = MassProperties::new(Vector::ZERO, M_BALL, Vector::splat(I_BALL));
    let groups = if interact { target_groups() } else { target_groups_after() };
    world.insert(
        RigidBodyBuilder::dynamic()
            .translation(pos)
            .ccd_enabled(true)
            .can_sleep(false)
            .linear_damping(0.0)
            .angular_damping(0.0),
        ColliderBuilder::ball(R)
            .mass_properties(mp)
            .friction(MU)
            .restitution(restitution)
            .collision_groups(groups),
    )
}

/// Rolling resistance on one body: torque `μ_r·N·R` with `N = m·g` on the
/// cloth, against the rolling component of ω (the horizontal part). The vertical spin is left alone — that
/// is spin friction, a different (much smaller) coefficient, and mixing the two
/// would be a lie dressed as a model.
fn roll_resist(rb: &mut RigidBody, n_load: f32, mu_r: f32, dt: f32) {
    if mu_r <= 0.0 {
        return;
    }
    let om = rb.angvel();
    let om_h = Vector::new(om.x, 0.0, om.z);
    let s = om_h.length();
    if s < 1e-6 {
        return;
    }
    let tau = mu_r * n_load * GRAV * R;
    rb.apply_torque_impulse(-om_h / s * (tau * dt), true);
}

impl Sim {
    pub fn new(x0: f32, z0: f32, cfg: SimCfg) -> Sim {
        let mut world = PhysicsWorld::new();
        world.gravity = Vector::new(0.0, -GRAV, 0.0);
        world.integration_parameters.dt = cfg.dt;
        world.integration_parameters.num_solver_iterations = cfg.solver_iters;
        world.integration_parameters.contact_softness =
            SpringCoefficients::new(cfg.contact_hz, 10.0);
        world.integration_parameters.static_contact_softness =
            SpringCoefficients::new(cfg.contact_hz, 10.0);
        world.integration_parameters.friction_model = if cfg.friction_coulomb {
            FrictionModel::Coulomb
        } else {
            FrictionModel::Simplified
        };

        let act = Act::default();

        // Cloth: one big fixed slab, top surface at y = 0.
        world.insert(
            RigidBodyBuilder::fixed().translation(Vector::new(1.5, -0.05, 0.0)),
            ColliderBuilder::cuboid(6.0, 0.05, 6.0)
                .friction(MU)
                .restitution(0.0)
                .collision_groups(ground_groups()),
        );

        let (cue_mass, cue_inertia) = if cfg.radial {
            (M_SHELL_RADIAL, I_SHELL_RADIAL)
        } else {
            (M_BALL, I_BALL)
        };
        let mp = MassProperties::new(Vector::ZERO, cue_mass, Vector::splat(cue_inertia));
        let (cue, _) = world.insert(
            RigidBodyBuilder::dynamic()
                .translation(Vector::new(x0, R, z0))
                .rotation(cfg.init_rot_axis)
                .ccd_enabled(true)
                .can_sleep(false)
                .linear_damping(0.0)
                .angular_damping(0.0),
            ColliderBuilder::ball(R)
                .mass_properties(mp)
                .friction(MU)
                .restitution(cfg.restitution)
                .collision_groups(ball_groups()),
        );

        // A world-lateral (two-axis) drive must already point along +Z at the
        // strike, whatever local vector that happens to be for this shell pose.
        let axis_local = if cfg.world_lateral {
            world
                .bodies
                .get(cue)
                .unwrap()
                .rotation()
                .inverse()
                .mul_vec3(Vector::Z)
        } else {
            cfg.joint_axis
        };

        let mut slider = None;
        let mut joint = None;
        if cfg.slider && !cfg.hinge {
            let (sm, si, lim) = if cfg.radial {
                (M_CARRIAGE_RADIAL, radial::LOAD_I_KGM2, D_RADIAL)
            } else {
                (M_SLIDER, 0.4 * M_SLIDER * SLIDER_R * SLIDER_R, D_MAX)
            };
            let smp = MassProperties::new(Vector::ZERO, sm, Vector::splat(si));
            let mut body = RigidBodyBuilder::dynamic()
                .translation(Vector::new(x0, R, z0))
                .can_sleep(false)
                .linear_damping(0.0)
                .angular_damping(0.0);
            // The carriage keeps its weight: the perpendicular component is what
            // the rail transmits to the shell and what steers. Only the
            // *along-rail* component, which `radial.py` omits (horizontal guide),
            // is cancelled in `radial_step`.
            if cfg.radial {
                body = body.gravity_scale(1.0);
            }
            let (sl, _) = world.insert(
                body,
                ColliderBuilder::ball(SLIDER_R)
                    .mass_properties(smp)
                    .friction(0.0)
                    .restitution(0.0)
                    .collision_groups(ghost_groups()),
            );
            let j = world.insert_impulse_joint(
                cue,
                sl,
                PrismaticJointBuilder::new(axis_local)
                    .local_anchor1(Vector::ZERO)
                    .local_anchor2(Vector::ZERO)
                    .limits([-lim, lim])
                    .contacts_enabled(false)
                    .motor_velocity(0.0, act.damp)
                    .motor_max_force(if cfg.radial { 0.0 } else { act.fmax })
                    .build(),
            );
            slider = Some(sl);
            joint = Some(j);
        }

        let mut hinge = None;
        if cfg.hinge {
            // The load starts on the ball's equator at azimuth 0 (along +x, the
            // direction of travel) and elevation 0: the worst case, the motor has
            // to slew it out to ±24° before it steers at all.
            let mut h = Hinge::new(
                D_HINGE,
                M_LOAD,
                cfg.hinge_elev_deg.to_radians(),
                cfg.hinge_phi_deg.to_radians(),
                0.0,
            );
            let rb = world.bodies.get(cue).unwrap();
            h.init(*rb.rotation(), rb.translation(), rb.linvel(), rb.angvel());
            hinge = Some(h);
        }

        Sim {
            world,
            cue,
            slider,
            joint,
            hinge,
            extras: Vec::new(),
            dt: cfg.dt,
            act,
            cmd: 0.0,
            t: 0.0,
            x0,
            z0,
            max_track_err: 0.0,
            cmd_hold: 0,
            joint_axis_local: axis_local,
            world_lateral: cfg.world_lateral,
            mu_r: cfg.mu_r,
            radial: cfg.radial,
            v_bus: cfg.v_bus,
            cue_mass,
            cue_inertia,
        }
    }

    /// Add a plain target ball that also gets rolling resistance. It does not
    /// collide with the cue: the strike is analytic.
    pub fn add_target(&mut self, pos: Vector, e: f32) -> (RigidBodyHandle, ColliderHandle) {
        let (h, c) = insert_plain_ball(&mut self.world, pos, e, false);
        self.extras.push(h);
        (h, c)
    }

    /// Instant strike: pure rolling at v along +X (omega_z = -v/R).
    /// The carriage is part of the rolling assembly, so it gets the same linear
    /// and angular velocity — otherwise the joint's first solve is an inelastic
    /// capture and the assembly loses m_s/(m+m_s) of its speed.
    pub fn set_strike(&mut self, v: f32) {
        let om = Vector::new(0.0, 0.0, -v / R);
        let rb = self.world.bodies.get_mut(self.cue).unwrap();
        rb.set_linvel(Vector::new(v, 0.0, 0.0), true);
        rb.set_angvel(om, true);
        if let Some(h) = self.slider {
            let rs = self.world.bodies.get_mut(h).unwrap();
            rs.set_linvel(Vector::new(v, 0.0, 0.0), true);
            rs.set_angvel(om, true);
        }
        if let Some(h) = self.hinge.as_mut() {
            let rb = self.world.bodies.get(self.cue).unwrap();
            h.init(*rb.rotation(), rb.translation(), rb.linvel(), rb.angvel());
        }
    }

    /// Add a small sideways velocity (and the matching lateral roll) — a passive
    /// probe of the contact model, no drive involved.
    pub fn set_lateral_kick(&mut self, vz: f32) {
        let rb = self.world.bodies.get_mut(self.cue).unwrap();
        let v = rb.linvel();
        let om = rb.angvel();
        rb.set_linvel(Vector::new(v.x, 0.0, vz), true);
        // a ball translating sideways while rolling about z slides; let the cloth
        // resolve it, do not fake the roll
        rb.set_angvel(om, true);
    }

    pub fn step(&mut self) {
        // 2-DOF hinge: the drive's reaction on the shell, torque-limited.
        if let Some(h) = self.hinge.as_mut() {
            let rb = self.world.bodies.get(self.cue).unwrap();
            let (rot, pos, vel, om) = (*rb.rotation(), rb.translation(), rb.linvel(), rb.angvel());
            let (imp, p) = h.reaction(self.dt, rot, pos, vel, om, GRAV);
            let rb = self.world.bodies.get_mut(self.cue).unwrap();
            rb.apply_impulse_at_point(imp, p, true);
        }
        if self.radial && self.joint.is_some() {
            self.radial_step();
        } else if let Some(jh) = self.joint {
            if self.world_lateral {
                // Re-project the rail onto world +Z every step. The bodies'
                // relative rotation is locked by the joint, so both local axes
                // get the same inverse rotation applied to +Z.
                let r1 = *self.world.bodies.get(self.cue).unwrap().rotation();
                let a1 = r1.inverse().mul_vec3(Vector::Z);
                self.joint_axis_local = a1;
                let j = self.world.impulse_joints.get_mut(jh, true).unwrap();
                j.data.set_local_axis1(a1);
                j.data.set_local_axis2(a1);
            }
            let off = self.state().off;
            let err = self.cmd - off;
            let v_des = (err / self.act.prop).clamp(-self.act.vmax, self.act.vmax);
            let j = self.world.impulse_joints.get_mut(jh, true).unwrap();
            j.data.set_motor_velocity(JointAxis::LinX, v_des, self.act.damp);
            j.data.set_motor_max_force(JointAxis::LinX, self.act.fmax);
        }

        // Rolling resistance: rapier has none.
        let n_cue = if self.hinge.is_some() {
            M_BALL + M_LOAD
        } else if self.radial {
            self.cue_mass + M_CARRIAGE_RADIAL
        } else if self.slider.is_some() {
            M_BALL + M_SLIDER
        } else {
            M_BALL
        };
        {
            let rb = self.world.bodies.get_mut(self.cue).unwrap();
            roll_resist(rb, n_cue, self.mu_r, self.dt);
        }
        let extras = self.extras.clone();
        for h in extras {
            if let Some(rb) = self.world.bodies.get_mut(h) {
                roll_resist(rb, M_BALL, self.mu_r, self.dt);
            }
        }

        self.world.step();
        self.t += self.dt;
        if self.cmd_hold >= 3 {
            let s = self.state();
            let e = (s.off - self.cmd).abs();
            if e > self.max_track_err {
                self.max_track_err = e;
            }
        }
        self.cmd_hold += 1;
    }

    /// One step of the `pyr68_radial` drive: every force of `radial.py` is
    /// applied to the carriage body along the rail (the joint's own motor is
    /// off, the hard stop is the joint limit). The reaction reaches the shell
    /// through the joint, which is the whole point of the mechanism.
    fn radial_step(&mut self) {
        let (Some(sh), Some(jh)) = (self.slider, self.joint) else {
            return;
        };
        // The joint motor must not fight the rack: keep it at zero force.
        {
            let j = self.world.impulse_joints.get_mut(jh, true).unwrap();
            j.data.set_motor_max_force(JointAxis::LinX, 0.0);
        }
        let (rot, pos, vel) = {
            let rb = self.world.bodies.get(self.cue).unwrap();
            (*rb.rotation(), rb.translation(), rb.linvel())
        };
        let axis = rot.mul_vec3(self.joint_axis_local);
        let (spos, svel) = {
            let rs = self.world.bodies.get(sh).unwrap();
            (rs.translation(), rs.linvel())
        };
        let off = (spos - pos).dot(axis);
        let v_rel = (svel - vel).dot(axis);
        // `radial.py` is a horizontal-guide 1-DOF equation: no gravity along the
        // rail. Cancel that component only; the perpendicular one stays and is
        // the mechanism's steering torque (via the assembly's displaced COM).
        let f_grav_along = M_CARRIAGE_RADIAL * GRAV * axis.y;
        let f = radial::carriage_force(self.cmd, off, v_rel, self.v_bus) + f_grav_along;
        let rs = self.world.bodies.get_mut(sh).unwrap();
        rs.apply_impulse(axis * (f * self.dt), true);
    }

    pub fn set_cmd(&mut self, c: f32) {
        if (c - self.cmd).abs() > 1e-9 {
            self.cmd = c;
            self.cmd_hold = 0;
        }
        if let Some(h) = self.hinge.as_mut() {
            h.set_off_cmd(c);
        }
    }

    pub fn state(&self) -> BallState {
        let rb = self.world.bodies.get(self.cue).unwrap();
        let rot = *rb.rotation();
        let pos = rb.translation();
        let (axis, off) = if let Some(h) = self.hinge.as_ref() {
            // Single source of truth for the projection: `Hinge::off_world`.
            let u = rot.mul_vec3(h.dir_local());
            (u, h.off_world(rot))
        } else {
            let axis = rot.mul_vec3(self.joint_axis_local);
            let off = match self.slider {
                Some(h) => {
                    let rs = self.world.bodies.get(h).unwrap();
                    (rs.translation() - pos).dot(axis)
                }
                None => 0.0,
            };
            (axis, off)
        };
        BallState {
            pos,
            vel: rb.linvel(),
            om: rb.angvel(),
            rot,
            off,
            lat: pos.z - self.z0,
            axis,
        }
    }

    pub fn travel(&self) -> f32 {
        self.state().pos.x - self.x0
    }

    /// Contact-point slip velocity (bottom of the sphere), m/s.
    pub fn slip(&self) -> Vector {
        let s = self.state();
        let rc = Vector::new(0.0, -R, 0.0);
        s.vel + s.om.cross(rc)
    }

    /// Mass and inertia of the cue as the strike sees it: shell plus the load,
    /// rigid over the ~0.1 ms of the impact.
    pub fn cue_impact_ball(&self) -> Ball {
        let (m, d, i0) = if self.hinge.is_some() {
            (M_LOAD, D_HINGE, I_BALL)
        } else if self.radial {
            let off = self.state().off.abs();
            (M_CARRIAGE_RADIAL, off.max(1e-4), self.cue_inertia + radial::LOAD_I_KGM2)
        } else if self.slider.is_some() {
            (M_SLIDER, self.state().off.abs().max(1e-4), I_BALL)
        } else {
            (0.0, 0.0, I_BALL)
        };
        Ball::new(self.cue_mass + m, i0 + m * d * d)
    }

    /// Replace the engine's contact response with the analytic impact.
    ///
    /// `f` is the fraction of the step at which the centres are exactly 2R
    /// apart; both bodies' states are interpolated there, so the line of centres
    /// (and therefore the throw) is the contact geometry, not the geometry of
    /// whichever sample happened to be nearest. Velocities are written onto the
    /// bodies at the current step; the pair's collision is off from the start
    /// (`add_target`), so the engine never re-solves the strike with its own
    /// (measured-wrong) tangential model.
    pub fn inject_impact_at(
        &mut self,
        tgt: RigidBodyHandle,
        f: f32,
        e: f32,
        mu: f32,
    ) -> impact::ImpactOut {
        let dt = self.dt * f.clamp(0.0, 1.0);
        let (cpos, cvel, com) = {
            let rb = self.world.bodies.get(self.cue).unwrap();
            (rb.translation(), rb.linvel(), rb.angvel())
        };
        let (tpos, tvel, tom) = {
            let rb = self.world.bodies.get(tgt).unwrap();
            (rb.translation(), rb.linvel(), rb.angvel())
        };
        let cpos = cpos + cvel * dt;
        let tpos = tpos + tvel * dt;
        let n = Vector::new(tpos.x - cpos.x, 0.0, tpos.z - cpos.z);
        let n = if n.length() > 1e-9 { n.normalize() } else { Vector::X };
        let out = impact::ball_ball(
            self.cue_impact_ball(),
            cvel,
            com.y,
            Ball::new(M_BALL, I_BALL),
            tvel,
            tom.y,
            n,
            R,
            e,
            mu,
        );
        {
            let rb = self.world.bodies.get_mut(self.cue).unwrap();
            rb.set_linvel(out.v_cue, true);
            rb.set_angvel(Vector::new(com.x, out.om_cue, com.z), true);
        }
        {
            let rb = self.world.bodies.get_mut(tgt).unwrap();
            rb.set_linvel(out.v_tgt, true);
            rb.set_angvel(Vector::new(tom.x, out.om_tgt, tom.z), true);
        }
        out
    }

    /// Same, at the current sample (no interpolation into the step).
    pub fn inject_impact(&mut self, tgt: RigidBodyHandle, e: f32, mu: f32) -> impact::ImpactOut {
        self.inject_impact_at(tgt, 0.0, e, mu)
    }
}

/// Carriage offset command as a function of distance travelled.
#[derive(Clone, Copy, Debug)]
pub enum Ctrl {
    Zero,
    /// constant offset
    Hold { d: f32 },
    /// step to d at x_on, step back to 0 at x_off
    Pulse { x_on: f32, x_off: f32, d: f32 },
    /// ramp 0->d over [x_on,x_full], hold to x_off, ramp back to 0 over [x_off, 2*x_off-x_full]
    PulseRamp { x_on: f32, x_full: f32, x_off: f32, d: f32 },
    /// ramp 0->d over [x_on,x_end] and stay there
    Ramp { x_on: f32, x_end: f32, d: f32 },
}

impl Ctrl {
    pub fn at(&self, travel: f32) -> f32 {
        match *self {
            Ctrl::Zero => 0.0,
            Ctrl::Hold { d } => d,
            Ctrl::Pulse { x_on, x_off, d } => {
                if travel >= x_on && travel < x_off {
                    d
                } else {
                    0.0
                }
            }
            Ctrl::PulseRamp { x_on, x_full, x_off, d } => {
                if travel < x_on {
                    0.0
                } else if travel < x_full {
                    d * (travel - x_on) / (x_full - x_on).max(1e-6)
                } else if travel < x_off {
                    d
                } else {
                    let k = (travel - x_off) / (x_off - x_full).max(1e-6);
                    if k >= 1.0 {
                        0.0
                    } else {
                        d * (1.0 - k)
                    }
                }
            }
            Ctrl::Ramp { x_on, x_end, d } => {
                if travel < x_on {
                    0.0
                } else {
                    d * ((travel - x_on) / (x_end - x_on).max(1e-6)).min(1.0)
                }
            }
        }
    }
}

#[derive(Clone, Copy, Debug)]
pub struct Rec {
    pub t: f32,
    pub x: f32,
    pub lat: f32,
    pub v: f32,
    pub spd: f32,
    pub om_z: f32,
    pub slip_long: f32,
    pub slip_lat: f32,
    pub off: f32,
    pub axis_z: f32,
}

pub struct Trace {
    pub recs: Vec<Rec>,
    pub max_track_err: f32,
    pub max_lat: f32,
    pub end_t: f32,
}

impl Trace {
    /// Linear interpolation of lateral displacement at a given travel distance.
    pub fn lat_at(&self, x: f32) -> Option<f32> {
        if self.recs.is_empty() {
            return None;
        }
        if x < self.recs[0].x {
            return None;
        }
        for w in self.recs.windows(2) {
            let (a, b) = (w[0], w[1]);
            if x >= a.x && x <= b.x {
                if (b.x - a.x).abs() < 1e-9 {
                    return Some(b.lat);
                }
                let f = (x - a.x) / (b.x - a.x);
                return Some(a.lat + f * (b.lat - a.lat));
            }
        }
        self.recs.last().map(|r| r.lat)
    }

    pub fn rec_at(&self, x: f32) -> Option<Rec> {
        self.recs.iter().find(|r| r.x >= x).copied().or_else(|| self.recs.last().copied())
    }
}

/// Run the cue ball with a controller until it travels `x_stop` metres.
pub fn run_to(sim: &mut Sim, ctrl: Ctrl, x_stop: f32, max_t: f32, sample_every: u32) -> Trace {
    let mut recs = Vec::new();
    let mut max_lat: f32 = 0.0;
    let mut k = 0u32;
    loop {
        sim.set_cmd(ctrl.at(sim.travel()));
        sim.step();
        k += 1;
        let s = sim.state();
        let sl = sim.slip();
        if s.lat.abs() > max_lat {
            max_lat = s.lat.abs();
        }
        if k % sample_every == 0 {
            recs.push(Rec {
                t: sim.t,
                x: sim.travel(),
                lat: s.lat,
                v: s.vel.x,
                spd: s.vel.length(),
                om_z: s.om.z,
                slip_long: sl.x,
                slip_lat: sl.z,
                off: s.off,
                axis_z: s.axis.z,
            });
        }
        if sim.travel() >= x_stop || sim.t >= max_t {
            let sl = sim.slip();
            recs.push(Rec {
                t: sim.t,
                x: sim.travel(),
                lat: s.lat,
                v: s.vel.x,
                spd: s.vel.length(),
                om_z: s.om.z,
                slip_long: sl.x,
                slip_lat: sl.z,
                off: s.off,
                axis_z: s.axis.z,
            });
            break;
        }
    }
    Trace { recs, max_track_err: sim.max_track_err, max_lat, end_t: sim.t }
}
