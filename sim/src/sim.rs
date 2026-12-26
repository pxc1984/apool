//! Minimal rapier3d model of the apool ball: hollow sphere + internal carriage
//! on a prismatic joint along an axis fixed in the ball frame.
//!
//! World frame: +Y up, ball rolls along +X, spin about -Z (omega_z = -v/R),
//! lateral (sideways) direction is Z; `lat` is the ball's +Z displacement.
//!
//! The joint axis is fixed in the ball's local frame, i.e. the tube turns with
//! the shell — nothing re-projects the offset into the world frame, so this is
//! the "frame turns with the ball" effect and the sim gets it for free.

use rapier3d::prelude::*;

pub const R: f32 = 0.034; // ball radius (D68 mm)
pub const M_BALL: f32 = 0.281; // shell mass, kg
pub const I_BALL: f32 = 1.318e-4; // kg m^2 (given; c = I/(mR^2) = 0.4057)
pub const M_SLIDER: f32 = 0.060; // internal carriage, kg
pub const MU: f32 = 0.20; // cloth friction
pub const GRAV: f32 = 9.81;
pub const D_MAX: f32 = 0.024; // max carriage travel from centre
pub const SLIDER_R: f32 = 0.006;

/// c = I / (m R^2)
pub fn c_ratio() -> f32 {
    I_BALL / (M_BALL * R * R)
}

/// Agreed analytic lateral acceleration: a = m_s g d / (1.4 m R)
/// where 1.4 == 1 + c, c taken from the given I.
pub fn a_analytic(ms: f32, d: f32) -> f32 {
    ms * GRAV * d / ((1.0 + c_ratio()) * M_BALL * R)
}

/// Same, but the carriage is folded into the body (m_tot, I_tot = I + m_s d^2).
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
    pub off: f32,     // carriage position along the joint axis (signed, m)
    pub lat: f32,     // +Z displacement from the start point, m
    pub axis: Vector, // joint axis in world space
}

#[derive(Clone, Copy, Debug)]
pub struct SimCfg {
    pub dt: f32,
    pub solver_iters: usize,
    pub restitution: f32,
    pub slider: bool,
    pub joint_axis: Vector, // in the ball's local frame
    /// Arbitrary roll/yaw the shell happens to have at the strike, as a scaled
    /// axis-angle. A ball is spherically symmetric, so with a world-fixed
    /// (two-axis) drive this must be unobservable; with a body-fixed rail it
    /// is the rail's azimuth that matters, not the shell's phase.
    pub init_rot_axis: Vector,
    /// Idealized two-axis drive: the joint axis is re-projected onto world +Z
    /// at every step, whatever the shell is doing. One motor on one rail cannot
    /// do this; it is the upper bound two orthogonal drives would reach.
    pub world_lateral: bool,
}

impl Default for SimCfg {
    fn default() -> Self {
        SimCfg {
            dt: 1.0 / 240.0,
            solver_iters: 8,
            restitution: 0.0,
            slider: true,
            joint_axis: Vector::Z,
            init_rot_axis: Vector::ZERO,
            world_lateral: false,
        }
    }
}

pub struct Sim {
    pub world: PhysicsWorld,
    pub cue: RigidBodyHandle,
    pub slider: Option<RigidBodyHandle>,
    pub joint: Option<ImpulseJointHandle>,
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
}

const G_GROUND: Group = Group::GROUP_1;
const G_BALL: Group = Group::GROUP_2;
const G_GHOST: Group = Group::GROUP_3;

fn ground_groups() -> InteractionGroups {
    InteractionGroups::new(G_GROUND, G_GROUND | G_BALL, InteractionTestMode::And)
}
fn ball_groups() -> InteractionGroups {
    InteractionGroups::new(G_BALL, G_GROUND | G_BALL, InteractionTestMode::And)
}
fn ghost_groups() -> InteractionGroups {
    InteractionGroups::new(G_GHOST, Group::empty(), InteractionTestMode::And)
}

/// Insert a plain ball (no carriage) and return its handle.
pub fn insert_plain_ball(world: &mut PhysicsWorld, pos: Vector, restitution: f32) -> RigidBodyHandle {
    let mp = MassProperties::new(Vector::ZERO, M_BALL, Vector::splat(I_BALL));
    let (h, _) = world.insert(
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
            .collision_groups(ball_groups()),
    );
    h
}

impl Sim {
    pub fn new(x0: f32, z0: f32, cfg: SimCfg) -> Sim {
        let mut world = PhysicsWorld::new();
        world.gravity = Vector::new(0.0, -GRAV, 0.0);
        world.integration_parameters.dt = cfg.dt;
        world.integration_parameters.num_solver_iterations = cfg.solver_iters;

        let act = Act::default();

        // Cloth: one big fixed slab, top surface at y = 0.
        world.insert(
            RigidBodyBuilder::fixed().translation(Vector::new(1.5, -0.05, 0.0)),
            ColliderBuilder::cuboid(6.0, 0.05, 6.0)
                .friction(MU)
                .restitution(0.0)
                .collision_groups(ground_groups()),
        );

        let mp = MassProperties::new(Vector::ZERO, M_BALL, Vector::splat(I_BALL));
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
        if cfg.slider {
            let smp = MassProperties::new(
                Vector::ZERO,
                M_SLIDER,
                Vector::splat(0.4 * M_SLIDER * SLIDER_R * SLIDER_R),
            );
            let (sl, _) = world.insert(
                RigidBodyBuilder::dynamic()
                    .translation(Vector::new(x0, R, z0))
                    .can_sleep(false)
                    .linear_damping(0.0)
                    .angular_damping(0.0),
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
                    .limits([-D_MAX, D_MAX])
                    .contacts_enabled(false)
                    .motor_velocity(0.0, act.damp)
                    .motor_max_force(act.fmax)
                    .build(),
            );
            slider = Some(sl);
            joint = Some(j);
        }

        Sim {
            world,
            cue,
            slider,
            joint,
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
        }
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
    }

    pub fn step(&mut self) {
        if let Some(jh) = self.joint {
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

    pub fn set_cmd(&mut self, c: f32) {
        if (c - self.cmd).abs() > 1e-9 {
            self.cmd = c;
            self.cmd_hold = 0;
        }
    }

    pub fn state(&self) -> BallState {
        let rb = self.world.bodies.get(self.cue).unwrap();
        let rot = *rb.rotation();
        let pos = rb.translation();
        let axis = rot.mul_vec3(self.joint_axis_local);
        let off = match self.slider {
            Some(h) => {
                let rs = self.world.bodies.get(h).unwrap();
                (rs.translation() - pos).dot(axis)
            }
            None => 0.0,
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
