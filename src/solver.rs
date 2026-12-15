use bevy::{ecs::schedule::ScheduleLabel, prelude::*};
use serde::{Deserialize, Serialize};

use crate::{
    DELTA_TIME,
    collision::{CollisionPairs, collide_shapes},
    components::{
        AngVel, BoxCollider, CircleCollider, Collider, Compliance, DistanceJoint, Friction,
        Gravity, Mass, MomentOfInertia, PhysicsPaused, PhysicsStepOnce, Pos, PreSolveAngVel,
        PreSolveVel, PrevPos, Restitution, RigidBody, StaticBody, SubstepCount, SubstepDt, Vel,
    },
    friction::{
        FrictionBodyPos, FrictionBodyVel, contact_velocity, cross_2d, generalized_inverse_mass,
        solve_dynamic_friction, solve_static_friction,
    },
    rotation::{PrevRot, Rot},
};

/// Top-level `FixedUpdate` system sets for `bevy_newton`.
#[derive(SystemSet, Debug, Hash, PartialEq, Eq, Clone)]
pub enum PhysicsSet {
    /// Updates collider AABBs and collects candidate collision pairs once per fixed step.
    Broadphase,
    /// Executes [`PhysicsSubstepSchedule`] `SubstepCount` times with `sub_dt = dt / substeps`.
    Substeps,
    /// Copies `Pos` and `Rot` to Bevy `Transform` and consumes single-step requests.
    SyncTransforms,
}

/// Inner per-substep system sets executed inside [`PhysicsSubstepSchedule`].
#[derive(SystemSet, Debug, Hash, PartialEq, Eq, Clone)]
pub enum SubstepSet {
    Integrate,
    SolvePositions,
    UpdateVelocities,
    SolveVelocities,
}

/// Dedicated Bevy sub-schedule run `N = SubstepCount` times per `FixedUpdate` tick.
#[derive(ScheduleLabel, Clone, Debug, PartialEq, Eq, Hash)]
pub struct PhysicsSubstepSchedule;

/// Resolved contact record stored during `solve_positions` for `solve_velocities` and debug gizmos.
#[derive(Debug, Clone, Copy, PartialEq, Serialize, Deserialize)]
pub struct SolvedContact {
    pub entity_a: Entity,
    pub entity_b: Entity,
    pub point: Vec2,
    pub r_a: Vec2,
    pub r_b: Vec2,
    pub normal: Vec2,
    pub penetration: f32,
    /// Normal positional Lagrange multiplier `λ_n` (in `kg·m`), where `F_n = λ_n / sub_dt²`.
    pub normal_lambda: f32,
    /// Tangential static-friction Lagrange multiplier `λ_t` applied during `solve_positions`.
    pub tangent_lambda: f32,
}

/// Resource holding all active [`SolvedContact`]s from the most recent substep.
#[derive(Resource, Debug, Default, Clone)]
pub struct Contacts(pub Vec<SolvedContact>);

/// Run condition gating `FixedUpdate` physics systems when [`PhysicsPaused`] is active.
pub fn physics_should_run(paused: Res<PhysicsPaused>, step_once: Res<PhysicsStepOnce>) -> bool {
    !paused.0 || step_once.0
}

/// Clears [`PhysicsStepOnce`] at the end of a stepped physics tick so execution re-pauses cleanly.
pub fn consume_step_once(mut step_once: ResMut<PhysicsStepOnce>) {
    if step_once.0 {
        step_once.0 = false;
    }
}

/// Exclusive system that updates [`SubstepDt`] and runs [`PhysicsSubstepSchedule`] `N` times.
pub fn run_substep_schedule(world: &mut World) {
    let dt = world
        .get_resource::<Time<Fixed>>()
        .map(|t| {
            let d = t.delta_secs();
            if d > 0.0 {
                d
            } else {
                t.timestep().as_secs_f32()
            }
        })
        .filter(|&d| d > 0.0)
        .unwrap_or(DELTA_TIME);
    let substeps = world
        .get_resource::<SubstepCount>()
        .copied()
        .unwrap_or_default();
    let n = substeps.count();
    let sub_dt = substeps.sub_dt(dt);

    world.insert_resource(SubstepDt(sub_dt));

    for _ in 0..n {
        world.run_schedule(PhysicsSubstepSchedule);
    }
}

#[inline]
fn effective_inv_mass_inertia(
    static_body: Option<&StaticBody>,
    rb: Option<&RigidBody>,
    mass: Option<&Mass>,
    inertia: Option<&MomentOfInertia>,
    has_rot: bool,
) -> (f32, f32) {
    if static_body.is_some() || matches!(rb, Some(RigidBody::Static)) {
        return (0.0, 0.0);
    }
    let inv_m = mass.map_or(0.0, |m| m.inv());
    if inv_m == 0.0 {
        return (0.0, 0.0);
    }
    let inv_i = if has_rot {
        inertia.map_or(0.0, |i| i.inv())
    } else {
        0.0
    };
    (inv_m, inv_i)
}

/// Substep Step 2a (`SubstepSet::SolvePositions`):
/// Resolves non-penetration constraints across all broadphase pairs using generalized inverse mass
/// `w_i + (r_i × n)² / I_i`, optional XPBD compliance `α̃ = α / sub_dt²`, and Coulomb static friction.
#[allow(clippy::type_complexity)]
pub fn solve_positions(
    sub_dt: Res<SubstepDt>,
    pairs: Res<CollisionPairs>,
    mut contacts: ResMut<Contacts>,
    mut bodies: Query<(
        &mut Pos,
        Option<&PrevPos>,
        Option<&mut Rot>,
        Option<&PrevRot>,
        Option<&Mass>,
        Option<&MomentOfInertia>,
        Option<&Friction>,
        Option<&Compliance>,
        Option<&StaticBody>,
        Option<&RigidBody>,
        Option<&Collider>,
        Option<&CircleCollider>,
        Option<&BoxCollider>,
    )>,
) {
    contacts.0.clear();
    let h = sub_dt.0;
    if h <= 0.0 {
        return;
    }
    let inv_h2 = 1.0 / (h * h);

    for &(entity_a, entity_b) in &pairs.0 {
        if entity_a == entity_b {
            continue;
        }
        let Ok([mut a, mut b]) = bodies.get_many_mut([entity_a, entity_b]) else {
            continue;
        };

        let Some(shape_a) = Collider::resolve(a.10, a.11, a.12) else {
            continue;
        };
        let Some(shape_b) = Collider::resolve(b.10, b.11, b.12) else {
            continue;
        };

        let rot_a_val = a.2.as_deref().copied().unwrap_or(Rot::ZERO);
        let rot_b_val = b.2.as_deref().copied().unwrap_or(Rot::ZERO);

        let (inv_mass_a, inv_inertia_a) =
            effective_inv_mass_inertia(a.8, a.9, a.4, a.5, a.2.is_some());
        let (inv_mass_b, inv_inertia_b) =
            effective_inv_mass_inertia(b.8, b.9, b.4, b.5, b.2.is_some());

        if inv_mass_a + inv_mass_b <= 0.0 {
            continue;
        }

        let Some(manifold) =
            collide_shapes(a.0.0, rot_a_val, shape_a, b.0.0, rot_b_val, shape_b)
        else {
            continue;
        };

        let normal = manifold.normal;
        let alpha = a.7.map_or(0.0, |c| c.0.max(0.0)) + b.7.map_or(0.0, |c| c.0.max(0.0));
        let alpha_tilde = alpha * inv_h2;
        let combined_friction = Friction::combine(
            a.6.copied().unwrap_or_default(),
            b.6.copied().unwrap_or_default(),
        );

        let pt_count = manifold.points.len();
        let mut local_anchors: Vec<(Vec2, Vec2, f32)> = Vec::with_capacity(pt_count);
        for cp in &manifold.points {
            let surface_ra = cp.r_a + normal * (0.5 * cp.penetration);
            let surface_rb = cp.r_b - normal * (0.5 * cp.penetration);
            local_anchors.push((
                rot_a_val.inv().rotate_vec(surface_ra),
                rot_b_val.inv().rotate_vec(surface_rb),
                cp.penetration,
            ));
        }

        let mut f_body_a = FrictionBodyPos {
            pos: a.0.0,
            prev_pos: a.1.map_or(a.0.0, |p| p.0),
            rot: rot_a_val,
            prev_rot: a.3.map_or(rot_a_val, |r| r.0),
            inv_mass: inv_mass_a,
            inv_inertia: inv_inertia_a,
        };
        let mut f_body_b = FrictionBodyPos {
            pos: b.0.0,
            prev_pos: b.1.map_or(b.0.0, |p| p.0),
            rot: rot_b_val,
            prev_rot: b.3.map_or(rot_b_val, |r| r.0),
            inv_mass: inv_mass_b,
            inv_inertia: inv_inertia_b,
        };

        let mut point_normal_lambdas = vec![0.0f32; pt_count];
        let mut point_tangent_lambdas = vec![0.0f32; pt_count];
        let mut total_normal_lambda = 0.0f32;
        let mut total_tangent_lambda = 0.0f32;

        // Coupled normal + static-friction manifold micro-iterations (4 passes on cached local
        // anchors) eliminate off-center friction torque tilt against the supporting surface.
        let micro_passes = if combined_friction.static_coeff > 0.0 || pt_count > 1 {
            4
        } else {
            1
        };

        for _ in 0..micro_passes {
            if pt_count == 2 {
                let (lra0, lrb0, _) = local_anchors[0];
                let (lra1, lrb1, _) = local_anchors[1];
                let ra0 = f_body_a.rot.rotate_vec(lra0);
                let rb0 = f_body_b.rot.rotate_vec(lrb0);
                let ra1 = f_body_a.rot.rotate_vec(lra1);
                let rb1 = f_body_b.rot.rotate_vec(lrb1);

                let d0 = ((f_body_a.pos + ra0) - (f_body_b.pos + rb0)).dot(normal)
                    - alpha_tilde * point_normal_lambdas[0];
                let d1 = ((f_body_a.pos + ra1) - (f_body_b.pos + rb1)).dot(normal)
                    - alpha_tilde * point_normal_lambdas[1];

                let rn_a0 = cross_2d(ra0, normal);
                let rn_b0 = cross_2d(rb0, normal);
                let rn_a1 = cross_2d(ra1, normal);
                let rn_b1 = cross_2d(rb1, normal);

                let k00 = inv_mass_a
                    + inv_mass_b
                    + inv_inertia_a * rn_a0 * rn_a0
                    + inv_inertia_b * rn_b0 * rn_b0
                    + alpha_tilde;
                let k11 = inv_mass_a
                    + inv_mass_b
                    + inv_inertia_a * rn_a1 * rn_a1
                    + inv_inertia_b * rn_b1 * rn_b1
                    + alpha_tilde;
                let k01 = inv_mass_a
                    + inv_mass_b
                    + inv_inertia_a * rn_a0 * rn_a1
                    + inv_inertia_b * rn_b0 * rn_b1;

                // 2x2 simultaneous block solve (Catto / Box2D) for exact left-right symmetry.
                let det = k00 * k11 - k01 * k01;
                let mut dl0 = 0.0f32;
                let mut dl1 = 0.0f32;
                let mut solved_block = false;

                if d0 > 0.0 && d1 > 0.0 && det > 1e-10 {
                    let cand0 = (k11 * d0 - k01 * d1) / det;
                    let cand1 = (k00 * d1 - k01 * d0) / det;
                    if cand0 >= 0.0 && cand1 >= 0.0 {
                        dl0 = cand0;
                        dl1 = cand1;
                        solved_block = true;
                    }
                }
                if !solved_block {
                    if d0 >= d1 && d0 > 0.0 && k00 > 1e-12 {
                        dl0 = d0 / k00;
                    } else if d1 > 0.0 && k11 > 1e-12 {
                        dl1 = d1 / k11;
                    }
                }

                let dl_sum = dl0 + dl1;
                if dl_sum > 0.0 {
                    let imp0 = dl0 * normal;
                    let imp1 = dl1 * normal;
                    let imp_total = imp0 + imp1;

                    f_body_a.pos -= inv_mass_a * imp_total;
                    f_body_b.pos += inv_mass_b * imp_total;

                    if inv_inertia_a > 0.0 {
                        let dtheta_a =
                            -inv_inertia_a * (cross_2d(ra0, imp0) + cross_2d(ra1, imp1));
                        f_body_a.rot = f_body_a.rot.mul(Rot::from_angle(dtheta_a)).normalize();
                    }
                    if inv_inertia_b > 0.0 {
                        let dtheta_b =
                            inv_inertia_b * (cross_2d(rb0, imp0) + cross_2d(rb1, imp1));
                        f_body_b.rot = f_body_b.rot.mul(Rot::from_angle(dtheta_b)).normalize();
                    }

                    point_normal_lambdas[0] += dl0;
                    point_normal_lambdas[1] += dl1;
                    total_normal_lambda += dl_sum;
                }
            } else if pt_count == 1 {
                let (local_ra, local_rb, _) = local_anchors[0];
                let curr_ra = f_body_a.rot.rotate_vec(local_ra);
                let curr_rb = f_body_b.rot.rotate_vec(local_rb);
                let depth = ((f_body_a.pos + curr_ra) - (f_body_b.pos + curr_rb)).dot(normal)
                    - alpha_tilde * point_normal_lambdas[0];
                if depth > 0.0 {
                    let w_a = generalized_inverse_mass(inv_mass_a, inv_inertia_a, curr_ra, normal);
                    let w_b = generalized_inverse_mass(inv_mass_b, inv_inertia_b, curr_rb, normal);
                    let denom = w_a + w_b + alpha_tilde;
                    if denom > 1e-12 {
                        let dl = depth / denom;
                        let impulse = dl * normal;
                        f_body_a.pos -= inv_mass_a * impulse;
                        f_body_b.pos += inv_mass_b * impulse;
                        if inv_inertia_a > 0.0 {
                            let dtheta_a = -inv_inertia_a * cross_2d(curr_ra, impulse);
                            f_body_a.rot = f_body_a.rot.mul(Rot::from_angle(dtheta_a)).normalize();
                        }
                        if inv_inertia_b > 0.0 {
                            let dtheta_b = inv_inertia_b * cross_2d(curr_rb, impulse);
                            f_body_b.rot = f_body_b.rot.mul(Rot::from_angle(dtheta_b)).normalize();
                        }
                        point_normal_lambdas[0] += dl;
                        total_normal_lambda += dl;
                    }
                }
            }

            // Apply static friction at the normal-load-weighted contact centroid of the manifold
            // so symmetric flat stacks stay perfectly centered (`x_centroid = 0`).
            if combined_friction.static_coeff > 0.0 && total_normal_lambda > 0.0 {
                let remaining_cone = (combined_friction.static_coeff * total_normal_lambda
                    - total_tangent_lambda)
                    .max(0.0);
                if remaining_cone > 0.0 {
                    let mut weighted_lra = Vec2::ZERO;
                    let mut weighted_lrb = Vec2::ZERO;
                    for (idx, &(lra, lrb, _)) in local_anchors.iter().enumerate() {
                        let w = point_normal_lambdas[idx] / total_normal_lambda;
                        weighted_lra += lra * w;
                        weighted_lrb += lrb * w;
                    }
                    let r_a_now = f_body_a.rot.rotate_vec(weighted_lra);
                    let r_b_now = f_body_b.rot.rotate_vec(weighted_lrb);
                    let applied = solve_static_friction(
                        &mut f_body_a,
                        &mut f_body_b,
                        r_a_now,
                        r_b_now,
                        normal,
                        remaining_cone,
                    );
                    if applied > 0.0 {
                        for (idx, ln) in point_normal_lambdas.iter().copied().enumerate() {
                            point_tangent_lambdas[idx] += applied * (ln / total_normal_lambda);
                        }
                        total_tangent_lambda += applied;
                    }
                }
            }
        }

        if total_normal_lambda <= 0.0 {
            continue;
        }

        for (idx, &(local_ra, local_rb, init_depth)) in local_anchors.iter().enumerate() {
            if point_normal_lambdas[idx] <= 0.0 {
                continue;
            }
            let r_a_final = f_body_a.rot.rotate_vec(local_ra);
            let r_b_final = f_body_b.rot.rotate_vec(local_rb);
            let world_pt = 0.5 * ((f_body_a.pos + r_a_final) + (f_body_b.pos + r_b_final));

            contacts.0.push(SolvedContact {
                entity_a,
                entity_b,
                point: world_pt,
                r_a: r_a_final,
                r_b: r_b_final,
                normal,
                penetration: init_depth,
                normal_lambda: point_normal_lambdas[idx],
                tangent_lambda: point_tangent_lambdas[idx],
            });
        }

        a.0.0 = f_body_a.pos;
        b.0.0 = f_body_b.pos;
        if let Some(ref mut rot_a_comp) = a.2 {
            **rot_a_comp = f_body_a.rot;
        }
        if let Some(ref mut rot_b_comp) = b.2 {
            **rot_b_comp = f_body_b.rot;
        }
    }
}

/// Substep Step 2b (`SubstepSet::SolvePositions`):
/// Solves two-body [`DistanceJoint`] constraints with XPBD compliance `α̃ = α / sub_dt²`:
/// `Δλ = (-C - α̃ λ) / (w_eff + α̃)`.
#[allow(clippy::type_complexity)]
pub fn solve_distance_joints(
    sub_dt: Res<SubstepDt>,
    mut joints: Query<(&mut DistanceJoint, Option<&Compliance>)>,
    mut bodies: Query<(
        &mut Pos,
        Option<&mut Rot>,
        Option<&Mass>,
        Option<&MomentOfInertia>,
        Option<&StaticBody>,
        Option<&RigidBody>,
    )>,
) {
    let h = sub_dt.0;
    if h <= 0.0 {
        return;
    }
    let inv_h2 = 1.0 / (h * h);

    for (mut joint, compliance) in &mut joints {
        if joint.entity_a == joint.entity_b {
            continue;
        }
        let Ok([mut a, mut b]) = bodies.get_many_mut([joint.entity_a, joint.entity_b]) else {
            continue;
        };

        let mut rot_a = a.1.as_deref().copied().unwrap_or(Rot::ZERO);
        let mut rot_b = b.1.as_deref().copied().unwrap_or(Rot::ZERO);

        let (inv_mass_a, inv_inertia_a) =
            effective_inv_mass_inertia(a.4, a.5, a.2, a.3, a.1.is_some());
        let (inv_mass_b, inv_inertia_b) =
            effective_inv_mass_inertia(b.4, b.5, b.2, b.3, b.1.is_some());

        if inv_mass_a + inv_mass_b <= 0.0 {
            continue;
        }

        let r_a = rot_a.rotate_vec(joint.local_anchor_a);
        let r_b = rot_b.rotate_vec(joint.local_anchor_b);
        let world_a = a.0.0 + r_a;
        let world_b = b.0.0 + r_b;

        let diff = world_b - world_a;
        let len = diff.length();
        let dir = if len > 1e-8 { diff / len } else { Vec2::Y };

        let c = len - joint.rest_length;
        let alpha = compliance.map_or(0.0, |comp| comp.0.max(0.0));
        let alpha_tilde = alpha * inv_h2;

        let w_a = generalized_inverse_mass(inv_mass_a, inv_inertia_a, r_a, dir);
        let w_b = generalized_inverse_mass(inv_mass_b, inv_inertia_b, r_b, dir);
        let denom = w_a + w_b + alpha_tilde;
        if denom <= 1e-12 {
            continue;
        }

        let delta_lambda = (-c - alpha_tilde * joint.lambda) / denom;
        joint.lambda += delta_lambda;

        // `∇_{p_a} C = -dir`, `∇_{p_b} C = +dir`, so `Δp_a = -w_a Δλ dir` and `Δp_b = +w_b Δλ dir`.
        let impulse = delta_lambda * dir;
        a.0.0 -= inv_mass_a * impulse;
        b.0.0 += inv_mass_b * impulse;

        if inv_inertia_a > 0.0 {
            let dtheta_a = -inv_inertia_a * cross_2d(r_a, impulse);
            rot_a = rot_a.mul(Rot::from_angle(dtheta_a)).normalize();
            if let Some(ref mut rot_comp) = a.1 {
                **rot_comp = rot_a;
            }
        }
        if inv_inertia_b > 0.0 {
            let dtheta_b = inv_inertia_b * cross_2d(r_b, impulse);
            rot_b = rot_b.mul(Rot::from_angle(dtheta_b)).normalize();
            if let Some(ref mut rot_comp) = b.1 {
                **rot_comp = rot_b;
            }
        }
    }
}

/// Substep Step 4 (`SubstepSet::SolveVelocities`):
/// Applies restitution normal velocity reflection (using pre-solve velocities `PreSolveVel` /
/// `PreSolveAngVel`), Coulomb dynamic friction, and optional joint velocity damping.
#[allow(clippy::type_complexity)]
pub fn solve_velocities(
    sub_dt: Res<SubstepDt>,
    gravity: Res<Gravity>,
    contacts: Res<Contacts>,
    joints: Query<&DistanceJoint>,
    mut bodies: Query<(
        Option<&mut Vel>,
        Option<&PreSolveVel>,
        Option<&mut AngVel>,
        Option<&PreSolveAngVel>,
        Option<&Rot>,
        Option<&Mass>,
        Option<&MomentOfInertia>,
        Option<&Restitution>,
        Option<&Friction>,
        Option<&StaticBody>,
        Option<&RigidBody>,
        Option<&Pos>,
    )>,
) {
    let h = sub_dt.0;
    if h <= 0.0 {
        return;
    }

    // Müller et al. 2020 Eq. 30: suppress micro-bounce jitter when impact speed is at the scale
    // of a single substep's gravity step `2 |g| sub_dt` (zero when gravity is disabled!).
    let bounce_threshold = 2.0 * gravity.0.length() * h;

    let mut ci = 0usize;
    while ci < contacts.0.len() {
        let first = contacts.0[ci];
        let second = contacts.0.get(ci + 1).copied().filter(|c2| {
            c2.entity_a == first.entity_a
                && c2.entity_b == first.entity_b
                && (c2.normal - first.normal).length_squared() < 1e-6
        });
        ci += if second.is_some() { 2 } else { 1 };

        if first.entity_a == first.entity_b {
            continue;
        }
        let Ok([mut a, mut b]) = bodies.get_many_mut([first.entity_a, first.entity_b]) else {
            continue;
        };

        let (inv_mass_a, inv_inertia_a) =
            effective_inv_mass_inertia(a.9, a.10, a.5, a.6, a.2.is_some());
        let (inv_mass_b, inv_inertia_b) =
            effective_inv_mass_inertia(b.9, b.10, b.5, b.6, b.2.is_some());

        if inv_mass_a + inv_inertia_a + inv_mass_b + inv_inertia_b <= 0.0 {
            continue;
        }

        let mut vel_a = a.0.as_deref().map_or(Vec2::ZERO, |v| v.0);
        let mut vel_b = b.0.as_deref().map_or(Vec2::ZERO, |v| v.0);
        let mut ang_vel_a = a.2.as_deref().map_or(0.0, |w| w.0);
        let mut ang_vel_b = b.2.as_deref().map_or(0.0, |w| w.0);

        let pre_vel_a = a.1.map_or(vel_a, |v| v.0);
        let pre_vel_b = b.1.map_or(vel_b, |v| v.0);
        let pre_ang_a = a.3.map_or(ang_vel_a, |w| w.0);
        let pre_ang_b = b.3.map_or(ang_vel_b, |w| w.0);

        let n = first.normal;

        // 1. Dynamic Coulomb friction at normal-load-weighted contact centroid.
        let (total_ln, centroid_ra, centroid_rb) = if let Some(c2) = second {
            let sum_ln = (first.normal_lambda + c2.normal_lambda).max(1e-12);
            let w1 = first.normal_lambda / sum_ln;
            let w2 = c2.normal_lambda / sum_ln;
            (
                first.normal_lambda + c2.normal_lambda,
                first.r_a * w1 + c2.r_a * w2,
                first.r_b * w1 + c2.r_b * w2,
            )
        } else {
            (first.normal_lambda, first.r_a, first.r_b)
        };

        let combined_friction = Friction::combine(
            a.8.copied().unwrap_or_default(),
            b.8.copied().unwrap_or_default(),
        );
        if combined_friction.dynamic_coeff > 0.0 {
            let mut f_a = FrictionBodyVel {
                vel: vel_a,
                ang_vel: ang_vel_a,
                inv_mass: inv_mass_a,
                inv_inertia: inv_inertia_a,
            };
            let mut f_b = FrictionBodyVel {
                vel: vel_b,
                ang_vel: ang_vel_b,
                inv_mass: inv_mass_b,
                inv_inertia: inv_inertia_b,
            };
            solve_dynamic_friction(
                &mut f_a,
                &mut f_b,
                centroid_ra,
                centroid_rb,
                n,
                combined_friction.dynamic_coeff,
                total_ln,
                h,
            );
            vel_a = f_a.vel;
            ang_vel_a = f_a.ang_vel;
            vel_b = f_b.vel;
            ang_vel_b = f_b.ang_vel;
        }

        // 2. Restitution along contact normal `n` (2x2 simultaneous block solve for 2-point faces).
        let base_e = Restitution::combine(
            a.7.copied().unwrap_or_default(),
            b.7.copied().unwrap_or_default(),
        );

        let compute_target_dvn = |ra: Vec2, rb: Vec2, va: Vec2, wa: f32, vb: Vec2, wb: f32| -> f32 {
            let vn = (contact_velocity(va, wa, ra) - contact_velocity(vb, wb, rb)).dot(n);
            let pre_vn =
                (contact_velocity(pre_vel_a, pre_ang_a, ra) - contact_velocity(pre_vel_b, pre_ang_b, rb))
                    .dot(n);
            let e = if pre_vn.abs() <= bounce_threshold {
                0.0
            } else {
                base_e
            };
            let target_vn = if pre_vn > 0.0 { -e * pre_vn } else { 0.0 };
            (target_vn - vn).min(0.0)
        };

        if let Some(c2) = second {
            let ra0 = first.r_a;
            let rb0 = first.r_b;
            let ra1 = c2.r_a;
            let rb1 = c2.r_b;

            let dvn0 = compute_target_dvn(ra0, rb0, vel_a, ang_vel_a, vel_b, ang_vel_b);
            let dvn1 = compute_target_dvn(ra1, rb1, vel_a, ang_vel_a, vel_b, ang_vel_b);

            let rn_a0 = cross_2d(ra0, n);
            let rn_b0 = cross_2d(rb0, n);
            let rn_a1 = cross_2d(ra1, n);
            let rn_b1 = cross_2d(rb1, n);

            let k00 = inv_mass_a
                + inv_mass_b
                + inv_inertia_a * rn_a0 * rn_a0
                + inv_inertia_b * rn_b0 * rn_b0;
            let k11 = inv_mass_a
                + inv_mass_b
                + inv_inertia_a * rn_a1 * rn_a1
                + inv_inertia_b * rn_b1 * rn_b1;
            let k01 = inv_mass_a
                + inv_mass_b
                + inv_inertia_a * rn_a0 * rn_a1
                + inv_inertia_b * rn_b0 * rn_b1;

            let det = k00 * k11 - k01 * k01;
            let mut j0 = 0.0f32;
            let mut j1 = 0.0f32;
            let mut solved_block = false;

            if dvn0 < 0.0 && dvn1 < 0.0 && det > 1e-10 {
                let cand0 = (k11 * dvn0 - k01 * dvn1) / det;
                let cand1 = (k00 * dvn1 - k01 * dvn0) / det;
                if cand0 <= 0.0 && cand1 <= 0.0 {
                    j0 = cand0;
                    j1 = cand1;
                    solved_block = true;
                }
            }
            if !solved_block {
                if dvn0 <= dvn1 && dvn0 < 0.0 && k00 > 1e-12 {
                    j0 = dvn0 / k00;
                } else if dvn1 < 0.0 && k11 > 1e-12 {
                    j1 = dvn1 / k11;
                }
            }

            if j0 < 0.0 || j1 < 0.0 {
                let imp0 = j0 * n;
                let imp1 = j1 * n;
                let imp_total = imp0 + imp1;
                vel_a += inv_mass_a * imp_total;
                vel_b -= inv_mass_b * imp_total;
                ang_vel_a += inv_inertia_a * (cross_2d(ra0, imp0) + cross_2d(ra1, imp1));
                ang_vel_b -= inv_inertia_b * (cross_2d(rb0, imp0) + cross_2d(rb1, imp1));
            }
        } else {
            let r_a = first.r_a;
            let r_b = first.r_b;
            let delta_vn = compute_target_dvn(r_a, r_b, vel_a, ang_vel_a, vel_b, ang_vel_b);
            if delta_vn < 0.0 {
                let w_a = generalized_inverse_mass(inv_mass_a, inv_inertia_a, r_a, n);
                let w_b = generalized_inverse_mass(inv_mass_b, inv_inertia_b, r_b, n);
                let w_sum = w_a + w_b;
                if w_sum > 1e-12 {
                    let vel_impulse = (delta_vn / w_sum) * n;
                    vel_a += inv_mass_a * vel_impulse;
                    vel_b -= inv_mass_b * vel_impulse;
                    ang_vel_a += inv_inertia_a * cross_2d(r_a, vel_impulse);
                    ang_vel_b -= inv_inertia_b * cross_2d(r_b, vel_impulse);
                }
            }
        }

        if let Some(ref mut v_a) = a.0 {
            v_a.0 = vel_a;
        }
        if let Some(ref mut v_b) = b.0 {
            v_b.0 = vel_b;
        }
        if let Some(ref mut w_a) = a.2 {
            w_a.0 = ang_vel_a;
        }
        if let Some(ref mut w_b) = b.2 {
            w_b.0 = ang_vel_b;
        }
    }

    // 3. Optional joint axial velocity damping.
    for joint in &joints {
        if joint.damping <= 0.0 || joint.entity_a == joint.entity_b {
            continue;
        }
        let Ok([mut a, mut b]) = bodies.get_many_mut([joint.entity_a, joint.entity_b]) else {
            continue;
        };

        let (inv_mass_a, inv_inertia_a) =
            effective_inv_mass_inertia(a.9, a.10, a.5, a.6, a.2.is_some());
        let (inv_mass_b, inv_inertia_b) =
            effective_inv_mass_inertia(b.9, b.10, b.5, b.6, b.2.is_some());
        if inv_mass_a + inv_mass_b <= 0.0 {
            continue;
        }

        let (Some(pos_a), Some(pos_b)) = (a.11.map(|p| p.0), b.11.map(|p| p.0)) else {
            continue;
        };

        let rot_a = a.4.copied().unwrap_or(Rot::ZERO);
        let rot_b = b.4.copied().unwrap_or(Rot::ZERO);
        let r_a = rot_a.rotate_vec(joint.local_anchor_a);
        let r_b = rot_b.rotate_vec(joint.local_anchor_b);

        let diff = (pos_b + r_b) - (pos_a + r_a);
        let len = diff.length();
        if len <= 1e-8 {
            continue;
        }
        let dir = diff / len;

        let mut vel_a = a.0.as_deref().map_or(Vec2::ZERO, |v| v.0);
        let mut vel_b = b.0.as_deref().map_or(Vec2::ZERO, |v| v.0);
        let mut ang_vel_a = a.2.as_deref().map_or(0.0, |w| w.0);
        let mut ang_vel_b = b.2.as_deref().map_or(0.0, |w| w.0);

        let v_rel = contact_velocity(vel_a, ang_vel_a, r_a)
            - contact_velocity(vel_b, ang_vel_b, r_b);
        let v_axial = v_rel.dot(dir);
        let w_a = generalized_inverse_mass(inv_mass_a, inv_inertia_a, r_a, dir);
        let w_b = generalized_inverse_mass(inv_mass_b, inv_inertia_b, r_b, dir);
        let w_sum = w_a + w_b;
        if w_sum <= 1e-12 {
            continue;
        }

        let factor = (joint.damping * h).clamp(0.0, 1.0);
        let impulse = -(v_axial * factor / w_sum) * dir;

        vel_a += inv_mass_a * impulse;
        vel_b -= inv_mass_b * impulse;
        ang_vel_a += inv_inertia_a * cross_2d(r_a, impulse);
        ang_vel_b -= inv_inertia_b * cross_2d(r_b, impulse);

        if let Some(ref mut v_a) = a.0 {
            v_a.0 = vel_a;
        }
        if let Some(ref mut v_b) = b.0 {
            v_b.0 = vel_b;
        }
        if let Some(ref mut w_a) = a.2 {
            w_a.0 = ang_vel_a;
        }
        if let Some(ref mut w_b) = b.2 {
            w_b.0 = ang_vel_b;
        }
    }
}
