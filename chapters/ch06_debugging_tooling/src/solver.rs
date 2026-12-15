use bevy::{ecs::schedule::ScheduleLabel, prelude::*};

use crate::{
    DELTA_TIME,
    collision::{CollisionPairs, collide_shapes},
    components::{
        AngVel, BoxCollider, CircleCollider, Collider, Gravity, Mass, MomentOfInertia,
        PhysicsPaused, PhysicsStepOnce, Pos, PreSolveAngVel, PreSolveVel, Restitution,
        StaticBody, SubstepCount, SubstepDt, Vel,
    },
    rotation::Rot,
};

#[inline]
pub fn cross_2d(a: Vec2, b: Vec2) -> f32 {
    a.x * b.y - a.y * b.x
}

#[inline]
pub fn contact_velocity(vel: Vec2, ang_vel: f32, r: Vec2) -> Vec2 {
    vel + ang_vel * r.perp()
}

#[inline]
pub fn generalized_inverse_mass(inv_mass: f32, inv_inertia: f32, r: Vec2, dir: Vec2) -> f32 {
    let rn = cross_2d(r, dir);
    inv_mass + inv_inertia * rn * rn
}

#[derive(SystemSet, Debug, Hash, PartialEq, Eq, Clone)]
pub enum PhysicsSet {
    Broadphase,
    Substeps,
    SyncTransforms,
}

#[derive(SystemSet, Debug, Hash, PartialEq, Eq, Clone)]
pub enum SubstepSet {
    Integrate,
    SolvePositions,
    UpdateVelocities,
    SolveVelocities,
}

#[derive(ScheduleLabel, Clone, Debug, PartialEq, Eq, Hash)]
pub struct PhysicsSubstepSchedule;

#[derive(Debug, Clone, Copy, PartialEq)]
pub struct SolvedContact {
    pub entity_a: Entity,
    pub entity_b: Entity,
    pub point: Vec2,
    pub r_a: Vec2,
    pub r_b: Vec2,
    pub normal: Vec2,
    pub penetration: f32,
}

#[derive(Resource, Debug, Default, Clone)]
pub struct Contacts(pub Vec<SolvedContact>);

pub fn physics_should_run(paused: Res<PhysicsPaused>, step_once: Res<PhysicsStepOnce>) -> bool {
    !paused.0 || step_once.0
}

pub fn consume_step_once(mut step_once: ResMut<PhysicsStepOnce>) {
    if step_once.0 {
        step_once.0 = false;
    }
}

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
    mass: Option<&Mass>,
    inertia: Option<&MomentOfInertia>,
    has_rot: bool,
) -> (f32, f32) {
    if static_body.is_some() {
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

#[allow(clippy::type_complexity)]
pub fn solve_positions(
    pairs: Res<CollisionPairs>,
    mut contacts: ResMut<Contacts>,
    mut bodies: Query<(
        &mut Pos,
        Option<&mut Rot>,
        Option<&Mass>,
        Option<&MomentOfInertia>,
        Option<&StaticBody>,
        Option<&Collider>,
        Option<&CircleCollider>,
        Option<&BoxCollider>,
    )>,
) {
    contacts.0.clear();

    for &(entity_a, entity_b) in &pairs.0 {
        if entity_a == entity_b {
            continue;
        }
        let Ok([mut a, mut b]) = bodies.get_many_mut([entity_a, entity_b]) else {
            continue;
        };
        let Some(shape_a) = Collider::resolve(a.5, a.6, a.7) else {
            continue;
        };
        let Some(shape_b) = Collider::resolve(b.5, b.6, b.7) else {
            continue;
        };

        let mut pos_a = a.0.0;
        let mut pos_b = b.0.0;
        let mut rot_a = a.1.as_deref().copied().unwrap_or(Rot::ZERO);
        let mut rot_b = b.1.as_deref().copied().unwrap_or(Rot::ZERO);

        let (inv_mass_a, inv_inertia_a) =
            effective_inv_mass_inertia(a.4, a.2, a.3, a.1.is_some());
        let (inv_mass_b, inv_inertia_b) =
            effective_inv_mass_inertia(b.4, b.2, b.3, b.1.is_some());
        if inv_mass_a + inv_mass_b <= 0.0 {
            continue;
        }

        let Some(manifold) = collide_shapes(pos_a, rot_a, shape_a, pos_b, rot_b, shape_b) else {
            continue;
        };

        let normal = manifold.normal;
        let pt_count = manifold.points.len();

        let mut local_anchors: Vec<(Vec2, Vec2, f32)> = Vec::with_capacity(pt_count);
        for cp in &manifold.points {
            let surface_ra = cp.r_a + normal * (0.5 * cp.penetration);
            let surface_rb = cp.r_b - normal * (0.5 * cp.penetration);
            local_anchors.push((
                rot_a.inv().rotate_vec(surface_ra),
                rot_b.inv().rotate_vec(surface_rb),
                cp.penetration,
            ));
        }

        let mut point_lambdas = vec![0.0f32; pt_count];
        let mut total_lambda = 0.0f32;
        let micro_passes = if pt_count > 1 { 4 } else { 1 };

        for _ in 0..micro_passes {
            if pt_count == 2 {
                let (lra0, lrb0, _) = local_anchors[0];
                let (lra1, lrb1, _) = local_anchors[1];
                let (ra0, rb0) = (rot_a.rotate_vec(lra0), rot_b.rotate_vec(lrb0));
                let (ra1, rb1) = (rot_a.rotate_vec(lra1), rot_b.rotate_vec(lrb1));

                let d0 = ((pos_a + ra0) - (pos_b + rb0)).dot(normal);
                let d1 = ((pos_a + ra1) - (pos_b + rb1)).dot(normal);

                let (rn_a0, rn_b0) = (cross_2d(ra0, normal), cross_2d(rb0, normal));
                let (rn_a1, rn_b1) = (cross_2d(ra1, normal), cross_2d(rb1, normal));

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
                let (mut dl0, mut dl1, mut solved_block) = (0.0f32, 0.0f32, false);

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
                    let (imp0, imp1) = (dl0 * normal, dl1 * normal);
                    let imp_total = imp0 + imp1;
                    pos_a -= inv_mass_a * imp_total;
                    pos_b += inv_mass_b * imp_total;
                    if inv_inertia_a > 0.0 {
                        let dtheta_a =
                            -inv_inertia_a * (cross_2d(ra0, imp0) + cross_2d(ra1, imp1));
                        rot_a = rot_a.mul(Rot::from_angle(dtheta_a)).normalize();
                    }
                    if inv_inertia_b > 0.0 {
                        let dtheta_b =
                            inv_inertia_b * (cross_2d(rb0, imp0) + cross_2d(rb1, imp1));
                        rot_b = rot_b.mul(Rot::from_angle(dtheta_b)).normalize();
                    }
                    point_lambdas[0] += dl0;
                    point_lambdas[1] += dl1;
                    total_lambda += dl_sum;
                }
            } else if pt_count == 1 {
                let (local_ra, local_rb, _) = local_anchors[0];
                let (curr_ra, curr_rb) = (rot_a.rotate_vec(local_ra), rot_b.rotate_vec(local_rb));
                let depth = ((pos_a + curr_ra) - (pos_b + curr_rb)).dot(normal);
                if depth > 0.0 {
                    let w_a = generalized_inverse_mass(inv_mass_a, inv_inertia_a, curr_ra, normal);
                    let w_b = generalized_inverse_mass(inv_mass_b, inv_inertia_b, curr_rb, normal);
                    let denom = w_a + w_b;
                    if denom > 1e-12 {
                        let dl = depth / denom;
                        let impulse = dl * normal;
                        pos_a -= inv_mass_a * impulse;
                        pos_b += inv_mass_b * impulse;
                        if inv_inertia_a > 0.0 {
                            rot_a = rot_a
                                .mul(Rot::from_angle(-inv_inertia_a * cross_2d(curr_ra, impulse)))
                                .normalize();
                        }
                        if inv_inertia_b > 0.0 {
                            rot_b = rot_b
                                .mul(Rot::from_angle(inv_inertia_b * cross_2d(curr_rb, impulse)))
                                .normalize();
                        }
                        point_lambdas[0] += dl;
                        total_lambda += dl;
                    }
                }
            }
        }

        if total_lambda <= 0.0 {
            continue;
        }

        for (idx, &(local_ra, local_rb, init_depth)) in local_anchors.iter().enumerate() {
            if point_lambdas[idx] <= 0.0 {
                continue;
            }
            let (r_a_final, r_b_final) = (rot_a.rotate_vec(local_ra), rot_b.rotate_vec(local_rb));
            let world_pt = 0.5 * ((pos_a + r_a_final) + (pos_b + r_b_final));
            contacts.0.push(SolvedContact {
                entity_a,
                entity_b,
                point: world_pt,
                r_a: r_a_final,
                r_b: r_b_final,
                normal,
                penetration: init_depth,
            });
        }

        a.0.0 = pos_a;
        b.0.0 = pos_b;
        if let Some(ref mut ra_c) = a.1 {
            **ra_c = rot_a;
        }
        if let Some(ref mut rb_c) = b.1 {
            **rb_c = rot_b;
        }
    }
}

#[allow(clippy::type_complexity)]
pub fn solve_velocities(
    sub_dt: Res<SubstepDt>,
    gravity: Res<Gravity>,
    contacts: Res<Contacts>,
    mut bodies: Query<(
        Option<&mut Vel>,
        Option<&PreSolveVel>,
        Option<&mut AngVel>,
        Option<&PreSolveAngVel>,
        Option<&Mass>,
        Option<&MomentOfInertia>,
        Option<&Restitution>,
        Option<&StaticBody>,
    )>,
) {
    let h = sub_dt.0;
    if h <= 0.0 {
        return;
    }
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
            effective_inv_mass_inertia(a.7, a.4, a.5, a.2.is_some());
        let (inv_mass_b, inv_inertia_b) =
            effective_inv_mass_inertia(b.7, b.4, b.5, b.2.is_some());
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
        let base_e = Restitution::combine(
            a.6.copied().unwrap_or_default(),
            b.6.copied().unwrap_or_default(),
        );

        let compute_target_dvn =
            |ra: Vec2, rb: Vec2, va: Vec2, wa: f32, vb: Vec2, wb: f32| -> f32 {
                let vn = (contact_velocity(va, wa, ra) - contact_velocity(vb, wb, rb)).dot(n);
                let pre_vn = (contact_velocity(pre_vel_a, pre_ang_a, ra)
                    - contact_velocity(pre_vel_b, pre_ang_b, rb))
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
            let (ra0, rb0, ra1, rb1) = (first.r_a, first.r_b, c2.r_a, c2.r_b);
            let dvn0 = compute_target_dvn(ra0, rb0, vel_a, ang_vel_a, vel_b, ang_vel_b);
            let dvn1 = compute_target_dvn(ra1, rb1, vel_a, ang_vel_a, vel_b, ang_vel_b);

            let (rn_a0, rn_b0) = (cross_2d(ra0, n), cross_2d(rb0, n));
            let (rn_a1, rn_b1) = (cross_2d(ra1, n), cross_2d(rb1, n));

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
            let (mut j0, mut j1, mut solved_block) = (0.0f32, 0.0f32, false);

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
                let (imp0, imp1) = (j0 * n, j1 * n);
                let imp_total = imp0 + imp1;
                vel_a += inv_mass_a * imp_total;
                vel_b -= inv_mass_b * imp_total;
                ang_vel_a += inv_inertia_a * (cross_2d(ra0, imp0) + cross_2d(ra1, imp1));
                ang_vel_b -= inv_inertia_b * (cross_2d(rb0, imp0) + cross_2d(rb1, imp1));
            }
        } else {
            let (r_a, r_b) = (first.r_a, first.r_b);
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
}
