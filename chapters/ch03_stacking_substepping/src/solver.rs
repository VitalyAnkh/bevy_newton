use bevy::{ecs::schedule::ScheduleLabel, prelude::*};

use crate::{
    DELTA_TIME,
    collision::{CollisionPairs, collide_circle_aabb, collide_circle_circle},
    components::{
        BoxCollider, CircleCollider, Gravity, Mass, Pos, PreSolveVel, Restitution, StaticBody,
        SubstepCount, SubstepDt, Vel,
    },
};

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

#[derive(Resource, Debug, Default, Clone)]
pub struct Contacts(pub Vec<(Entity, Entity, Vec2)>);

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

#[allow(clippy::type_complexity)]
pub fn solve_positions(
    pairs: Res<CollisionPairs>,
    mut contacts: ResMut<Contacts>,
    mut bodies: Query<(
        &mut Pos,
        Option<&Mass>,
        Option<&StaticBody>,
        Option<&CircleCollider>,
        Option<&BoxCollider>,
    )>,
) {
    contacts.0.clear();

    for &(entity_a, entity_b) in &pairs.0 {
        let Ok([mut a, mut b]) = bodies.get_many_mut([entity_a, entity_b]) else {
            continue;
        };

        let w_a = if a.2.is_some() {
            0.0
        } else {
            a.1.map_or(0.0, |m| m.inv())
        };
        let w_b = if b.2.is_some() {
            0.0
        } else {
            b.1.map_or(0.0, |m| m.inv())
        };
        let w_sum = w_a + w_b;
        if w_sum <= 0.0 {
            continue;
        }

        let hit = match (a.3, a.4, b.3, b.4) {
            (Some(ca), _, Some(cb), _) => {
                collide_circle_circle(a.0.0, ca.radius, b.0.0, cb.radius)
            }
            (Some(ca), _, None, Some(bb)) => {
                collide_circle_aabb(a.0.0, ca.radius, b.0.0, bb.size)
            }
            (None, Some(ba), Some(cb), _) => {
                collide_circle_aabb(b.0.0, cb.radius, a.0.0, ba.size).map(|(n, depth)| (-n, depth))
            }
            _ => None,
        };

        if let Some((normal, depth)) = hit {
            let impulse = (depth / w_sum) * normal;
            a.0.0 -= w_a * impulse;
            b.0.0 += w_b * impulse;
            contacts.0.push((entity_a, entity_b, normal));
        }
    }
}

#[allow(clippy::type_complexity)]
pub fn solve_velocities(
    sub_dt: Res<SubstepDt>,
    contacts: Res<Contacts>,
    gravity: Res<Gravity>,
    mut query: Query<(
        Option<&mut Vel>,
        Option<&PreSolveVel>,
        Option<&Mass>,
        Option<&Restitution>,
        Has<StaticBody>,
    )>,
) {
    let bounce_threshold = 2.0 * gravity.0.length() * sub_dt.0;

    for &(entity_a, entity_b, n) in &contacts.0 {
        let Ok([mut a, mut b]) = query.get_many_mut([entity_a, entity_b]) else {
            continue;
        };

        let w_a = if a.4 { 0.0 } else { a.2.map_or(0.0, |m| m.inv()) };
        let w_b = if b.4 { 0.0 } else { b.2.map_or(0.0, |m| m.inv()) };
        let w_sum = w_a + w_b;
        if w_sum <= 0.0 {
            continue;
        }

        let vel_a = a.0.as_deref().map_or(Vec2::ZERO, |v| v.0);
        let vel_b = b.0.as_deref().map_or(Vec2::ZERO, |v| v.0);
        let pre_vel_a = a.1.map_or(vel_a, |v| v.0);
        let pre_vel_b = b.1.map_or(vel_b, |v| v.0);

        let pre_normal_vel = (pre_vel_a - pre_vel_b).dot(n);
        let normal_vel = (vel_a - vel_b).dot(n);

        let mut e = Restitution::combine(
            a.3.copied().unwrap_or_default(),
            b.3.copied().unwrap_or_default(),
        );
        if pre_normal_vel.abs() <= bounce_threshold {
            e = 0.0;
        }

        let target_normal_vel = if pre_normal_vel > 0.0 {
            -e * pre_normal_vel
        } else {
            0.0
        };

        let delta_vn = (target_normal_vel - normal_vel).min(0.0);
        if delta_vn < 0.0 {
            let impulse = (delta_vn / w_sum) * n;
            if let Some(ref mut v_a) = a.0 {
                v_a.0 += w_a * impulse;
            }
            if let Some(ref mut v_b) = b.0 {
                v_b.0 -= w_b * impulse;
            }
        }
    }
}
