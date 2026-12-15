use bevy::prelude::*;

use crate::{
    DELTA_TIME,
    components::{Aabb, BoxCollider, CircleCollider, Mass, Pos, StaticBody, Vel},
};

const AABB_VEL_MARGIN_FACTOR: f32 = 2.0;

#[derive(Resource, Debug, Default, Clone)]
pub struct CollisionPairs(pub Vec<(Entity, Entity)>);

pub fn collide_circle_circle(
    pos_a: Vec2,
    radius_a: f32,
    pos_b: Vec2,
    radius_b: f32,
) -> Option<(Vec2, f32)> {
    let ab = pos_b - pos_a;
    let combined_radius = radius_a + radius_b;
    let dist_sq = ab.length_squared();
    if dist_sq >= combined_radius * combined_radius {
        return None;
    }
    if dist_sq > 1e-12 {
        let dist = dist_sq.sqrt();
        Some((ab / dist, combined_radius - dist))
    } else {
        Some((Vec2::Y, combined_radius))
    }
}

pub fn collide_circle_aabb(
    circle_pos: Vec2,
    circle_radius: f32,
    box_pos: Vec2,
    box_size: Vec2,
) -> Option<(Vec2, f32)> {
    let half = box_size * 0.5;
    let local_c = circle_pos - box_pos;
    let clamped = local_c.clamp(-half, half);
    let delta = local_c - clamped;
    let dist_sq = delta.length_squared();

    if dist_sq > 1e-12 {
        if dist_sq >= circle_radius * circle_radius {
            return None;
        }
        let dist = dist_sq.sqrt();
        Some((-delta / dist, circle_radius - dist))
    } else {
        let dx = half.x - local_c.x.abs();
        let dy = half.y - local_c.y.abs();
        if dx < dy {
            let out_x = if local_c.x >= 0.0 { 1.0 } else { -1.0 };
            Some((Vec2::new(-out_x, 0.0), circle_radius + dx))
        } else {
            let out_y = if local_c.y >= 0.0 { 1.0 } else { -1.0 };
            Some((Vec2::new(0.0, -out_y), circle_radius + dy))
        }
    }
}

#[allow(clippy::type_complexity)]
pub fn update_aabbs(
    time: Option<Res<Time<Fixed>>>,
    mut query: Query<(
        &mut Aabb,
        &Pos,
        Option<&Vel>,
        Option<&CircleCollider>,
        Option<&BoxCollider>,
    )>,
) {
    let dt = time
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

    for (mut aabb, pos, vel, circle, rbox) in &mut query {
        let speed = vel.map_or(0.0, |v| v.0.length());
        let margin = AABB_VEL_MARGIN_FACTOR * dt * speed;

        let half_extents = if let Some(c) = circle {
            Vec2::splat(c.radius + margin)
        } else if let Some(b) = rbox {
            b.size * 0.5 + Vec2::splat(margin)
        } else {
            continue;
        };

        aabb.min = pos.0 - half_extents;
        aabb.max = pos.0 + half_extents;
    }
}

#[allow(clippy::type_complexity)]
pub fn collect_collision_pairs(
    query: Query<(
        Entity,
        &Aabb,
        Option<&StaticBody>,
        Option<&Mass>,
        Option<&CircleCollider>,
        Option<&BoxCollider>,
    )>,
    mut pairs: ResMut<CollisionPairs>,
) {
    pairs.0.clear();

    let bodies: Vec<(Entity, Aabb, bool)> = query
        .iter()
        .filter_map(|(entity, aabb, static_marker, mass, circle, rbox)| {
            if circle.is_none() && rbox.is_none() {
                return None;
            }
            let is_static = static_marker.is_some() || mass.is_none_or(|m| m.inv() == 0.0);
            Some((entity, *aabb, is_static))
        })
        .collect();

    for i in 0..bodies.len() {
        let (ent_a, aabb_a, static_a) = bodies[i];
        for &(ent_b, aabb_b, static_b) in &bodies[(i + 1)..] {
            if static_a && static_b {
                continue;
            }
            if aabb_a.intersects(&aabb_b) {
                pairs.0.push((ent_a, ent_b));
            }
        }
    }
}
