use bevy::prelude::*;
use serde::{Deserialize, Serialize};

use crate::{
    DELTA_TIME,
    components::{Aabb, BoxCollider, CircleCollider, Collider, Pos, RigidBody, StaticBody, Vel},
    rotation::Rot,
};

/// Velocity safety margin multiplier (`k = 2`) expanding broadphase AABBs so fast-moving pairs
/// cannot miss each other across substeps within one `FixedUpdate` frame.
const AABB_VEL_MARGIN_FACTOR: f32 = 2.0;

/// Single contact point on a [`ContactManifold`].
#[derive(Debug, Clone, Copy, PartialEq, Serialize, Deserialize)]
pub struct ContactPoint {
    /// World-space contact location.
    pub point: Vec2,
    /// Lever arm from Body A's center of mass (`point - pos_a`).
    pub r_a: Vec2,
    /// Lever arm from Body B's center of mass (`point - pos_b`).
    pub r_b: Vec2,
    /// Positive overlap depth along `normal`.
    pub penetration: f32,
}

/// Narrowphase collision manifold between Body A and Body B.
///
/// Convention: **`normal` always points from Body A toward Body B**.
/// Resolving overlap pushes Body A along `-normal` and Body B along `+normal`.
#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
pub struct ContactManifold {
    pub normal: Vec2,
    pub points: Vec<ContactPoint>,
}

impl ContactManifold {
    /// Return the deepest penetrating contact point in this manifold.
    #[inline]
    pub fn deepest(&self) -> ContactPoint {
        self.points
            .iter()
            .copied()
            .max_by(|a, b| a.penetration.total_cmp(&b.penetration))
            .expect("ContactManifold always contains at least one ContactPoint")
    }
}

/// Broadphase candidate entity pairs collected once per `FixedUpdate` tick.
#[derive(Resource, Debug, Default, Clone)]
pub struct CollisionPairs(pub Vec<(Entity, Entity)>);

/// Narrowphase Circle A vs. Circle B collision test.
///
/// Safely handles coincident centers (`pos_a == pos_b`) without division-by-zero or `NaN`.
pub fn collide_circle_circle(
    pos_a: Vec2,
    radius_a: f32,
    pos_b: Vec2,
    radius_b: f32,
) -> Option<ContactManifold> {
    let ab = pos_b - pos_a;
    let combined_radius = radius_a + radius_b;
    let dist_sq = ab.length_squared();
    if dist_sq >= combined_radius * combined_radius {
        return None;
    }

    let (normal, penetration, point) = if dist_sq > 1e-12 {
        let dist = dist_sq.sqrt();
        let n = ab / dist;
        let depth = combined_radius - dist;
        let pt = pos_a + n * (radius_a - 0.5 * depth);
        (n, depth, pt)
    } else {
        // Coincident centers: pick deterministic +Y separating axis.
        (Vec2::Y, combined_radius, pos_a)
    };

    Some(ContactManifold {
        normal,
        points: vec![ContactPoint {
            point,
            r_a: point - pos_a,
            r_b: point - pos_b,
            penetration,
        }],
    })
}

/// Narrowphase Circle (Body A) vs. Oriented Box (Body B) collision test.
///
/// Handles **both**:
/// 1. Circle center *outside* the box (clamping to `[-half, +half]` in box-local space), and
/// 2. Circle center *inside* the box (deep tunneling: projecting out of the shallowest face).
///
/// Returned `normal` points from Circle (Body A) toward Box (Body B).
pub fn collide_circle_box(
    circle_pos: Vec2,
    circle_radius: f32,
    box_pos: Vec2,
    box_rot: Rot,
    box_size: Vec2,
) -> Option<ContactManifold> {
    let half = box_size * 0.5;
    let local_c = box_rot.inv().rotate_vec(circle_pos - box_pos);
    let clamped = local_c.clamp(-half, half);
    let delta = local_c - clamped;
    let dist_sq = delta.length_squared();

    let (local_normal, penetration, local_point) = if dist_sq > 1e-12 {
        // Circle center is outside the box.
        if dist_sq >= circle_radius * circle_radius {
            return None;
        }
        let dist = dist_sq.sqrt();
        // `delta` points from box closest point to circle center, so A -> B normal is `-delta / dist`.
        (-delta / dist, circle_radius - dist, clamped)
    } else {
        // Circle center is inside (or exactly on the boundary of) the box: push out via shallowest axis.
        let dx = half.x - local_c.x.abs();
        let dy = half.y - local_c.y.abs();
        if dx < dy {
            let out_x = if local_c.x >= 0.0 { 1.0 } else { -1.0 };
            (
                Vec2::new(-out_x, 0.0),
                circle_radius + dx,
                Vec2::new(out_x * half.x, local_c.y),
            )
        } else {
            let out_y = if local_c.y >= 0.0 { 1.0 } else { -1.0 };
            (
                Vec2::new(0.0, -out_y),
                circle_radius + dy,
                Vec2::new(local_c.x, out_y * half.y),
            )
        }
    };

    let normal = box_rot.rotate_vec(local_normal);
    let box_surface_point = box_pos + box_rot.rotate_vec(local_point);
    // Midpoint between Circle A's surface (`box_surface_point + d * n`) and Box B's surface.
    let point = box_surface_point + normal * (0.5 * penetration);

    Some(ContactManifold {
        normal,
        points: vec![ContactPoint {
            point,
            r_a: point - circle_pos,
            r_b: point - box_pos,
            penetration,
        }],
    })
}

/// Clip a 2D line segment `[v0, v1]` against the half-space `p · plane_normal <= max_offset`.
fn clip_segment_to_line(
    segment: [Vec2; 2],
    plane_normal: Vec2,
    max_offset: f32,
) -> ([Vec2; 2], usize) {
    let mut out = [Vec2::ZERO; 2];
    let mut count = 0;

    let d0 = segment[0].dot(plane_normal) - max_offset;
    let d1 = segment[1].dot(plane_normal) - max_offset;

    if d0 <= 0.0 {
        out[count] = segment[0];
        count += 1;
    }
    if d1 <= 0.0 {
        out[count] = segment[1];
        count += 1;
    }

    if d0 * d1 < 0.0 && count < 2 {
        let t = d0 / (d0 - d1);
        out[count] = segment[0] + (segment[1] - segment[0]) * t;
        count += 1;
    }

    (out, count)
}

/// Narrowphase Oriented Box A vs. Oriented Box B collision test using 4-axis SAT
/// and Sutherland-Hodgman reference/incident face clipping (1 or 2 contact points).
///
/// Returned `normal` consistently points from Body A toward Body B.
pub fn collide_box_box(
    pos_a: Vec2,
    rot_a: Rot,
    size_a: Vec2,
    pos_b: Vec2,
    rot_b: Rot,
    size_b: Vec2,
) -> Option<ContactManifold> {
    let half_a = size_a * 0.5;
    let half_b = size_b * 0.5;

    let u_a = rot_a.rotate_vec(Vec2::X);
    let v_a = rot_a.rotate_vec(Vec2::Y);
    let u_b = rot_b.rotate_vec(Vec2::X);
    let v_b = rot_b.rotate_vec(Vec2::Y);

    let d = pos_b - pos_a;

    // Test all 4 candidate separating axes: A's 2 local axes and B's 2 local axes.
    let axes = [
        (u_a, true, 0usize),
        (v_a, true, 1usize),
        (u_b, false, 0usize),
        (v_b, false, 1usize),
    ];

    let mut min_overlap = f32::MAX;
    let mut best_axis = u_a;
    let mut ref_is_a = true;
    let mut best_local_idx = 0usize;

    for (axis, is_a, local_idx) in axes {
        let proj_a = half_a.x * u_a.dot(axis).abs() + half_a.y * v_a.dot(axis).abs();
        let proj_b = half_b.x * u_b.dot(axis).abs() + half_b.y * v_b.dot(axis).abs();
        let dist = d.dot(axis).abs();
        let overlap = proj_a + proj_b - dist;

        if overlap <= 0.0 {
            return None;
        }

        // Small coherence bias (`1e-5`) avoids axis flip-flopping on symmetric face contacts.
        let bias = if is_a { 0.0 } else { 1e-5 };
        if overlap < min_overlap - bias {
            min_overlap = overlap;
            best_axis = axis;
            ref_is_a = is_a;
            best_local_idx = local_idx;
        }
    }

    // Orient normal consistently from Body A toward Body B.
    let mut normal = best_axis;
    if d.dot(normal) < 0.0 {
        normal = -normal;
    }

    // Select reference box face and incident box edge.
    let (ref_pos, ref_u, ref_v, ref_half, ref_outward_dir, inc_pos, inc_u, inc_v, inc_half) =
        if ref_is_a {
            (pos_a, u_a, v_a, half_a, normal, pos_b, u_b, v_b, half_b)
        } else {
            (pos_b, u_b, v_b, half_b, -normal, pos_a, u_a, v_a, half_a)
        };

    let (face_normal, face_center, side_dir, side_extent) = if best_local_idx == 0 {
        let sign = if ref_u.dot(ref_outward_dir) >= 0.0 {
            1.0
        } else {
            -1.0
        };
        let fn_vec = ref_u * sign;
        (fn_vec, ref_pos + fn_vec * ref_half.x, ref_v, ref_half.y)
    } else {
        let sign = if ref_v.dot(ref_outward_dir) >= 0.0 {
            1.0
        } else {
            -1.0
        };
        let fn_vec = ref_v * sign;
        (fn_vec, ref_pos + fn_vec * ref_half.y, ref_u, ref_half.x)
    };

    // Find the incident face most anti-parallel to `face_normal`.
    let du = inc_u.dot(face_normal);
    let dv = inc_v.dot(face_normal);
    let incident_edge = if du.abs() >= dv.abs() {
        let s = if du > 0.0 { -1.0 } else { 1.0 };
        let c = inc_pos + inc_u * (s * inc_half.x);
        [c - inc_v * inc_half.y, c + inc_v * inc_half.y]
    } else {
        let s = if dv > 0.0 { -1.0 } else { 1.0 };
        let c = inc_pos + inc_v * (s * inc_half.y);
        [c - inc_u * inc_half.x, c + inc_u * inc_half.x]
    };

    // Clip incident edge against the two side planes of the reference face.
    let max_pos_side = ref_pos.dot(side_dir) + side_extent;
    let (clipped1, count1) = clip_segment_to_line(incident_edge, side_dir, max_pos_side);
    if count1 < 2 {
        // Fallback single midpoint if degenerate geometry.
        let fallback_pt = face_center - face_normal * (0.5 * min_overlap);
        return Some(ContactManifold {
            normal,
            points: vec![ContactPoint {
                point: fallback_pt,
                r_a: fallback_pt - pos_a,
                r_b: fallback_pt - pos_b,
                penetration: min_overlap,
            }],
        });
    }

    let max_neg_side = ref_pos.dot(-side_dir) + side_extent;
    let (clipped2, count2) = clip_segment_to_line(clipped1, -side_dir, max_neg_side);

    let front_offset = face_center.dot(face_normal);
    let mut points = Vec::with_capacity(2);
    for v in clipped2.iter().take(count2) {
        let depth = front_offset - v.dot(face_normal);
        if depth >= -1e-6 {
            let clamped_depth = depth.max(0.0);
            let contact_pt = *v + face_normal * (0.5 * clamped_depth);
            points.push(ContactPoint {
                point: contact_pt,
                r_a: contact_pt - pos_a,
                r_b: contact_pt - pos_b,
                penetration: if clamped_depth > 0.0 {
                    clamped_depth
                } else {
                    min_overlap
                },
            });
        }
    }

    if points.is_empty() {
        let fallback_pt = face_center - face_normal * (0.5 * min_overlap);
        points.push(ContactPoint {
            point: fallback_pt,
            r_a: fallback_pt - pos_a,
            r_b: fallback_pt - pos_b,
            penetration: min_overlap,
        });
    }

    Some(ContactManifold { normal, points })
}

/// Unified narrowphase dispatch across all [`Collider`] shape pairs.
///
/// Always returns a manifold whose `normal` points from Body A toward Body B.
pub fn collide_shapes(
    pos_a: Vec2,
    rot_a: Rot,
    shape_a: Collider,
    pos_b: Vec2,
    rot_b: Rot,
    shape_b: Collider,
) -> Option<ContactManifold> {
    match (shape_a, shape_b) {
        (Collider::Circle { radius: r_a }, Collider::Circle { radius: r_b }) => {
            collide_circle_circle(pos_a, r_a, pos_b, r_b)
        }
        (Collider::Circle { radius }, Collider::Box { size }) => {
            collide_circle_box(pos_a, radius, pos_b, rot_b, size)
        }
        (Collider::Box { size }, Collider::Circle { radius }) => {
            let mut manifold = collide_circle_box(pos_b, radius, pos_a, rot_a, size)?;
            manifold.normal = -manifold.normal;
            for pt in &mut manifold.points {
                std::mem::swap(&mut pt.r_a, &mut pt.r_b);
            }
            Some(manifold)
        }
        (Collider::Box { size: size_a }, Collider::Box { size: size_b }) => {
            collide_box_box(pos_a, rot_a, size_a, pos_b, rot_b, size_b)
        }
    }
}

/// Recompute world-space [`Aabb`]s for all colliders once per fixed step, expanding dynamic
/// bodies by a velocity-proportional safety margin for substep stability.
#[allow(clippy::type_complexity)]
pub fn update_aabbs(
    time: Option<Res<Time<Fixed>>>,
    mut query: Query<(
        &mut Aabb,
        &Pos,
        Option<&Rot>,
        Option<&Vel>,
        Option<&Collider>,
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

    for (mut aabb, pos, rot, vel, col, circle, rbox) in &mut query {
        let Some(shape) = Collider::resolve(col, circle, rbox) else {
            continue;
        };
        let rot = rot.copied().unwrap_or(Rot::ZERO);
        let speed = vel.map_or(0.0, |v| v.0.length());
        let margin = AABB_VEL_MARGIN_FACTOR * dt * speed;

        let half_extents = match shape {
            Collider::Circle { radius } => Vec2::splat(radius + margin),
            Collider::Box { size } => {
                let c = rot.cos().abs();
                let s = rot.sin().abs();
                let w = size.x * c + size.y * s;
                let h = size.x * s + size.y * c;
                Vec2::new(0.5 * w + margin, 0.5 * h + margin)
            }
        };

        aabb.min = pos.0 - half_extents;
        aabb.max = pos.0 + half_extents;
    }
}

/// Broadphase pair collection: gathers overlapping `(Entity, Entity)` AABB pairs once per
/// `FixedUpdate` tick while skipping static-vs-static pairs.
#[allow(clippy::type_complexity)]
pub fn collect_collision_pairs(
    query: Query<(
        Entity,
        &Aabb,
        Option<&StaticBody>,
        Option<&RigidBody>,
        Option<&crate::components::Mass>,
        Option<&Collider>,
        Option<&CircleCollider>,
        Option<&BoxCollider>,
    )>,
    mut pairs: ResMut<CollisionPairs>,
) {
    pairs.0.clear();

    let bodies: Vec<(Entity, Aabb, bool)> = query
        .iter()
        .filter_map(|(entity, aabb, static_marker, rb, mass, col, circle, rbox)| {
            Collider::resolve(col, circle, rbox)?;
            let is_static = static_marker.is_some()
                || matches!(rb, Some(RigidBody::Static))
                || mass.is_none_or(|m| m.inv() == 0.0);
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
