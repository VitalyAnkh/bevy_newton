use bevy::prelude::*;

pub const DELTA_TIME: f32 = 1.0 / 60.0;

#[derive(Component, Debug, Default, Clone, Copy)]
pub struct Pos(pub Vec2);

#[derive(Component, Debug, Default, Clone, Copy)]
pub struct PrevPos(pub Vec2);

#[derive(Component, Debug, Default, Clone, Copy)]
pub struct Vel(pub Vec2);

#[derive(Component, Debug, Default, Clone, Copy)]
pub struct PreSolveVel(pub Vec2);

#[derive(Component, Debug, Clone, Copy)]
pub struct Mass(pub f32);

impl Mass {
    pub const STATIC: Self = Self(0.0);

    pub fn inv(self) -> f32 {
        if self.0 > 0.0 && self.0.is_finite() {
            1.0 / self.0
        } else {
            0.0
        }
    }
}

impl Default for Mass {
    fn default() -> Self {
        Self(1.0)
    }
}

#[derive(Component, Debug, Default, Clone, Copy)]
pub struct StaticBody;

#[derive(Component, Debug, Clone, Copy)]
pub struct Restitution(pub f32);

impl Restitution {
    pub const ZERO: Self = Self(0.0);
    pub const PERFECT: Self = Self(1.0);

    pub fn combine(a: Self, b: Self) -> f32 {
        0.5 * (a.0 + b.0)
    }
}

impl Default for Restitution {
    fn default() -> Self {
        Self(0.3)
    }
}

#[derive(Component, Debug, Clone, Copy)]
pub struct CircleCollider {
    pub radius: f32,
}

impl CircleCollider {
    pub const fn new(radius: f32) -> Self {
        Self { radius }
    }
}

impl Default for CircleCollider {
    fn default() -> Self {
        Self { radius: 0.5 }
    }
}

#[derive(Component, Debug, Clone, Copy)]
pub struct BoxCollider {
    pub size: Vec2,
}

impl BoxCollider {
    pub const fn new(width: f32, height: f32) -> Self {
        Self {
            size: Vec2::new(width, height),
        }
    }

    pub const fn from_size(size: Vec2) -> Self {
        Self { size }
    }

    pub fn half_extents(self) -> Vec2 {
        self.size * 0.5
    }
}

impl Default for BoxCollider {
    fn default() -> Self {
        Self { size: Vec2::ONE }
    }
}

#[derive(Bundle, Default)]
pub struct ParticleBundle {
    pub pos: Pos,
    pub prev_pos: PrevPos,
    pub vel: Vel,
    pub pre_solve_vel: PreSolveVel,
    pub mass: Mass,
    pub collider: CircleCollider,
    pub restitution: Restitution,
}

impl ParticleBundle {
    pub fn new_with_pos_and_vel(pos: Vec2, vel: Vec2) -> Self {
        Self {
            pos: Pos(pos),
            prev_pos: PrevPos(pos - vel * DELTA_TIME),
            vel: Vel(vel),
            pre_solve_vel: PreSolveVel(vel),
            ..default()
        }
    }
}

#[derive(Bundle, Default)]
pub struct StaticBoxBundle {
    pub marker: StaticBody,
    pub pos: Pos,
    pub collider: BoxCollider,
    pub restitution: Restitution,
}

#[derive(Resource, Debug, Clone, Copy)]
pub struct Gravity(pub Vec2);

impl Default for Gravity {
    fn default() -> Self {
        Self(Vec2::new(0.0, -9.81))
    }
}

#[derive(Resource, Debug, Default)]
pub struct Contacts(pub Vec<(Entity, Entity, Vec2)>);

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

fn integrate(
    mut query: Query<
        (&mut Pos, &mut PrevPos, &mut Vel, &mut PreSolveVel, &Mass),
        Without<StaticBody>,
    >,
    gravity: Res<Gravity>,
) {
    for (mut pos, mut prev_pos, mut vel, mut pre_solve_vel, mass) in &mut query {
        if mass.inv() == 0.0 {
            continue;
        }
        prev_pos.0 = pos.0;
        vel.0 += gravity.0 * DELTA_TIME;
        pos.0 += vel.0 * DELTA_TIME;
        pre_solve_vel.0 = vel.0;
    }
}

fn clear_contacts(mut contacts: ResMut<Contacts>) {
    contacts.0.clear();
}

fn solve_pos_balls(
    mut query: Query<(Entity, &mut Pos, &CircleCollider, &Mass), Without<StaticBody>>,
    mut contacts: ResMut<Contacts>,
) {
    let mut iter = query.iter_combinations_mut();
    while let Some(
        [(entity_a, mut pos_a, circle_a, mass_a), (entity_b, mut pos_b, circle_b, mass_b)],
    ) = iter.fetch_next()
    {
        let w_a = mass_a.inv();
        let w_b = mass_b.inv();
        let w_sum = w_a + w_b;
        if w_sum <= 0.0 {
            continue;
        }

        let ab = pos_b.0 - pos_a.0;
        let combined_radius = circle_a.radius + circle_b.radius;
        let dist_sq = ab.length_squared();
        if dist_sq >= combined_radius * combined_radius {
            continue;
        }

        let (n, depth) = if dist_sq > 1e-12 {
            let dist = dist_sq.sqrt();
            (ab / dist, combined_radius - dist)
        } else {
            (Vec2::Y, combined_radius)
        };

        let delta_lambda_n = depth / w_sum;
        pos_a.0 -= n * (w_a * delta_lambda_n);
        pos_b.0 += n * (w_b * delta_lambda_n);
        contacts.0.push((entity_a, entity_b, n));
    }
}

fn solve_pos_static_boxes(
    mut balls: Query<(Entity, &mut Pos, &CircleCollider, &Mass), Without<StaticBody>>,
    boxes: Query<(Entity, &Pos, &BoxCollider), With<StaticBody>>,
    mut contacts: ResMut<Contacts>,
) {
    for (entity_a, mut pos_a, circle_a, mass_a) in &mut balls {
        if mass_a.inv() == 0.0 {
            continue;
        }
        for (entity_b, pos_b, box_b) in &boxes {
            if let Some((n, depth)) =
                collide_circle_aabb(pos_a.0, circle_a.radius, pos_b.0, box_b.size)
            {
                pos_a.0 -= n * depth;
                contacts.0.push((entity_a, entity_b, n));
            }
        }
    }
}

fn update_vel(mut query: Query<(&Pos, &PrevPos, &mut Vel, &Mass), Without<StaticBody>>) {
    for (pos, prev_pos, mut vel, mass) in &mut query {
        if mass.inv() == 0.0 {
            continue;
        }
        vel.0 = (pos.0 - prev_pos.0) / DELTA_TIME;
    }
}

#[allow(clippy::type_complexity)]
fn solve_vel(
    mut query: Query<(
        Option<&mut Vel>,
        Option<&PreSolveVel>,
        Option<&Mass>,
        Option<&Restitution>,
        Has<StaticBody>,
    )>,
    contacts: Res<Contacts>,
    gravity: Res<Gravity>,
) {
    let bounce_threshold = 2.0 * gravity.0.length() * DELTA_TIME;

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

fn sync_transforms(mut query: Query<(&mut Transform, &Pos)>) {
    for (mut transform, pos) in &mut query {
        transform.translation = pos.0.extend(0.0);
    }
}

#[derive(Default)]
pub struct NewtonPlugin;

impl Plugin for NewtonPlugin {
    fn build(&self, app: &mut App) {
        app.init_resource::<Gravity>()
            .init_resource::<Contacts>()
            .insert_resource(Time::<Fixed>::from_seconds(DELTA_TIME as f64))
            .add_systems(
                FixedUpdate,
                (
                    integrate,
                    clear_contacts,
                    solve_pos_balls,
                    solve_pos_static_boxes,
                    update_vel,
                    solve_vel,
                    sync_transforms,
                )
                    .chain(),
            );
    }
}
