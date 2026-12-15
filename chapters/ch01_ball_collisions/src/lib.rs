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

#[derive(Resource, Debug, Clone, Copy)]
pub struct Gravity(pub Vec2);

impl Default for Gravity {
    fn default() -> Self {
        Self(Vec2::new(0.0, -9.81))
    }
}

#[derive(Resource, Debug, Default)]
pub struct Contacts(pub Vec<(Entity, Entity, Vec2)>);

fn integrate(
    mut query: Query<(&mut Pos, &mut PrevPos, &mut Vel, &mut PreSolveVel, &Mass)>,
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

fn solve_pos(
    mut query: Query<(Entity, &mut Pos, &CircleCollider, &Mass)>,
    mut contacts: ResMut<Contacts>,
) {
    contacts.0.clear();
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

fn update_vel(mut query: Query<(&Pos, &PrevPos, &mut Vel, &Mass)>) {
    for (pos, prev_pos, mut vel, mass) in &mut query {
        if mass.inv() == 0.0 {
            continue;
        }
        vel.0 = (pos.0 - prev_pos.0) / DELTA_TIME;
    }
}

fn solve_vel(
    mut query: Query<(&mut Vel, &PreSolveVel, &Mass, &Restitution)>,
    contacts: Res<Contacts>,
    gravity: Res<Gravity>,
) {
    let bounce_threshold = 2.0 * gravity.0.length() * DELTA_TIME;

    for &(entity_a, entity_b, n) in &contacts.0 {
        let Ok([(mut vel_a, pre_vel_a, mass_a, rest_a), (mut vel_b, pre_vel_b, mass_b, rest_b)]) =
            query.get_many_mut([entity_a, entity_b])
        else {
            continue;
        };

        let w_a = mass_a.inv();
        let w_b = mass_b.inv();
        let w_sum = w_a + w_b;
        if w_sum <= 0.0 {
            continue;
        }

        let pre_normal_vel = (pre_vel_a.0 - pre_vel_b.0).dot(n);
        let normal_vel = (vel_a.0 - vel_b.0).dot(n);

        let mut e = Restitution::combine(*rest_a, *rest_b);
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
            vel_a.0 += w_a * impulse;
            vel_b.0 -= w_b * impulse;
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
                (integrate, solve_pos, update_vel, solve_vel, sync_transforms).chain(),
            );
    }
}
