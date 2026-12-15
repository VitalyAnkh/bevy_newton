use bevy::prelude::*;

pub const DELTA_TIME: f32 = 1.0 / 60.0;

#[derive(Component, Debug, Default, Clone, Copy)]
pub struct Pos(pub Vec2);

#[derive(Component, Debug, Default, Clone, Copy)]
pub struct PrevPos(pub Vec2);

#[derive(Component, Debug, Clone, Copy)]
pub struct Mass(pub f32);

impl Default for Mass {
    fn default() -> Self {
        Self(1.0)
    }
}

#[derive(Resource, Debug, Clone, Copy)]
pub struct Gravity(pub Vec2);

impl Default for Gravity {
    fn default() -> Self {
        Self(Vec2::new(0.0, -9.81))
    }
}

fn integrate(mut query: Query<(&mut Pos, &mut PrevPos, &Mass)>, gravity: Res<Gravity>) {
    for (mut pos, mut prev_pos, mass) in &mut query {
        let grav_force = mass.0 * gravity.0;
        let external_forces = grav_force;
        let velocity =
            (pos.0 - prev_pos.0) / DELTA_TIME + DELTA_TIME * (external_forces / mass.0);

        prev_pos.0 = pos.0;
        pos.0 += velocity * DELTA_TIME;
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
            .insert_resource(Time::<Fixed>::from_seconds(DELTA_TIME as f64))
            .add_systems(FixedUpdate, (integrate, sync_transforms).chain());
    }
}
