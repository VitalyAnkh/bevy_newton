//! Chapter 02 — Static Boxes & Marble Pour
//!
//! Streams colorful marbles onto stepped & angled static box shelves and into a catch basin.
//! Run with: `cargo run --example part2_static_boxes`

use bevy::prelude::*;
use bevy_newton::*;

#[derive(Resource)]
struct MarbleSpawner {
    timer: Timer,
    rng_state: u64,
    palette: Vec<Handle<ColorMaterial>>,
    mesh: Handle<Mesh>,
    radius: f32,
}

fn next_unit_f32(state: &mut u64) -> f32 {
    *state = state
        .wrapping_mul(6364136223846793005)
        .wrapping_add(1442695040888963407);
    ((*state >> 40) as u32) as f32 / ((1u32 << 24) as f32)
}

fn main() {
    App::new()
        .insert_resource(ClearColor(Color::srgb(0.06, 0.08, 0.14)))
        .add_plugins((DefaultPlugins, NewtonPlugin))
        .add_systems(Startup, setup)
        .add_systems(Update, (pour_marbles, despawn_fallen_marbles))
        .run();
}

fn setup(
    mut commands: Commands,
    mut meshes: ResMut<Assets<Mesh>>,
    mut materials: ResMut<Assets<ColorMaterial>>,
) {
    commands.spawn((
        Camera2d,
        Projection::Orthographic(OrthographicProjection {
            scale: 0.02,
            ..OrthographicProjection::default_2d()
        }),
    ));

    let shelf_mat = materials.add(Color::srgb(0.24, 0.30, 0.40));

    // Basin floor + left & right walls + stepped shelves
    let static_boxes = [
        (Vec2::new(0.0, -5.2), Vec2::new(14.0, 0.8), 0.0),
        (Vec2::new(-6.8, -1.8), Vec2::new(0.7, 7.6), 0.0),
        (Vec2::new(6.8, -1.8), Vec2::new(0.7, 7.6), 0.0),
        (Vec2::new(-2.4, 2.2), Vec2::new(5.5, 0.45), -14.0),
        (Vec2::new(2.4, -0.4), Vec2::new(5.5, 0.45), 14.0),
        (Vec2::new(-2.0, -2.7), Vec2::new(4.8, 0.45), -10.0),
    ];

    for (pos, size, angle_deg) in static_boxes {
        let rot = Rot::from_degrees(angle_deg);
        commands.spawn((
            Mesh2d(meshes.add(Rectangle::new(size.x, size.y))),
            MeshMaterial2d(shelf_mat.clone()),
            Transform {
                translation: pos.extend(0.0),
                rotation: Quat::from(rot),
                ..default()
            },
            StaticBoxBundle {
                pos: Pos(pos),
                rot,
                collider: BoxCollider::from_size(size),
                restitution: Restitution(0.45),
                friction: Friction::coefficient(0.2),
                ..default()
            },
        ));
    }

    let radius = 0.22;
    let palette = vec![
        materials.add(Color::srgb(0.22, 0.80, 0.96)),
        materials.add(Color::srgb(0.98, 0.65, 0.24)),
        materials.add(Color::srgb(0.96, 0.40, 0.50)),
        materials.add(Color::srgb(0.36, 0.90, 0.66)),
    ];

    commands.insert_resource(MarbleSpawner {
        timer: Timer::from_seconds(0.07, TimerMode::Repeating),
        rng_state: 0xBEEF_CAFE_1234_5678,
        palette,
        mesh: meshes.add(Circle::new(radius)),
        radius,
    });
}

fn pour_marbles(
    mut commands: Commands,
    time: Res<Time>,
    mut spawner: ResMut<MarbleSpawner>,
    marbles: Query<Entity, With<DynamicBody>>,
) {
    spawner.timer.tick(time.delta());
    if !spawner.timer.just_finished() || marbles.iter().count() >= 220 {
        return;
    }

    let rx = next_unit_f32(&mut spawner.rng_state) - 0.5;
    let ry = next_unit_f32(&mut spawner.rng_state) - 0.5;
    let color_idx =
        (next_unit_f32(&mut spawner.rng_state) * spawner.palette.len() as f32) as usize
            % spawner.palette.len();

    let pos = Vec2::new(-3.6 + rx * 0.8, 5.4 + ry * 0.3);
    let vel = Vec2::new(1.1 + rx * 0.5, -0.5);
    let r = spawner.radius;

    commands.spawn((
        Mesh2d(spawner.mesh.clone()),
        MeshMaterial2d(spawner.palette[color_idx].clone()),
        Transform::from_translation(pos.extend(0.0)),
        ParticleBundle {
            collider: CircleCollider::new(r),
            restitution: Restitution(0.45),
            friction: Friction::coefficient(0.15),
            ..ParticleBundle::new_with_pos_and_vel(pos, vel)
        },
    ));
}

fn despawn_fallen_marbles(mut commands: Commands, query: Query<(Entity, &Pos), With<DynamicBody>>) {
    for (entity, pos) in &query {
        if pos.0.y < -15.0 {
            commands.entity(entity).despawn();
        }
    }
}
