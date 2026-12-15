//! Chapter 04 — Dynamic Boxes (Mixed Crate & Marble Pour)
//!
//! Demonstrates unified narrowphase dispatch (`Circle-Circle`, `Circle-Box`, `Box-Box` SAT)
//! by pouring both dynamic crates and spheres onto angled funnels and a basin floor.
//!
//! Run with: `cargo run --example part4_dynamic_boxes`

use bevy::prelude::*;
use bevy_newton::*;

#[derive(Resource)]
struct MixedPourSpawner {
    timer: Timer,
    rng: u64,
    count: u32,
    ball_mesh: Handle<Mesh>,
    box_mesh: Handle<Mesh>,
    ball_mat: Handle<ColorMaterial>,
    box_mat: Handle<ColorMaterial>,
}

fn next_rand(state: &mut u64) -> f32 {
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
        .add_systems(Update, (spawn_mixed_bodies, despawn_offscreen))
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

    let wall_mat = materials.add(Color::srgb(0.23, 0.29, 0.39));

    let platforms = [
        (Vec2::new(0.0, -5.2), Vec2::new(15.0, 0.9), 0.0),
        (Vec2::new(-7.2, -1.5), Vec2::new(0.8, 8.0), 0.0),
        (Vec2::new(7.2, -1.5), Vec2::new(0.8, 8.0), 0.0),
        (Vec2::new(-3.4, 1.5), Vec2::new(4.8, 0.45), -18.0),
        (Vec2::new(3.4, 0.8), Vec2::new(4.8, 0.45), 18.0),
    ];

    for (pos, size, deg) in platforms {
        let rot = Rot::from_degrees(deg);
        commands.spawn((
            Mesh2d(meshes.add(Rectangle::new(size.x, size.y))),
            MeshMaterial2d(wall_mat.clone()),
            Transform {
                translation: pos.extend(0.0),
                rotation: Quat::from(rot),
                ..default()
            },
            StaticBoxBuilder::new(size)
                .pos(pos)
                .rot(rot)
                .restitution(0.25)
                .friction_coeff(0.45)
                .build(),
        ));
    }

    commands.insert_resource(MixedPourSpawner {
        timer: Timer::from_seconds(0.14, TimerMode::Repeating),
        rng: 0x1234_5678_9ABC_DEF0,
        count: 0,
        ball_mesh: meshes.add(Circle::new(0.32)),
        box_mesh: meshes.add(Rectangle::new(0.65, 0.65)),
        ball_mat: materials.add(Color::srgb(0.22, 0.80, 0.96)),
        box_mat: materials.add(Color::srgb(0.98, 0.64, 0.22)),
    });
}

fn spawn_mixed_bodies(
    mut commands: Commands,
    time: Res<Time>,
    mut spawner: ResMut<MixedPourSpawner>,
    active: Query<Entity, With<DynamicBody>>,
) {
    spawner.timer.tick(time.delta());
    if !spawner.timer.just_finished() || active.iter().count() >= 140 {
        return;
    }

    let rx = (next_rand(&mut spawner.rng) - 0.5) * 4.5;
    let vx = (next_rand(&mut spawner.rng) - 0.5) * 1.6;
    let pos = Vec2::new(rx, 5.5);
    let vel = Vec2::new(vx, -0.6);
    spawner.count += 1;

    if spawner.count.is_multiple_of(2) {
        commands.spawn((
            Mesh2d(spawner.box_mesh.clone()),
            MeshMaterial2d(spawner.box_mat.clone()),
            Transform::from_translation(pos.extend(0.0)),
            DynamicBoxBundle {
                collider: BoxCollider::new(0.65, 0.65),
                restitution: Restitution(0.2),
                friction: Friction::coefficient(0.45),
                ..DynamicBoxBundle::new_with_pos_and_vel(pos, vel)
            },
        ));
    } else {
        commands.spawn((
            Mesh2d(spawner.ball_mesh.clone()),
            MeshMaterial2d(spawner.ball_mat.clone()),
            Transform::from_translation(pos.extend(0.0)),
            ParticleBundle {
                collider: CircleCollider::new(0.32),
                restitution: Restitution(0.4),
                friction: Friction::coefficient(0.3),
                ..ParticleBundle::new_with_pos_and_vel(pos, vel)
            },
        ));
    }
}

fn despawn_offscreen(mut commands: Commands, query: Query<(Entity, &Pos), With<DynamicBody>>) {
    for (entity, pos) in &query {
        if pos.0.y < -15.0 {
            commands.entity(entity).despawn();
        }
    }
}
