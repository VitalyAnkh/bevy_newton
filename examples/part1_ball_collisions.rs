//! Chapter 01 — Ball Collisions (Elastic, Inelastic & Unequal Masses)
//!
//! Demonstrates three parallel zero-gravity collision lanes:
//! - Top lane: equal masses (`1 kg` vs `1 kg`), perfectly elastic (`e = 1.0`) — velocities swap cleanly.
//! - Middle lane: heavy vs light (`3 kg` vs `1 kg`), perfectly elastic (`e = 1.0`) — momentum transfer.
//! - Bottom lane: equal masses (`1 kg` vs `1 kg`), perfectly inelastic (`e = 0.0`) — zero bounce.
//!
//! Run with: `cargo run --example part1_ball_collisions`

use bevy::prelude::*;
use bevy_newton::*;

fn main() {
    App::new()
        .insert_resource(ClearColor(Color::srgb(0.06, 0.08, 0.13)))
        .add_plugins((DefaultPlugins, NewtonPlugin))
        .insert_resource(Gravity(Vec2::ZERO))
        .add_systems(Startup, setup)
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

    let ball_small = meshes.add(Circle::new(0.5));
    let ball_heavy = meshes.add(Circle::new(0.75));

    let cyan = materials.add(Color::srgb(0.20, 0.78, 0.96));
    let amber = materials.add(Color::srgb(0.98, 0.68, 0.22));
    let coral = materials.add(Color::srgb(0.96, 0.38, 0.44));
    let mint = materials.add(Color::srgb(0.32, 0.88, 0.62));

    // Lane 1 (y = +3.0): Equal mass (1 kg vs 1 kg), perfectly elastic (e = 1.0)
    commands.spawn((
        Mesh2d(ball_small.clone()),
        MeshMaterial2d(cyan.clone()),
        ParticleBundle {
            restitution: Restitution::PERFECT,
            friction: Friction::ZERO,
            ..ParticleBundle::new_with_pos_and_vel(Vec2::new(-4.5, 3.0), Vec2::new(2.5, 0.0))
        },
    ));
    commands.spawn((
        Mesh2d(ball_small.clone()),
        MeshMaterial2d(amber.clone()),
        ParticleBundle {
            restitution: Restitution::PERFECT,
            friction: Friction::ZERO,
            ..ParticleBundle::new_with_pos_and_vel(Vec2::new(4.5, 3.0), Vec2::new(-2.5, 0.0))
        },
    ));

    // Lane 2 (y = 0.0): Unequal mass (3 kg vs 1 kg), perfectly elastic (e = 1.0)
    commands.spawn((
        Mesh2d(ball_heavy),
        MeshMaterial2d(coral),
        ParticleBundle {
            mass: Mass(3.0),
            collider: CircleCollider::new(0.75),
            restitution: Restitution::PERFECT,
            friction: Friction::ZERO,
            ..ParticleBundle::new_with_pos_and_vel(Vec2::new(-4.5, 0.0), Vec2::new(2.2, 0.0))
        },
    ));
    commands.spawn((
        Mesh2d(ball_small.clone()),
        MeshMaterial2d(cyan),
        ParticleBundle {
            mass: Mass(1.0),
            restitution: Restitution::PERFECT,
            friction: Friction::ZERO,
            ..ParticleBundle::new_with_pos_and_vel(Vec2::new(4.5, 0.0), Vec2::new(-2.2, 0.0))
        },
    ));

    // Lane 3 (y = -3.0): Perfectly inelastic (e = 0.0) — balls meet and stop dead without bouncing
    commands.spawn((
        Mesh2d(ball_small.clone()),
        MeshMaterial2d(mint.clone()),
        ParticleBundle {
            restitution: Restitution::ZERO,
            friction: Friction::ZERO,
            ..ParticleBundle::new_with_pos_and_vel(Vec2::new(-4.5, -3.0), Vec2::new(2.5, 0.0))
        },
    ));
    commands.spawn((
        Mesh2d(ball_small),
        MeshMaterial2d(mint),
        ParticleBundle {
            restitution: Restitution::ZERO,
            friction: Friction::ZERO,
            ..ParticleBundle::new_with_pos_and_vel(Vec2::new(4.5, -3.0), Vec2::new(-1.5, 0.0))
        },
    ));
}
