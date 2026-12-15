//! Chapter 05 — 2D Rotational Physics (`Rot { cos, sin }`), Torque & Body Builders
//!
//! Demonstrates:
//! 1. Off-center sphere impacts striking the corners of rectangular beams, transferring linear
//!    momentum into angular spin via generalized inverse mass `w + (r × n)² / I`.
//! 2. Pre-rotated tumbling boxes tipping naturally over platform ledges using `DynamicBoxBuilder`
//!    and Bevy 0.20 Required Components (`DynamicBody`, `StaticBody`).
//!
//! Run with: `cargo run --example part5_spinning`

use bevy::prelude::*;
use bevy_newton::*;

fn main() {
    App::new()
        .insert_resource(ClearColor(Color::srgb(0.05, 0.07, 0.13)))
        .add_plugins((DefaultPlugins, NewtonPlugin))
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

    let slate = materials.add(Color::srgb(0.24, 0.29, 0.39));
    let amber = materials.add(Color::srgb(0.98, 0.66, 0.22));
    let coral = materials.add(Color::srgb(0.96, 0.38, 0.46));
    let cyan = materials.add(Color::srgb(0.20, 0.80, 0.96));

    // Static floor & stepped ledges (using Bevy 0.20 Required Components on `StaticBody`!)
    for (pos, size, deg) in [
        (Vec2::new(0.0, -5.2), Vec2::new(18.0, 0.9), 0.0),
        (Vec2::new(-3.6, -1.2), Vec2::new(3.6, 0.4), -12.0),
        (Vec2::new(3.2, -2.4), Vec2::new(3.8, 0.4), 10.0),
    ] {
        let rot = Rot::from_degrees(deg);
        commands.spawn((
            StaticBody,
            Pos(pos),
            rot,
            BoxCollider::from_size(size),
            Restitution(0.25),
            Friction::coefficient(0.5),
            Mesh2d(meshes.add(Rectangle::new(size.x, size.y))),
            MeshMaterial2d(slate.clone()),
            Transform {
                translation: pos.extend(0.0),
                rotation: Quat::from(rot),
                ..default()
            },
        ));
    }

    // Floating 2.0m x 0.8m beam struck off-center at its top-right corner by a fast projectile ball
    let beam_size = Vec2::new(2.4, 0.7);
    commands.spawn((
        Mesh2d(meshes.add(Rectangle::new(beam_size.x, beam_size.y))),
        MeshMaterial2d(amber.clone()),
        DynamicBoxBuilder::new(beam_size)
            .pos(Vec2::new(0.0, 2.8))
            .mass(2.0)
            .restitution(0.75)
            .friction_coeff(0.3)
            .build(),
    ));

    // Fast 1 kg projectile sphere aimed squarely at the right end of the beam (`x = +1.0`)
    commands.spawn((
        Mesh2d(meshes.add(Circle::new(0.35))),
        MeshMaterial2d(coral),
        DynamicCircleBuilder::new(0.35)
            .pos(Vec2::new(1.05, 5.4))
            .vel(Vec2::new(0.0, -7.5))
            .mass(1.0)
            .restitution(0.8)
            .friction_coeff(0.3)
            .build(),
    ));

    // Tumbling rotated crates overhanging the angled ledges so corner torques tip them over
    let crate_size = Vec2::new(1.1, 0.7);
    let crate_mesh = meshes.add(Rectangle::new(crate_size.x, crate_size.y));
    for (i, (pos, angle_deg, spin)) in [
        (Vec2::new(-4.8, 2.5), 28.0, -2.2),
        (Vec2::new(-2.1, 3.8), -35.0, 2.8),
        (Vec2::new(2.0, 1.8), 42.0, -1.8),
        (Vec2::new(4.6, 3.4), -22.0, 3.1),
    ]
    .into_iter()
    .enumerate()
    {
        let mat = if i % 2 == 0 {
            cyan.clone()
        } else {
            amber.clone()
        };
        let rot = Rot::from_degrees(angle_deg);
        commands.spawn((
            Mesh2d(crate_mesh.clone()),
            MeshMaterial2d(mat),
            Transform {
                translation: pos.extend(0.0),
                rotation: Quat::from(rot),
                ..default()
            },
            DynamicBoxBuilder::new(crate_size)
                .pos(pos)
                .rot(rot)
                .ang_vel(spin)
                .restitution(0.3)
                .friction_coeff(0.5)
                .build(),
        ));
    }
}
