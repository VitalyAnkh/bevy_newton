//! Chapter 06 — Interactive Physics Debugger, Pause/Single-Step & JSON Snapshots
//!
//! Attaches `NewtonDebugPlugin` alongside `NewtonPlugin` for full live inspection:
//! - `[Space]`         Pause / Resume `FixedUpdate` solver while keeping camera & gizmos live
//! - `[S]` / `[->]`    Single-step exactly 1 fixed physics frame (12 substeps)
//! - `[K]` / `[F5]`    Save deterministic JSON world snapshot (`/tmp/bevy_newton_snapshot.json`)
//! - `[L]` / `[F9]`    Restore saved JSON world snapshot
//! - `[1..4]`          Toggle collider outlines, velocity vectors, contact normals, AABBs
//! - `LMB / RMB Drag`  Slingshot-fling new dynamic balls or boxes into the scene!
//!
//! Run with: `cargo run --example part6_debugging`

use bevy::prelude::*;
use bevy_newton::*;

fn main() {
    App::new()
        .insert_resource(ClearColor(Color::srgb(0.05, 0.07, 0.12)))
        .add_plugins((DefaultPlugins, NewtonPlugin, NewtonDebugPlugin))
        .add_systems(Startup, setup_sandbox)
        .run();
}

fn setup_sandbox(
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

    let floor_mat = materials.add(Color::srgb(0.18, 0.22, 0.30));

    // Arena floor, side bumpers, and center wedge
    for (pos, size, deg) in [
        (Vec2::new(0.0, -5.0), Vec2::new(18.0, 0.9), 0.0),
        (Vec2::new(-8.6, -1.2), Vec2::new(0.8, 8.4), 0.0),
        (Vec2::new(8.6, -1.2), Vec2::new(0.8, 8.4), 0.0),
        (Vec2::new(-3.2, -1.8), Vec2::new(3.8, 0.4), -16.0),
    ] {
        let rot = Rot::from_degrees(deg);
        commands.spawn((
            Mesh2d(meshes.add(Rectangle::new(size.x, size.y))),
            MeshMaterial2d(floor_mat.clone()),
            Transform {
                translation: pos.extend(0.0),
                rotation: Quat::from(rot),
                ..default()
            },
            StaticBoxBuilder::new(size)
                .pos(pos)
                .rot(rot)
                .restitution(0.35)
                .friction_coeff(0.55)
                .build(),
        ));
    }

    // Target 4-layer crate tower on the right
    let box_size = Vec2::new(1.0, 0.65);
    let box_mesh = meshes.add(Rectangle::new(box_size.x, box_size.y));
    for row in 0..5 {
        let y = -4.55 + box_size.y * 0.5 + (row as f32) * box_size.y;
        let color = Color::srgb(0.22, 0.45 + 0.09 * (row as f32), 0.78);
        commands.spawn((
            Mesh2d(box_mesh.clone()),
            MeshMaterial2d(materials.add(color)),
            DynamicBoxBuilder::new(box_size)
                .pos(Vec2::new(3.5, y))
                .restitution(0.15)
                .friction_coeff(0.65)
                .build(),
        ));
    }

    // Incoming wrecker ball aimed at the crate tower
    let ball_r = 0.5;
    commands.spawn((
        Mesh2d(meshes.add(Circle::new(ball_r))),
        MeshMaterial2d(materials.add(Color::srgb(0.95, 0.36, 0.44))),
        DynamicCircleBuilder::new(ball_r)
            .pos(Vec2::new(-5.0, 2.2))
            .vel(Vec2::new(6.8, 1.2))
            .mass(2.5)
            .restitution(0.5)
            .friction_coeff(0.4)
            .build(),
    ));
}
