//! Chapter 07 — Static & Dynamic Coulomb Friction
//!
//! Compares three parallel 25° inclined ramps (`tan 25° ≈ 0.466`):
//! 1. Top ramp (`μ = 0.0`, icy blue): block slides freely down at `g sin 25°`; ball slides without rolling!
//! 2. Middle ramp (`μ = 0.25`, brushed metal): block slides at reduced acceleration `g(sin 25° - μ cos 25°)`;
//!    friction torque spins up the rolling ball!
//! 3. Bottom ramp (`μ = 0.80 > tan 25°`, rubberized grip): Coulomb static friction cone (`|Δλ_t| <= μ_s λ_n`)
//!    locks a 2-box angled stack completely motionless with zero creep!
//!
//! Run with: `cargo run --example part7_friction`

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
            scale: 0.022,
            ..OrthographicProjection::default_2d()
        }),
    ));

    let slope_deg = -25.0f32;
    let rot = Rot::from_degrees(slope_deg);
    let ramp_size = Vec2::new(11.0, 0.5);
    let ramp_mesh = meshes.add(Rectangle::new(ramp_size.x, ramp_size.y));

    let lanes = [
        (
            3.6f32,
            0.0f32,
            Color::srgb(0.32, 0.68, 0.95),
            Color::srgb(0.72, 0.90, 1.0),
        ),
        (
            0.0f32,
            0.25f32,
            Color::srgb(0.45, 0.52, 0.62),
            Color::srgb(0.98, 0.72, 0.24),
        ),
        (
            -3.6f32,
            0.80f32,
            Color::srgb(0.28, 0.58, 0.42),
            Color::srgb(0.96, 0.44, 0.36),
        ),
    ];

    let normal = rot.rotate_vec(Vec2::Y);
    let tangent = rot.rotate_vec(Vec2::X);
    let block_size = Vec2::new(0.95, 0.55);
    let block_mesh = meshes.add(Rectangle::new(block_size.x, block_size.y));

    for (center_y, mu, ramp_color, body_color) in lanes {
        let ramp_center = Vec2::new(-0.5, center_y);
        commands.spawn((
            Mesh2d(ramp_mesh.clone()),
            MeshMaterial2d(materials.add(ramp_color)),
            Transform {
                translation: ramp_center.extend(0.0),
                rotation: Quat::from(rot),
                ..default()
            },
            StaticBoxBuilder::new(ramp_size)
                .pos(ramp_center)
                .rot(rot)
                .restitution(0.0)
                .friction_coeff(mu)
                .build(),
        ));

        // Block resting near top of the ramp
        let block_pos =
            ramp_center - tangent * 3.2 + normal * (ramp_size.y * 0.5 + block_size.y * 0.5);
        let body_mat = materials.add(body_color);
        commands.spawn((
            Mesh2d(block_mesh.clone()),
            MeshMaterial2d(body_mat.clone()),
            Transform {
                translation: block_pos.extend(0.0),
                rotation: Quat::from(rot),
                ..default()
            },
            DynamicBoxBuilder::new(block_size)
                .pos(block_pos)
                .rot(rot)
                .restitution(0.0)
                .friction_coeff(mu)
                .build(),
        ));

        if mu >= 0.7 {
            // Stack a second angled block right on top of the high-grip block!
            let top_block_pos = block_pos + normal * block_size.y;
            commands.spawn((
                Mesh2d(block_mesh.clone()),
                MeshMaterial2d(body_mat),
                Transform {
                    translation: top_block_pos.extend(0.0),
                    rotation: Quat::from(rot),
                    ..default()
                },
                DynamicBoxBuilder::new(block_size)
                    .pos(top_block_pos)
                    .rot(rot)
                    .restitution(0.0)
                    .friction_coeff(mu)
                    .build(),
            ));
        } else {
            // Spawn a sphere ahead of the block to contrast frictionless skidding vs rolling torque
            let r = 0.3;
            let ball_pos = ramp_center - tangent * 1.4 + normal * (ramp_size.y * 0.5 + r);
            commands.spawn((
                Mesh2d(meshes.add(Circle::new(r))),
                MeshMaterial2d(body_mat),
                Transform::from_translation(ball_pos.extend(0.0)),
                DynamicCircleBuilder::new(r)
                    .pos(ball_pos)
                    .restitution(0.0)
                    .friction_coeff(mu)
                    .build(),
            ));
        }
    }

    commands.spawn((
        Text::new(
            "25 deg Inclined Ramps (tan 25 deg = 0.466)\n\
             Top:    mu = 0.00 (Icy — fast slide, zero ball spin)\n\
             Middle: mu = 0.25 (Metal — damped kinetic slide + rolling ball)\n\
             Bottom: mu = 0.80 (Rubber — static friction locks 2-box angled stack!)",
        ),
        TextFont {
            font_size: FontSize::Px(15.0),
            ..default()
        },
        Node {
            position_type: PositionType::Absolute,
            top: px(12),
            left: px(12),
            ..default()
        },
    ));
}
