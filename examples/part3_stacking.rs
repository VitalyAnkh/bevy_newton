//! Chapter 03 — Stacking & XPBD Substepping
//!
//! Builds tall vertical towers of balls and boxes on a static floor.
//! Press `[Up]` / `[Down]` at runtime to adjust `SubstepCount` (e.g. `1` vs `12` substeps)
//! and observe how substepping eliminates compression squish and stacking jitter.
//!
//! Run with: `cargo run --example part3_stacking`

use bevy::prelude::*;
use bevy_newton::*;

#[derive(Component)]
struct SubstepBanner;

fn main() {
    App::new()
        .insert_resource(ClearColor(Color::srgb(0.06, 0.08, 0.14)))
        .add_plugins((DefaultPlugins, NewtonPlugin))
        .insert_resource(SubstepCount(12))
        .add_systems(Startup, setup)
        .add_systems(Update, control_substeps)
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

    // Wide rigid floor
    commands.spawn((
        Mesh2d(meshes.add(Rectangle::new(18.0, 1.0))),
        MeshMaterial2d(materials.add(Color::srgb(0.24, 0.29, 0.38))),
        StaticBoxBuilder::from_wh(18.0, 1.0)
            .pos(Vec2::new(0.0, -5.0))
            .restitution(0.05)
            .friction_coeff(0.8)
            .build(),
    ));

    // Left: 3 columns of 10 stacked boxes
    let box_size = Vec2::new(0.85, 0.55);
    let box_mesh = meshes.add(Rectangle::new(box_size.x, box_size.y));
    for col in 0..3 {
        for row in 0..10 {
            let x = -4.5 + (col as f32) * 1.35;
            let y = -4.5 + box_size.y * 0.5 + (row as f32) * box_size.y;
            let t = row as f32 / 9.0;
            let color = Color::srgb(0.20 + 0.72 * t, 0.76 - 0.30 * t, 0.94 - 0.55 * t);
            commands.spawn((
                Mesh2d(box_mesh.clone()),
                MeshMaterial2d(materials.add(color)),
                DynamicBoxBuilder::new(box_size)
                    .pos(Vec2::new(x, y))
                    .restitution(0.0)
                    .friction_coeff(0.8)
                    .build(),
            ));
        }
    }

    // Right: 3 vertical columns of 10 balls confined between guide rails
    let radius = 0.28;
    let ball_mesh = meshes.add(Circle::new(radius));
    let rail_mat = materials.add(Color::srgb(0.20, 0.25, 0.33));
    for col in 0..3 {
        let cx = 2.0 + (col as f32) * 1.5;
        for side in [-1.0f32, 1.0] {
            commands.spawn((
                Mesh2d(meshes.add(Rectangle::new(0.14, 6.2))),
                MeshMaterial2d(rail_mat.clone()),
                StaticBoxBuilder::from_wh(0.14, 6.2)
                    .pos(Vec2::new(cx + side * (radius + 0.08), -1.4))
                    .restitution(0.0)
                    .friction_coeff(0.0)
                    .build(),
            ));
        }

        for row in 0..10 {
            let y = -4.5 + radius + (row as f32) * (2.0 * radius);
            let t = row as f32 / 9.0;
            let color = Color::srgb(0.98, 0.45 + 0.45 * t, 0.25);
            commands.spawn((
                Mesh2d(ball_mesh.clone()),
                MeshMaterial2d(materials.add(color)),
                DynamicCircleBuilder::new(radius)
                    .pos(Vec2::new(cx, y))
                    .restitution(0.0)
                    .friction_coeff(0.1)
                    .build(),
            ));
        }
    }

    commands.spawn((
        SubstepBanner,
        Text::new("Substeps: 12  (Press [Up] / [Down] to change SubstepCount)"),
        TextFont {
            font_size: FontSize::Px(16.0),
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

fn control_substeps(
    keys: Res<ButtonInput<KeyCode>>,
    mut substeps: ResMut<SubstepCount>,
    mut label: Query<&mut Text, With<SubstepBanner>>,
) {
    let mut changed = false;
    if keys.just_pressed(KeyCode::ArrowUp) {
        substeps.0 = (substeps.0 + 1).min(32);
        changed = true;
    }
    if keys.just_pressed(KeyCode::ArrowDown) {
        substeps.0 = substeps.0.saturating_sub(1).max(1);
        changed = true;
    }
    if changed
        && let Ok(mut text) = label.single_mut()
    {
        **text = format!(
            "Substeps: {}  (sub_dt = {:.5} s) — Press [Up] / [Down] to compare!",
            substeps.count(),
            substeps.sub_dt(DELTA_TIME)
        );
    }
}
