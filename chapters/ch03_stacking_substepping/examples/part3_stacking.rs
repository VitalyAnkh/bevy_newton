use bevy::prelude::*;
use my_xpbd::*;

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

    let floor_size = Vec2::new(16.0, 1.0);
    let floor_pos = Vec2::new(0.0, -5.0);
    commands.spawn((
        Mesh2d(meshes.add(Rectangle::new(floor_size.x, floor_size.y))),
        MeshMaterial2d(materials.add(Color::srgb(0.24, 0.29, 0.38))),
        Transform::from_translation(floor_pos.extend(0.0)),
        StaticBoxBundle {
            pos: Pos(floor_pos),
            collider: BoxCollider::from_size(floor_size),
            restitution: Restitution::ZERO,
            ..default()
        },
    ));

    let radius = 0.28;
    let ball_mesh = meshes.add(Circle::new(radius));
    let rail_mat = materials.add(Color::srgb(0.20, 0.25, 0.33));
    let rail_mesh = meshes.add(Rectangle::new(0.14, 6.2));

    for col in 0..4 {
        let cx = -3.0 + (col as f32) * 2.0;
        for side in [-1.0f32, 1.0] {
            let rail_pos = Vec2::new(cx + side * (radius + 0.08), -1.4);
            commands.spawn((
                Mesh2d(rail_mesh.clone()),
                MeshMaterial2d(rail_mat.clone()),
                Transform::from_translation(rail_pos.extend(0.0)),
                StaticBoxBundle {
                    pos: Pos(rail_pos),
                    collider: BoxCollider::new(0.14, 6.2),
                    restitution: Restitution::ZERO,
                    ..default()
                },
            ));
        }

        for row in 0..10 {
            let y = -4.5 + radius + (row as f32) * (2.0 * radius);
            let t = row as f32 / 9.0;
            let color = Color::srgb(0.98, 0.45 + 0.45 * t, 0.25);
            let pos = Vec2::new(cx, y);
            commands.spawn((
                Mesh2d(ball_mesh.clone()),
                MeshMaterial2d(materials.add(color)),
                Transform::from_translation(pos.extend(0.0)),
                ParticleBundle {
                    collider: CircleCollider::new(radius),
                    restitution: Restitution::ZERO,
                    ..ParticleBundle::new_with_pos_and_vel(pos, Vec2::ZERO)
                },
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
