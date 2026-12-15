use bevy::prelude::*;
use my_xpbd::*;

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

    let small = meshes.add(Circle::new(0.5));
    let heavy = meshes.add(Circle::new(0.75));
    let cyan = materials.add(Color::srgb(0.20, 0.78, 0.96));
    let amber = materials.add(Color::srgb(0.98, 0.68, 0.22));
    let coral = materials.add(Color::srgb(0.96, 0.38, 0.44));
    let mint = materials.add(Color::srgb(0.32, 0.88, 0.62));

    commands.spawn((
        Mesh2d(small.clone()),
        MeshMaterial2d(cyan.clone()),
        ParticleBundle {
            restitution: Restitution::PERFECT,
            ..ParticleBundle::new_with_pos_and_vel(Vec2::new(-4.5, 3.0), Vec2::new(2.5, 0.0))
        },
    ));
    commands.spawn((
        Mesh2d(small.clone()),
        MeshMaterial2d(amber),
        ParticleBundle {
            restitution: Restitution::PERFECT,
            ..ParticleBundle::new_with_pos_and_vel(Vec2::new(4.5, 3.0), Vec2::new(-2.5, 0.0))
        },
    ));

    commands.spawn((
        Mesh2d(heavy),
        MeshMaterial2d(coral),
        ParticleBundle {
            mass: Mass(3.0),
            collider: CircleCollider::new(0.75),
            restitution: Restitution::PERFECT,
            ..ParticleBundle::new_with_pos_and_vel(Vec2::new(-4.5, 0.0), Vec2::new(2.2, 0.0))
        },
    ));
    commands.spawn((
        Mesh2d(small.clone()),
        MeshMaterial2d(cyan),
        ParticleBundle {
            restitution: Restitution::PERFECT,
            ..ParticleBundle::new_with_pos_and_vel(Vec2::new(4.5, 0.0), Vec2::new(-2.2, 0.0))
        },
    ));

    commands.spawn((
        Mesh2d(small.clone()),
        MeshMaterial2d(mint.clone()),
        ParticleBundle {
            restitution: Restitution::ZERO,
            ..ParticleBundle::new_with_pos_and_vel(Vec2::new(-4.5, -3.0), Vec2::new(2.5, 0.0))
        },
    ));
    commands.spawn((
        Mesh2d(small),
        MeshMaterial2d(mint),
        ParticleBundle {
            restitution: Restitution::ZERO,
            ..ParticleBundle::new_with_pos_and_vel(Vec2::new(4.5, -3.0), Vec2::new(-1.5, 0.0))
        },
    ));
}
