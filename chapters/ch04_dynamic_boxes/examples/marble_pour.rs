use bevy::prelude::*;
use my_xpbd::*;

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
    let static_boxes = [
        (Vec2::new(0.0, -5.2), Vec2::new(14.0, 0.8)),
        (Vec2::new(-6.8, -1.8), Vec2::new(0.7, 7.6)),
        (Vec2::new(6.8, -1.8), Vec2::new(0.7, 7.6)),
        (Vec2::new(-2.4, 2.2), Vec2::new(5.5, 0.45)),
        (Vec2::new(2.4, -0.4), Vec2::new(5.5, 0.45)),
        (Vec2::new(-2.0, -2.7), Vec2::new(4.8, 0.45)),
    ];

    for (pos, size) in static_boxes {
        commands.spawn((
            Mesh2d(meshes.add(Rectangle::new(size.x, size.y))),
            MeshMaterial2d(shelf_mat.clone()),
            Transform::from_translation(pos.extend(0.0)),
            StaticBoxBundle {
                pos: Pos(pos),
                collider: BoxCollider::from_size(size),
                restitution: Restitution(0.45),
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
    marbles: Query<Entity, (With<Pos>, Without<StaticBody>)>,
) {
    spawner.timer.tick(time.delta());
    if !spawner.timer.just_finished() || marbles.iter().count() >= 180 {
        return;
    }

    let rx = next_unit_f32(&mut spawner.rng_state) - 0.5;
    let ry = next_unit_f32(&mut spawner.rng_state) - 0.5;
    let color_idx =
        (next_unit_f32(&mut spawner.rng_state) * spawner.palette.len() as f32) as usize
            % spawner.palette.len();

    let pos = Vec2::new(-3.6 + rx * 0.8, 5.4 + ry * 0.3);
    let vel = Vec2::new(2.2 + rx * 0.8, -0.5);

    commands.spawn((
        Mesh2d(spawner.mesh.clone()),
        MeshMaterial2d(spawner.palette[color_idx].clone()),
        Transform::from_translation(pos.extend(0.0)),
        ParticleBundle {
            collider: CircleCollider::new(spawner.radius),
            restitution: Restitution(0.45),
            ..ParticleBundle::new_with_pos_and_vel(pos, vel)
        },
    ));
}

fn despawn_fallen_marbles(
    mut commands: Commands,
    query: Query<(Entity, &Pos), Without<StaticBody>>,
) {
    for (entity, pos) in &query {
        if pos.0.y < -15.0 {
            commands.entity(entity).despawn();
        }
    }
}
