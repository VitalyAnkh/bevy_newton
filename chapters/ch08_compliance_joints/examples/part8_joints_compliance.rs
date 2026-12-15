use bevy::prelude::*;
use my_xpbd::*;

fn main() {
    App::new()
        .insert_resource(ClearColor(Color::srgb(0.05, 0.07, 0.13)))
        .add_plugins((DefaultPlugins, NewtonPlugin, NewtonDebugPlugin))
        .insert_resource(DebugGizmoConfig {
            show_colliders: false,
            show_velocities: false,
            show_contacts: true,
            show_com_axes: false,
            show_aabbs: false,
            show_joints: true,
            ..default()
        })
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

    let anchor_mat = materials.add(Color::srgb(0.42, 0.48, 0.60));
    let pendulum_mat = materials.add(Color::srgb(0.22, 0.80, 0.96));
    let plank_mat = materials.add(Color::srgb(0.96, 0.66, 0.24));
    let weight_mat = materials.add(Color::srgb(0.96, 0.38, 0.46));

    let pivot_pos = Vec2::new(-6.2, 4.2);
    let mut prev_entity = commands
        .spawn((
            StaticBody,
            Pos(pivot_pos),
            CircleCollider::new(0.22),
            Mesh2d(meshes.add(Circle::new(0.22))),
            MeshMaterial2d(anchor_mat.clone()),
            Transform::from_translation(pivot_pos.extend(0.0)),
        ))
        .id();

    let link_len = 1.45;
    let bob_mesh = meshes.add(Circle::new(0.28));
    for i in 1..=3 {
        let bob_pos = pivot_pos + Vec2::new(link_len * (i as f32), 0.0);
        let bob = commands
            .spawn((
                Mesh2d(bob_mesh.clone()),
                MeshMaterial2d(pendulum_mat.clone()),
                DynamicCircleBuilder::new(0.28)
                    .pos(bob_pos)
                    .mass(1.2)
                    .restitution(0.4)
                    .build(),
            ))
            .id();

        commands.spawn((
            DistanceJoint::new(prev_entity, bob, link_len).with_damping(0.2),
            Compliance::RIGID,
        ));
        prev_entity = bob;
    }

    let left_post_pos = Vec2::new(-1.8, 0.5);
    let plank_count = 7usize;
    let plank_size = Vec2::new(1.05, 0.28);
    let gap = 0.18;
    let step_x = plank_size.x + gap;
    let right_post_pos = left_post_pos + Vec2::new((plank_count as f32 + 1.0) * step_x, 0.0);

    let post_mesh = meshes.add(Rectangle::new(0.5, 0.5));
    let left_post = commands
        .spawn((
            Mesh2d(post_mesh.clone()),
            MeshMaterial2d(anchor_mat.clone()),
            StaticBoxBuilder::from_wh(0.5, 0.5)
                .pos(left_post_pos)
                .build(),
        ))
        .id();
    let right_post = commands
        .spawn((
            Mesh2d(post_mesh),
            MeshMaterial2d(anchor_mat),
            StaticBoxBuilder::from_wh(0.5, 0.5)
                .pos(right_post_pos)
                .build(),
        ))
        .id();

    let plank_mesh = meshes.add(Rectangle::new(plank_size.x, plank_size.y));
    let half_w = plank_size.x * 0.5;
    let spring_compliance = Compliance::from_stiffness(450.0);

    let mut prev_node = left_post;
    let mut prev_right_anchor = Vec2::new(0.25, 0.0);

    for i in 0..plank_count {
        let p_pos = left_post_pos + Vec2::new(((i + 1) as f32) * step_x, 0.0);
        let plank = commands
            .spawn((
                Mesh2d(plank_mesh.clone()),
                MeshMaterial2d(plank_mat.clone()),
                DynamicBoxBuilder::new(plank_size)
                    .pos(p_pos)
                    .mass(0.9)
                    .restitution(0.15)
                    .friction_coeff(0.7)
                    .build(),
            ))
            .id();

        commands.spawn((
            DistanceJoint::new(prev_node, plank, gap)
                .with_anchors(prev_right_anchor, Vec2::new(-half_w, 0.0))
                .with_damping(2.5),
            spring_compliance,
        ));

        prev_node = plank;
        prev_right_anchor = Vec2::new(half_w, 0.0);
    }

    commands.spawn((
        DistanceJoint::new(prev_node, right_post, gap)
            .with_anchors(prev_right_anchor, Vec2::new(-0.25, 0.0))
            .with_damping(2.5),
        spring_compliance,
    ));

    for (x, y, r) in [(2.2, 4.0, 0.42), (4.4, 5.4, 0.50)] {
        commands.spawn((
            Mesh2d(meshes.add(Circle::new(r))),
            MeshMaterial2d(weight_mat.clone()),
            DynamicCircleBuilder::new(r)
                .pos(Vec2::new(x, y))
                .mass(2.4)
                .restitution(0.25)
                .friction_coeff(0.6)
                .build(),
        ));
    }
}
