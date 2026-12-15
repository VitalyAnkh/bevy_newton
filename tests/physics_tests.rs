//! Headless integration tests verifying all 8 parts of `bevy_newton`'s 2D XPBD physics engine.

use bevy::prelude::*;
use bevy_newton::*;

fn headless_app() -> App {
    let mut app = App::new();
    app.add_plugins(NewtonPlugin);
    app
}

fn step_fixed(app: &mut App, steps: usize) {
    for _ in 0..steps {
        app.world_mut().run_schedule(FixedUpdate);
    }
}

#[test]
fn part1_freefall_kinematics_accuracy() {
    let mut app = headless_app();
    let ball = app
        .world_mut()
        .spawn(ParticleBundle::new_with_pos_and_vel(
            Vec2::new(0.0, 10.0),
            Vec2::new(2.0, 0.0),
        ))
        .id();

    // Advance 60 fixed ticks = 1.0 second (`g = -9.81 m/s²`)
    step_fixed(&mut app, 60);

    let pos = app.world().get::<Pos>(ball).unwrap().0;
    let vel = app.world().get::<Vel>(ball).unwrap().0;

    // Analytical: x(1) = 2.0, y(1) = 10.0 - 0.5 * 9.81 * 1² = 5.095, vy(1) = -9.81
    assert!((pos.x - 2.0).abs() < 1e-3, "pos.x = {}", pos.x);
    assert!((pos.y - 5.095).abs() < 2e-2, "pos.y = {}", pos.y);
    assert!((vel.x - 2.0).abs() < 1e-3, "vel.x = {}", vel.x);
    assert!((vel.y - (-9.81)).abs() < 2e-2, "vel.y = {}", vel.y);
}

#[test]
fn part1_elastic_collision_conserves_momentum_and_energy() {
    let mut app = headless_app();
    app.insert_resource(Gravity(Vec2::ZERO));

    let m1 = 3.0f32;
    let m2 = 1.0f32;
    let v1_init = Vec2::new(2.0, 0.0);
    let v2_init = Vec2::new(-2.0, 0.0);

    let b1 = app
        .world_mut()
        .spawn(ParticleBundle {
            mass: Mass(m1),
            restitution: Restitution::PERFECT,
            friction: Friction::ZERO,
            ..ParticleBundle::new_with_pos_and_vel(Vec2::new(-1.5, 0.0), v1_init)
        })
        .id();
    let b2 = app
        .world_mut()
        .spawn(ParticleBundle {
            mass: Mass(m2),
            restitution: Restitution::PERFECT,
            friction: Friction::ZERO,
            ..ParticleBundle::new_with_pos_and_vel(Vec2::new(1.5, 0.0), v2_init)
        })
        .id();

    let p_before = m1 * v1_init + m2 * v2_init;
    let ke_before = 0.5 * m1 * v1_init.length_squared() + 0.5 * m2 * v2_init.length_squared();

    // Collide and separate completely over 1.0 s
    step_fixed(&mut app, 60);

    let v1_after = app.world().get::<Vel>(b1).unwrap().0;
    let v2_after = app.world().get::<Vel>(b2).unwrap().0;

    // 1D elastic analytical solution:
    // v1' = ((m1 - m2) v1 + 2 m2 v2) / (m1 + m2) = (4 - 4) / 4 = 0.0
    // v2' = ((m2 - m1) v2 + 2 m1 v1) / (m1 + m2) = (4 + 12) / 4 = +4.0
    let p_after = m1 * v1_after + m2 * v2_after;
    let ke_after = 0.5 * m1 * v1_after.length_squared() + 0.5 * m2 * v2_after.length_squared();

    assert!(
        (p_after - p_before).length() < 1e-3,
        "Momentum mismatch: before={p_before:?}, after={p_after:?}"
    );
    assert!(
        (ke_after - ke_before).abs() < 2e-2,
        "Kinetic energy mismatch: before={ke_before}, after={ke_after}"
    );
    assert!(v1_after.x.abs() < 2e-2, "Expected v1' ≈ 0, got {v1_after:?}");
    assert!(
        (v2_after.x - 4.0).abs() < 3e-2,
        "Expected v2' ≈ 4.0, got {v2_after:?}"
    );
}

#[test]
fn part1_inelastic_collision_has_zero_bounce() {
    let mut app = headless_app();
    app.insert_resource(Gravity(Vec2::ZERO));

    let b1 = app
        .world_mut()
        .spawn(ParticleBundle {
            restitution: Restitution::ZERO,
            friction: Friction::ZERO,
            ..ParticleBundle::new_with_pos_and_vel(Vec2::new(-1.2, 0.0), Vec2::new(2.0, 0.0))
        })
        .id();
    let b2 = app
        .world_mut()
        .spawn(ParticleBundle {
            restitution: Restitution::ZERO,
            friction: Friction::ZERO,
            ..ParticleBundle::new_with_pos_and_vel(Vec2::new(1.2, 0.0), Vec2::new(-2.0, 0.0))
        })
        .id();

    step_fixed(&mut app, 60);

    let v1 = app.world().get::<Vel>(b1).unwrap().0;
    let v2 = app.world().get::<Vel>(b2).unwrap().0;

    // Equal and opposite velocities with e = 0 must come to rest without bouncing apart.
    assert!(v1.length() < 2e-2, "Expected zero bounce on b1, got {v1:?}");
    assert!(v2.length() < 2e-2, "Expected zero bounce on b2, got {v2:?}");
}

#[test]
fn part1_coincident_circles_do_not_produce_nan() {
    let manifold = collide_circle_circle(Vec2::new(1.0, 2.0), 0.5, Vec2::new(1.0, 2.0), 0.5)
        .expect("Coincident circles must report overlap");
    assert!(manifold.normal.is_finite());
    assert!((manifold.normal.length() - 1.0).abs() < 1e-5);
    assert!((manifold.deepest().penetration - 1.0).abs() < 1e-5);
}

#[test]
fn part2_circle_box_outside_and_inside_pushout() {
    // 1. Outside hit against right face of a 2x2 box centered at origin
    let m_out = collide_circle_box(
        Vec2::new(1.3, 0.2),
        0.5,
        Vec2::ZERO,
        Rot::ZERO,
        Vec2::new(2.0, 2.0),
    )
    .expect("Outside circle overlapping right face must collide");
    // Normal points from Circle (A) to Box (B), i.e. (-1, 0)
    assert!((m_out.normal - Vec2::new(-1.0, 0.0)).length() < 1e-5);
    assert!((m_out.deepest().penetration - 0.2).abs() < 1e-5);

    // 2. Deep tunneling: circle center INSIDE the box near top face (`y = +0.85` inside `[-1, +1]`)
    let m_in = collide_circle_box(
        Vec2::new(0.1, 0.85),
        0.3,
        Vec2::ZERO,
        Rot::ZERO,
        Vec2::new(4.0, 2.0),
    )
    .expect("Inside circle center must collide and push out shallowest face");
    assert!(m_in.normal.is_finite());
    // Pushing Circle A upward (+Y) requires A -> B normal = (0, -1), penetration = r + (1.0 - 0.85) = 0.45
    assert!((m_in.normal - Vec2::new(0.0, -1.0)).length() < 1e-5);
    assert!((m_in.deepest().penetration - 0.45).abs() < 1e-5);
}

#[test]
fn part3_eight_body_vertical_stack_stability_with_substepping() {
    let mut app = headless_app();
    app.insert_resource(SubstepCount(12));

    // Rigid floor with top surface at `y = 0.0`
    app.world_mut().spawn(
        StaticBoxBuilder::from_wh(10.0, 1.0)
            .pos(Vec2::new(0.0, -0.5))
            .restitution(0.0)
            .friction_coeff(0.8)
            .build(),
    );

    let box_h = 0.5f32;
    let mut stack = Vec::new();
    for i in 0..8 {
        let y = box_h * 0.5 + (i as f32) * box_h;
        let e = app
            .world_mut()
            .spawn(
                DynamicBoxBuilder::from_wh(1.0, box_h)
                    .pos(Vec2::new(0.0, y))
                    .restitution(0.0)
                    .friction_coeff(0.8)
                    .build(),
            )
            .id();
        stack.push(e);
    }

    // Simulate 3 full seconds (180 frames * 12 substeps = 2,160 substeps)
    step_fixed(&mut app, 180);

    for (i, &entity) in stack.iter().enumerate() {
        let pos = app.world().get::<Pos>(entity).unwrap().0;
        let vel = app.world().get::<Vel>(entity).unwrap().0;
        let expected_y = box_h * 0.5 + (i as f32) * box_h;

        assert!(
            (pos.y - expected_y).abs() < 0.03,
            "Stack layer {i} sagged or exploded: expected y={expected_y}, got y={}",
            pos.y
        );
        assert!(
            pos.x.abs() < 0.05,
            "Stack layer {i} drifted sideways: x={}",
            pos.x
        );
        assert!(
            vel.length() < 0.05,
            "Stack layer {i} still jittering: vel={vel:?}"
        );
    }
}

#[test]
fn part4_box_box_sat_rotated_and_normal_orientation() {
    let pos_a = Vec2::new(0.0, 0.0);
    let rot_a = Rot::from_degrees(30.0);
    let size_a = Vec2::new(2.0, 1.0);

    let pos_b = Vec2::new(1.25, 0.35);
    let rot_b = Rot::from_degrees(-20.0);
    let size_b = Vec2::new(1.4, 1.0);

    let m_ab = collide_box_box(pos_a, rot_a, size_a, pos_b, rot_b, size_b)
        .expect("Overlapping rotated boxes must collide");
    let m_ba = collide_box_box(pos_b, rot_b, size_b, pos_a, rot_a, size_a)
        .expect("Symmetric call must also collide");

    // Normal must point from A -> B in m_ab and from B -> A in m_ba
    assert!((pos_b - pos_a).dot(m_ab.normal) > 0.0);
    assert!((pos_a - pos_b).dot(m_ba.normal) > 0.0);
    assert!(
        (m_ab.deepest().penetration - m_ba.deepest().penetration).abs() < 1e-4,
        "Penetration depth must be symmetric"
    );

    // Separated rotated boxes must return None
    assert!(
        collide_box_box(
            Vec2::ZERO,
            Rot::from_degrees(45.0),
            Vec2::ONE,
            Vec2::new(2.0, 0.0),
            Rot::from_degrees(45.0),
            Vec2::ONE,
        )
        .is_none()
    );
}

#[test]
fn part5_off_center_impact_induces_angular_velocity() {
    // Verify moment of inertia formulas first
    let i_disk = MomentOfInertia::for_circle(2.0, 0.5);
    assert!((i_disk.0 - 0.25).abs() < 1e-6); // 0.5 * 2 * 0.25 = 0.25
    let i_rect = MomentOfInertia::for_box(2.0, Vec2::new(2.0, 1.0));
    assert!((i_rect.0 - (10.0 / 12.0)).abs() < 1e-6); // (1/12) * 2 * (4 + 1) = 10/12

    // Verify Rot quaternion sign consistency
    let r60 = Rot::from_degrees(60.0);
    let q_alg = Quat::from(r60);
    let q_trig = Quat::from_rotation_z(60.0f32.to_radians());
    assert!(
        (q_alg * Vec3::X - q_trig * Vec3::X).length() < 1e-5,
        "From<Rot> for Quat must rotate +X identically to Quat::from_rotation_z"
    );

    let mut app = headless_app();
    app.insert_resource(Gravity(Vec2::ZERO));

    // Horizontal 2m x 1m beam at origin in zero-G
    let beam = app
        .world_mut()
        .spawn(
            DynamicBoxBuilder::from_wh(2.0, 1.0)
                .pos(Vec2::ZERO)
                .mass(2.0)
                .restitution(0.8)
                .friction_coeff(0.0)
                .build(),
        )
        .id();

    // 1 kg ball moving downward (`-Y`) hitting near the TOP-RIGHT end (`x = +0.8`) of the beam
    let ball = app
        .world_mut()
        .spawn(
            DynamicCircleBuilder::new(0.25)
                .pos(Vec2::new(0.8, 1.2))
                .vel(Vec2::new(0.0, -4.0))
                .mass(1.0)
                .restitution(0.8)
                .friction_coeff(0.0)
                .build(),
        )
        .id();

    // Total angular momentum about origin before impact:
    // L_z = x * p_y - y * p_x = 0.8 * (1.0 * -4.0) - 1.2 * 0 = -3.2 kg·m²/s (clockwise!)
    let l_before = -3.2f32;

    step_fixed(&mut app, 30);

    let beam_pos = app.world().get::<Pos>(beam).unwrap().0;
    let beam_vel = app.world().get::<Vel>(beam).unwrap().0;
    let beam_ang = app.world().get::<AngVel>(beam).unwrap().0;
    let beam_i = app.world().get::<MomentOfInertia>(beam).unwrap().0;

    let ball_pos = app.world().get::<Pos>(ball).unwrap().0;
    let ball_vel = app.world().get::<Vel>(ball).unwrap().0;

    // Striking downward on the right side (`+X`) MUST induce negative (clockwise) angular velocity!
    assert!(
        beam_ang < -0.5,
        "Expected clockwise spin (ang_vel < -0.5), got {beam_ang}"
    );
    assert!(
        beam_vel.y < -0.2,
        "Expected downward linear recoil on beam, got {beam_vel:?}"
    );

    // Total angular momentum about origin `Σ (r × m v + I ω)` must be conserved!
    let l_beam = cross_2d(beam_pos, 2.0 * beam_vel) + beam_i * beam_ang;
    let l_ball = cross_2d(ball_pos, 1.0 * ball_vel);
    let l_after = l_beam + l_ball;
    assert!(
        (l_after - l_before).abs() < 5e-2,
        "Angular momentum mismatch: before={l_before}, after={l_after}"
    );
}

#[test]
fn part6_pause_single_step_and_json_snapshot_roundtrip() {
    let mut app = headless_app();
    let ball = app
        .world_mut()
        .spawn(
            DynamicCircleBuilder::new(0.4)
                .pos(Vec2::new(0.0, 5.0))
                .vel(Vec2::new(1.5, 0.0))
                .build(),
        )
        .id();

    // Pause simulation: running 10 FixedUpdate schedules must NOT move the ball!
    app.world_mut().resource_mut::<PhysicsPaused>().pause();
    let pos_paused = app.world().get::<Pos>(ball).unwrap().0;
    step_fixed(&mut app, 10);
    assert_eq!(app.world().get::<Pos>(ball).unwrap().0, pos_paused);

    // Single-step once: advances by exact 1 fixed frame and resets `PhysicsStepOnce(false)`!
    app.world_mut().resource_mut::<PhysicsStepOnce>().request();
    step_fixed(&mut app, 1);
    let pos_after_one = app.world().get::<Pos>(ball).unwrap().0;
    assert!(pos_after_one.y < pos_paused.y);
    assert!(!app.world().resource::<PhysicsStepOnce>().0);

    // Subsequent tick stays paused!
    step_fixed(&mut app, 5);
    assert_eq!(app.world().get::<Pos>(ball).unwrap().0, pos_after_one);

    // Capture JSON snapshot, unpause & advance 30 steps, record end state, then restore & replay!
    let snap = PhysicsSnapshot::capture(app.world_mut());
    let json = snap.to_json().expect("Snapshot JSON serialization must succeed");
    let decoded = PhysicsSnapshot::from_json(&json).expect("Snapshot JSON parse must succeed");

    app.world_mut().resource_mut::<PhysicsPaused>().resume();
    step_fixed(&mut app, 30);
    let expected_replay_pos = app.world().get::<Pos>(ball).unwrap().0;

    decoded.restore(app.world_mut());
    step_fixed(&mut app, 30);

    let mut q = app.world_mut().query::<&Pos>();
    let replayed_positions: Vec<Vec2> = q.iter(app.world()).map(|p| p.0).collect();
    assert_eq!(replayed_positions.len(), 1);
    assert!(
        (replayed_positions[0] - expected_replay_pos).length() < 1e-5,
        "Snapshot replay diverged: expected {expected_replay_pos:?}, got {:?}",
        replayed_positions[0]
    );
}

#[test]
fn part7_inclined_plane_static_lock_vs_sliding_friction() {
    // 30° ramp (`tan 30° ≈ 0.57735`)
    let run_slope_trial = |mu: f32| -> Vec2 {
        let mut app = headless_app();
        let rot = Rot::from_degrees(-30.0);
        let ramp_size = Vec2::new(12.0, 1.0);
        app.world_mut().spawn(
            StaticBoxBuilder::new(ramp_size)
                .pos(Vec2::ZERO)
                .rot(rot)
                .restitution(0.0)
                .friction_coeff(mu)
                .build(),
        );

        let block_size = Vec2::new(1.0, 0.6);
        let normal = rot.rotate_vec(Vec2::Y);
        let start_pos = normal * (ramp_size.y * 0.5 + block_size.y * 0.5);

        let block = app
            .world_mut()
            .spawn(
                DynamicBoxBuilder::new(block_size)
                    .pos(start_pos)
                    .rot(rot)
                    .mass(2.0)
                    .restitution(0.0)
                    .friction_coeff(mu)
                    .build(),
            )
            .id();

        // Simulate 1.5 seconds (90 frames)
        step_fixed(&mut app, 90);
        app.world().get::<Pos>(block).unwrap().0 - start_pos
    };

    let disp_high = run_slope_trial(0.80); // μ_s = 0.80 > tan 30° = 0.577 -> locked still!
    let disp_mid = run_slope_trial(0.30); // μ = 0.30 < tan 30° -> damped kinetic slide
    let disp_zero = run_slope_trial(0.00); // μ = 0.00 -> free frictionless slide

    assert!(
        disp_high.length() < 0.01,
        "High static friction (0.8 > tan 30°) must lock block on slope, drifted {disp_high:?}"
    );
    assert!(
        disp_mid.length() > 0.5 && disp_mid.length() < disp_zero.length() * 0.75,
        "Dynamic friction (0.3) must slide slower than frictionless: mid={}, zero={}",
        disp_mid.length(),
        disp_zero.length()
    );
}

#[test]
fn part8_xpbd_compliance_spring_is_substep_invariant() {
    // Hang a 2 kg mass vertically from a static anchor with spring stiffness `k = 200 N/m`
    // (`α = 1/200 = 0.005 m/N`), rest length `L0 = 1.0 m`, and damping to settle to equilibrium:
    // Analytical Hooke equilibrium: `ΔL = m g / k = (2 * 9.81) / 200 = 0.0981 m` -> `L_eq = 1.0981 m`.
    let measure_equilibrium_length = |substeps: u32| -> f32 {
        let mut app = headless_app();
        app.insert_resource(SubstepCount(substeps));

        let anchor = app
            .world_mut()
            .spawn(StaticCircleBuilder::new(0.1).pos(Vec2::ZERO).build())
            .id();
        let bob = app
            .world_mut()
            .spawn(
                DynamicCircleBuilder::new(0.2)
                    .pos(Vec2::new(0.0, -1.0))
                    .mass(2.0)
                    .build(),
            )
            .id();

        app.world_mut().spawn((
            DistanceJoint::new(anchor, bob, 1.0).with_damping(14.0),
            Compliance::from_stiffness(200.0),
        ));

        step_fixed(&mut app, 240);
        let bob_pos = app.world().get::<Pos>(bob).unwrap().0;
        bob_pos.length()
    };

    let len_8 = measure_equilibrium_length(8);
    let len_24 = measure_equilibrium_length(24);
    let expected = 1.0 + (2.0 * 9.81) / 200.0; // 1.0981 m

    assert!(
        (len_8 - expected).abs() < 1e-2,
        "8-substep spring length {len_8} != expected {expected}"
    );
    assert!(
        (len_24 - expected).abs() < 1e-2,
        "24-substep spring length {len_24} != expected {expected}"
    );
    assert!(
        (len_8 - len_24).abs() < 5e-3,
        "XPBD compliance must be substep-invariant: len_8={len_8}, len_24={len_24}"
    );
}

#[test]
fn part5_required_components_spawn_without_bundles() {
    let mut app = headless_app();

    // Spawn purely via Bevy 0.20 Required Components (`#[require(...)]`)
    app.world_mut().spawn((
        StaticBody,
        Pos(Vec2::new(0.0, -0.5)),
        BoxCollider::new(8.0, 1.0),
        Restitution::ZERO,
    ));

    let ball = app
        .world_mut()
        .spawn((
            DynamicBody,
            Pos(Vec2::new(0.0, 1.0)),
            CircleCollider::new(0.4),
            Restitution::ZERO,
        ))
        .id();

    step_fixed(&mut app, 90);

    let pos = app.world().get::<Pos>(ball).unwrap().0;
    assert!(
        (pos.y - 0.4).abs() < 0.03,
        "Required-component ball must rest on required-component floor at y ≈ 0.4, got {pos:?}"
    );
}

#[test]
fn part7_rolling_ball_on_ramp_acquires_angular_velocity() {
    let measure_ball_spin = |mu: f32| -> f32 {
        let mut app = headless_app();
        let rot = Rot::from_degrees(-30.0);
        let ramp_size = Vec2::new(12.0, 1.0);
        app.world_mut().spawn(
            StaticBoxBuilder::new(ramp_size)
                .pos(Vec2::ZERO)
                .rot(rot)
                .restitution(0.0)
                .friction_coeff(mu)
                .build(),
        );

        let r = 0.5f32;
        let normal = rot.rotate_vec(Vec2::Y);
        let ball_pos = normal * (ramp_size.y * 0.5 + r);
        let ball = app
            .world_mut()
            .spawn(
                DynamicCircleBuilder::new(r)
                    .pos(ball_pos)
                    .mass(2.0)
                    .restitution(0.0)
                    .friction_coeff(mu)
                    .build(),
            )
            .id();

        step_fixed(&mut app, 60);
        app.world().get::<AngVel>(ball).unwrap().0
    };

    let spin_frictionless = measure_ball_spin(0.0);
    let spin_grippy = measure_ball_spin(0.4);

    assert!(
        spin_frictionless.abs() < 1e-4,
        "Frictionless ramp must not spin ball, got {spin_frictionless}"
    );
    // Rolling down a -30° slope (+X downhill) rotates clockwise (negative ω)
    assert!(
        spin_grippy < -2.0,
        "Grippy ramp must induce clockwise rolling spin (< -2 rad/s), got {spin_grippy}"
    );
}

#[test]
fn part8_snapshot_roundtrips_distance_joints() {
    let mut app = headless_app();
    let a = app
        .world_mut()
        .spawn(StaticCircleBuilder::new(0.1).pos(Vec2::ZERO).build())
        .id();
    let b = app
        .world_mut()
        .spawn(
            DynamicCircleBuilder::new(0.2)
                .pos(Vec2::new(1.5, 0.0))
                .build(),
        )
        .id();
    app.world_mut().spawn((
        DistanceJoint::new(a, b, 1.5).with_damping(0.5),
        Compliance::from_stiffness(300.0),
    ));

    step_fixed(&mut app, 20);
    let snap = PhysicsSnapshot::capture(app.world_mut());
    assert_eq!(snap.bodies.len(), 2);
    assert_eq!(snap.joints.len(), 1);

    let json = snap.to_json().unwrap();
    let restored = PhysicsSnapshot::from_json(&json).unwrap();
    restored.restore(app.world_mut());

    let mut jq = app.world_mut().query::<(&DistanceJoint, &Compliance)>();
    let joints: Vec<_> = jq.iter(app.world()).collect();
    assert_eq!(joints.len(), 1);
    assert!((joints[0].0.rest_length - 1.5).abs() < 1e-6);
    assert!((joints[0].1.0 - (1.0 / 300.0)).abs() < 1e-6);
}

#[test]
fn part8_joint_axial_damping_is_energy_passive_and_preserves_pendulum_swing() {
    // 1. Off-center slender plank with extreme damping (`damping * h > 1.0` at `SubstepCount(1)`):
    // generalized inverse mass at the plank tip (`r_x = 1.5`, `size = (3.0, 0.2)`) is ~4x `1/m`,
    // so damping must never overshoot zero anchor velocity or inject kinetic energy!
    {
        let mut app = headless_app();
        app.insert_resource(Gravity(Vec2::ZERO));
        app.insert_resource(SubstepCount(1));

        let anchor = app
            .world_mut()
            .spawn(StaticCircleBuilder::new(0.1).pos(Vec2::new(1.5, 1.0)).build())
            .id();

        let plank_size = Vec2::new(3.0, 0.2);
        let plank_mass = 1.0f32;
        let init_vel = Vec2::new(0.0, -3.0);
        let init_ang = -2.0f32;
        let plank = app
            .world_mut()
            .spawn(
                DynamicBoxBuilder::new(plank_size)
                    .pos(Vec2::ZERO)
                    .vel(init_vel)
                    .ang_vel(init_ang)
                    .mass(plank_mass)
                    .build(),
            )
            .id();
        let plank_i = app.world().get::<MomentOfInertia>(plank).unwrap().0;

        // Soft spring with extreme axial damping attached to the right tip `(1.5, 0.0)`
        app.world_mut().spawn((
            DistanceJoint::new(anchor, plank, 1.0)
                .with_anchors(Vec2::ZERO, Vec2::new(1.5, 0.0))
                .with_damping(500.0),
            Compliance::from_stiffness(1.0),
        ));

        let mut prev_total_energy =
            0.5 * plank_mass * init_vel.length_squared() + 0.5 * plank_i * init_ang * init_ang;

        // Check step-by-step that axial damping never causes kinetic blow-up!
        for step in 0..10 {
            step_fixed(&mut app, 1);
            let v = app.world().get::<Vel>(plank).unwrap().0;
            let w = app.world().get::<AngVel>(plank).unwrap().0;
            let ke = 0.5 * plank_mass * v.length_squared() + 0.5 * plank_i * w * w;
            assert!(
                ke <= prev_total_energy + 1e-2,
                "Joint damping injected energy at step {step}: prev={prev_total_energy}, curr={ke}"
            );
            prev_total_energy = prev_total_energy.min(ke);
        }
    }

    // 2. Pure tangential circular pendulum orbit in zero-G with high axial damping (`damping = 40.0`):
    // axial projection `v_rel · dir` is ~0, so tangential orbital speed must NOT be artificially braked!
    {
        let mut app = headless_app();
        app.insert_resource(Gravity(Vec2::ZERO));

        let pivot = app
            .world_mut()
            .spawn(StaticCircleBuilder::new(0.1).pos(Vec2::ZERO).build())
            .id();
        let bob = app
            .world_mut()
            .spawn(
                DynamicCircleBuilder::new(0.2)
                    .pos(Vec2::new(0.0, -2.0))
                    .vel(Vec2::new(3.0, 0.0))
                    .mass(1.0)
                    .build(),
            )
            .id();

        app.world_mut().spawn((
            DistanceJoint::new(pivot, bob, 2.0).with_damping(40.0),
            Compliance::RIGID,
        ));

        step_fixed(&mut app, 60);
        let speed = app.world().get::<Vel>(bob).unwrap().0.length();
        assert!(
            speed > 2.95,
            "Axial joint damping must preserve tangential pendulum swing speed (expected ~3.0, got {speed})"
        );
    }
}


