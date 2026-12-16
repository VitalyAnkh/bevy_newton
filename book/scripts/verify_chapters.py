#!/usr/bin/env python3
"""Zero-cheat step-by-step tutorial replay & headless runtime verifier for `bevy_newton`.

Enforces all 6 verification gates across `book/zh/src/` and `book/en/src/` (`00` .. `08`):
  - Gate 1: Zero unannotated `rust` / `toml` code blocks (`<!-- @step ... -->` required).
  - Gate 2: Visible target file path within 1-6 Markdown lines above every non-`ignore` file `@step`.
  - Gate 3: Every chapter includes a `my_xpbd/` directory tree (` ```text `) and a link to
            `https://github.com/VitalyAnkh/bevy_newton/tree/main/chapters/ch0{k}_{slug}`.
  - Gate 4: Replaying a chapter's `@step` directives produces the exact 1-to-1 file set of
            `chapters/ch0{k}_{slug}/` and 100% token-for-token parity (after stripping comments).
  - Gate 5: Real `cargo check --all-targets` passes at every intermediate `check="compile"`
            milestone and at the end of every chapter (`ch00` .. `ch08`).
  - Gate 6: Real headless physics execution (`cargo test --test verify_runtime`) runs 60-240
            simulation frames per chapter and asserts every chapter's physics invariants.
"""

from __future__ import annotations

import argparse
import os
import re
import shutil
import subprocess
import sys
import tempfile
from dataclasses import dataclass
from pathlib import Path
from typing import Dict, List, Optional, Sequence, Tuple

SCRIPT_DIR = Path(__file__).resolve().parent
BOOK_DIR = SCRIPT_DIR.parent
REPO_ROOT = BOOK_DIR.parent
CHAPTERS_DIR = REPO_ROOT / "chapters"
ROOT_CARGO_LOCK = REPO_ROOT / "Cargo.lock"
DEFAULT_TARGET_DIR = Path(
    os.environ.get("BEVY_NEWTON_VERIFY_TARGET_DIR", "/tmp/bevy_newton_verify_target")
)

CHAPTER_SPECS: List[Tuple[int, str, str]] = [
    (0, "00-introduction.md", "ch00_minimal_fall"),
    (1, "01-ball-collisions.md", "ch01_ball_collisions"),
    (2, "02-static-boxes.md", "ch02_static_boxes"),
    (3, "03-stacking-substepping.md", "ch03_stacking_substepping"),
    (4, "04-dynamic-boxes.md", "ch04_dynamic_boxes"),
    (5, "05-spinning-builders.md", "ch05_spinning_builders"),
    (6, "06-debugging-tooling.md", "ch06_debugging_tooling"),
    (7, "07-friction.md", "ch07_friction"),
    (8, "08-beyond-and-architecture.md", "ch08_compliance_joints"),
]

CODE_BLOCK_ACTIONS = {
    "write",
    "append",
    "prepend",
    "replace_item",
    "insert_after_item",
    "insert_before_item",
    "replace_between",
    "insert_after",
    "insert_before",
    "replace_exact",
    "ignore",
}

STANDALONE_ACTIONS = {
    "check_only",
    "delete_item",
    "delete_file",
}


class VerificationError(Exception):
    """Raised when any of Gates 1-6 fails."""


# ---------------------------------------------------------------------------
# Gate 6: Ephemeral Headless Physics Runtime Tests (Chapters 00 .. 08)
# ---------------------------------------------------------------------------

RUNTIME_TESTS: Dict[int, str] = {
    0: r"""
use bevy::prelude::*;
use my_xpbd::*;

#[test]
fn ch00_runtime_verlet_freefall_and_transform_sync() {
    let mut app = App::new();
    app.add_plugins(NewtonPlugin);

    let y0 = 10.0f32;
    let vx0 = 2.5f32;
    let start = Vec2::new(0.0, y0);
    let entity = app
        .world_mut()
        .spawn((
            Transform::from_translation(start.extend(0.0)),
            Pos(start),
            PrevPos(start - Vec2::new(vx0 * DELTA_TIME, 0.0)),
            Mass(1.0),
        ))
        .id();

    for _ in 0..30 {
        app.world_mut().run_schedule(FixedUpdate);
    }
    let pos_half = app.world().get::<Pos>(entity).unwrap().0;
    let drop_half = y0 - pos_half.y;

    for _ in 0..30 {
        app.world_mut().run_schedule(FixedUpdate);
    }
    let pos_full = app.world().get::<Pos>(entity).unwrap().0;
    let tf_full = app.world().get::<Transform>(entity).unwrap().translation;
    let drop_full = y0 - pos_full.y;

    // 1.0 s under g = -9.81 m/s^2 drops ~4.905 m, and drop scales ~4x from 0.5 s to 1.0 s
    assert!(
        (pos_full.x - vx0).abs() < 2e-2,
        "Expected horizontal drift ~{vx0}, got {}",
        pos_full.x
    );
    assert!(
        (drop_full - 4.905).abs() < 0.12,
        "Expected 1s freefall drop ~4.905m, got {drop_full}"
    );
    let ratio = drop_full / drop_half;
    assert!(
        (ratio - 4.0).abs() < 0.15,
        "Quadratic freefall ratio drop(1s)/drop(0.5s) should be ~4.0, got {ratio}"
    );
    assert!(
        (tf_full.truncate() - pos_full).length() < 1e-6,
        "sync_transforms did not copy Pos to Transform"
    );
}
""",
    1: r"""
use bevy::prelude::*;
use my_xpbd::*;

fn step(app: &mut App, n: usize) {
    for _ in 0..n {
        app.world_mut().run_schedule(FixedUpdate);
    }
}

#[test]
fn ch01_runtime_elastic_and_inelastic_ball_collisions() {
    // 1. Elastic 3kg vs 1kg head-on collision: conserves momentum & kinetic energy
    {
        let mut app = App::new();
        app.add_plugins(NewtonPlugin);
        app.insert_resource(Gravity(Vec2::ZERO));

        let (m1, m2) = (3.0f32, 1.0f32);
        let (v1_0, v2_0) = (Vec2::new(2.0, 0.0), Vec2::new(-2.0, 0.0));
        let b1 = app
            .world_mut()
            .spawn(ParticleBundle {
                mass: Mass(m1),
                restitution: Restitution::PERFECT,
                ..ParticleBundle::new_with_pos_and_vel(Vec2::new(-1.5, 0.0), v1_0)
            })
            .id();
        let b2 = app
            .world_mut()
            .spawn(ParticleBundle {
                mass: Mass(m2),
                restitution: Restitution::PERFECT,
                ..ParticleBundle::new_with_pos_and_vel(Vec2::new(1.5, 0.0), v2_0)
            })
            .id();

        let p_before = m1 * v1_0 + m2 * v2_0;
        let ke_before = 0.5 * m1 * v1_0.length_squared() + 0.5 * m2 * v2_0.length_squared();

        step(&mut app, 60);

        let v1 = app.world().get::<Vel>(b1).unwrap().0;
        let v2 = app.world().get::<Vel>(b2).unwrap().0;
        let p_after = m1 * v1 + m2 * v2;
        let ke_after = 0.5 * m1 * v1.length_squared() + 0.5 * m2 * v2.length_squared();

        assert!((p_after - p_before).length() < 1e-3, "Momentum drift: {p_after:?}");
        assert!((ke_after - ke_before).abs() < 3e-2, "Energy drift: {ke_after} vs {ke_before}");
        assert!(v1.x.abs() < 4e-2, "Expected 3kg ball to stop, got {v1:?}");
        assert!((v2.x - 4.0).abs() < 5e-2, "Expected 1kg ball at +4.0 m/s, got {v2:?}");
    }

    // 2. Perfectly inelastic (e = 0) symmetric collision stops dead without rebound
    {
        let mut app = App::new();
        app.add_plugins(NewtonPlugin);
        app.insert_resource(Gravity(Vec2::ZERO));

        let b1 = app
            .world_mut()
            .spawn(ParticleBundle {
                restitution: Restitution::ZERO,
                ..ParticleBundle::new_with_pos_and_vel(Vec2::new(-1.2, 0.0), Vec2::new(2.0, 0.0))
            })
            .id();
        let b2 = app
            .world_mut()
            .spawn(ParticleBundle {
                restitution: Restitution::ZERO,
                ..ParticleBundle::new_with_pos_and_vel(Vec2::new(1.2, 0.0), Vec2::new(-2.0, 0.0))
            })
            .id();

        step(&mut app, 60);

        let v1 = app.world().get::<Vel>(b1).unwrap().0;
        let v2 = app.world().get::<Vel>(b2).unwrap().0;
        assert!(v1.length() < 3e-2, "Inelastic ball 1 bounced: {v1:?}");
        assert!(v2.length() < 3e-2, "Inelastic ball 2 bounced: {v2:?}");
    }
}
""",
    2: r"""
use bevy::prelude::*;
use my_xpbd::*;

fn step(app: &mut App, n: usize) {
    for _ in 0..n {
        app.world_mut().run_schedule(FixedUpdate);
    }
}

#[test]
fn ch02_runtime_static_box_bounce_and_deep_inside_pushout() {
    let mut app = App::new();
    app.add_plugins(NewtonPlugin);
    app.insert_resource(Gravity(Vec2::ZERO));

    app.world_mut().spawn(StaticBoxBundle {
        pos: Pos(Vec2::ZERO),
        collider: BoxCollider::new(4.0, 2.0),
        restitution: Restitution::PERFECT,
        ..default()
    });

    // Ball 1 approaches top face from outside and bounces cleanly upward
    let outside_ball = app
        .world_mut()
        .spawn(ParticleBundle {
            collider: CircleCollider::new(0.4),
            restitution: Restitution::PERFECT,
            ..ParticleBundle::new_with_pos_and_vel(Vec2::new(-1.0, 2.2), Vec2::new(0.0, -4.0))
        })
        .id();

    step(&mut app, 45);
    let out_pos = app.world().get::<Pos>(outside_ball).unwrap().0;
    let out_vel = app.world().get::<Vel>(outside_ball).unwrap().0;
    assert!(out_pos.y > 1.4, "Expected ball above static box top face, got {out_pos:?}");
    assert!((out_vel.y - 4.0).abs() < 0.1, "Expected elastic rebound +4.0 m/s, got {out_vel:?}");

    // Ball 2 spawns with center deep inside the 4x2 static box near the top face (y = +0.85)
    let inside_ball = app
        .world_mut()
        .spawn(ParticleBundle {
            collider: CircleCollider::new(0.3),
            restitution: Restitution::ZERO,
            ..ParticleBundle::new_with_pos_and_vel(Vec2::new(1.0, 0.85), Vec2::ZERO)
        })
        .id();

    step(&mut app, 1);
    let rescued_pos = app.world().get::<Pos>(inside_ball).unwrap().0;
    assert!(rescued_pos.is_finite());
    assert!(
        (rescued_pos.y - 1.3).abs() < 2e-2,
        "Deep-inside circle center must eject out shallowest (+Y) face to y=1.3, got {rescued_pos:?}"
    );
}
""",
    3: r"""
use bevy::prelude::*;
use my_xpbd::*;

#[test]
fn ch03_runtime_twelve_substep_vertical_stack_stability() {
    let mut app = App::new();
    app.add_plugins(NewtonPlugin);
    app.insert_resource(SubstepCount(12));

    // Floor with top face at y = 0.0 + narrow vertical guide rails so 8 balls form a 1D column
    app.world_mut().spawn(StaticBoxBundle {
        pos: Pos(Vec2::new(0.0, -0.5)),
        collider: BoxCollider::new(8.0, 1.0),
        restitution: Restitution::ZERO,
        ..default()
    });
    let r = 0.25f32;
    for side in [-1.0f32, 1.0] {
        app.world_mut().spawn(StaticBoxBundle {
            pos: Pos(Vec2::new(side * (r + 0.105), 2.5)),
            collider: BoxCollider::new(0.2, 6.0),
            restitution: Restitution::ZERO,
            ..default()
        });
    }

    let mut stack = Vec::new();
    for i in 0..8 {
        let y = r + (i as f32) * (2.0 * r);
        let e = app
            .world_mut()
            .spawn(ParticleBundle {
                collider: CircleCollider::new(r),
                restitution: Restitution::ZERO,
                ..ParticleBundle::new_with_pos_and_vel(Vec2::new(0.0, y), Vec2::ZERO)
            })
            .id();
        stack.push(e);
    }

    // 180 frames * 12 substeps = 2,160 substeps (3.0 seconds)
    for _ in 0..180 {
        app.world_mut().run_schedule(FixedUpdate);
    }

    for (i, &e) in stack.iter().enumerate() {
        let pos = app.world().get::<Pos>(e).unwrap().0;
        let vel = app.world().get::<Vel>(e).unwrap().0;
        let expected_y = r + (i as f32) * (2.0 * r);
        assert!(
            (pos.y - expected_y).abs() < 0.03,
            "Ball {i} sagged or popped: expected y={expected_y}, got {pos:?}"
        );
        assert!(vel.length() < 0.05, "Ball {i} still jittering: vel={vel:?}");
    }
}
""",
    4: r"""
use bevy::prelude::*;
use my_xpbd::*;

#[test]
fn ch04_runtime_dynamic_box_sat_collision_and_stacking() {
    // 1. Dynamic box-box elastic momentum transfer in zero-G
    {
        let mut app = App::new();
        app.add_plugins(NewtonPlugin);
        app.insert_resource(Gravity(Vec2::ZERO));

        let b1 = app
            .world_mut()
            .spawn(DynamicBoxBundle {
                mass: Mass(3.0),
                collider: BoxCollider::new(1.0, 1.0),
                restitution: Restitution::PERFECT,
                ..DynamicBoxBundle::new_with_pos_and_vel(Vec2::new(-1.6, 0.0), Vec2::new(2.0, 0.0))
            })
            .id();
        let b2 = app
            .world_mut()
            .spawn(DynamicBoxBundle {
                mass: Mass(1.0),
                collider: BoxCollider::new(1.0, 1.0),
                restitution: Restitution::PERFECT,
                ..DynamicBoxBundle::new_with_pos_and_vel(Vec2::new(1.6, 0.0), Vec2::new(-2.0, 0.0))
            })
            .id();

        for _ in 0..60 {
            app.world_mut().run_schedule(FixedUpdate);
        }

        let p1 = app.world().get::<Pos>(b1).unwrap().0;
        let p2 = app.world().get::<Pos>(b2).unwrap().0;
        let v1 = app.world().get::<Vel>(b1).unwrap().0;
        let v2 = app.world().get::<Vel>(b2).unwrap().0;

        assert!(p2.x - p1.x > 1.0, "Dynamic boxes remained overlapping: {p1:?} vs {p2:?}");
        assert!(v1.x.abs() < 0.05, "Expected 3kg box to stop, got {v1:?}");
        assert!((v2.x - 4.0).abs() < 0.06, "Expected 1kg box at +4.0 m/s, got {v2:?}");
    }

    // 2. 6-layer dynamic box stack on static floor
    {
        let mut app = App::new();
        app.add_plugins(NewtonPlugin);

        app.world_mut().spawn(StaticBoxBundle {
            pos: Pos(Vec2::new(0.0, -0.5)),
            collider: BoxCollider::new(10.0, 1.0),
            restitution: Restitution::ZERO,
            ..default()
        });

        let h = 0.5f32;
        let mut boxes = Vec::new();
        for i in 0..6 {
            let y = h * 0.5 + (i as f32) * h;
            boxes.push(
                app.world_mut()
                    .spawn(DynamicBoxBundle {
                        collider: BoxCollider::new(1.0, h),
                        restitution: Restitution::ZERO,
                        ..DynamicBoxBundle::new_with_pos_and_vel(Vec2::new(0.0, y), Vec2::ZERO)
                    })
                    .id(),
            );
        }

        for _ in 0..120 {
            app.world_mut().run_schedule(FixedUpdate);
        }

        for (i, &e) in boxes.iter().enumerate() {
            let pos = app.world().get::<Pos>(e).unwrap().0;
            let expected_y = h * 0.5 + (i as f32) * h;
            assert!(
                (pos.y - expected_y).abs() < 0.03,
                "Dynamic box {i} sagged: expected {expected_y}, got {pos:?}"
            );
        }
    }
}
""",
    5: r"""
use bevy::prelude::*;
use my_xpbd::*;

#[test]
fn ch05_runtime_off_center_spin_and_two_point_flat_rest() {
    // 1. Off-center strike induces clockwise angular velocity & conserves total angular momentum
    {
        let mut app = App::new();
        app.add_plugins(NewtonPlugin);
        app.insert_resource(Gravity(Vec2::ZERO));

        let beam = app
            .world_mut()
            .spawn(
                DynamicBoxBuilder::from_wh(2.0, 1.0)
                    .pos(Vec2::ZERO)
                    .mass(2.0)
                    .restitution(0.8)
                    .build(),
            )
            .id();
        let ball = app
            .world_mut()
            .spawn(
                DynamicCircleBuilder::new(0.25)
                    .pos(Vec2::new(0.8, 1.2))
                    .vel(Vec2::new(0.0, -4.0))
                    .mass(1.0)
                    .restitution(0.8)
                    .build(),
            )
            .id();

        for _ in 0..30 {
            app.world_mut().run_schedule(FixedUpdate);
        }

        let beam_pos = app.world().get::<Pos>(beam).unwrap().0;
        let beam_vel = app.world().get::<Vel>(beam).unwrap().0;
        let beam_ang = app.world().get::<AngVel>(beam).unwrap().0;
        let beam_i = app.world().get::<MomentOfInertia>(beam).unwrap().0;
        let ball_pos = app.world().get::<Pos>(ball).unwrap().0;
        let ball_vel = app.world().get::<Vel>(ball).unwrap().0;

        assert!(beam_ang < -0.5, "Expected clockwise spin (< -0.5 rad/s), got {beam_ang}");
        let l_after =
            cross_2d(beam_pos, 2.0 * beam_vel) + beam_i * beam_ang + cross_2d(ball_pos, ball_vel);
        assert!(
            (l_after - (-3.2)).abs() < 0.06,
            "Angular momentum not conserved: expected -3.2, got {l_after}"
        );
    }

    // 2. Wide flat box resting on horizontal floor stays level (2-point manifold Catto block solve)
    {
        let mut app = App::new();
        app.add_plugins(NewtonPlugin);

        app.world_mut().spawn(
            StaticBoxBuilder::from_wh(10.0, 1.0)
                .pos(Vec2::new(0.0, -0.5))
                .restitution(0.0)
                .build(),
        );
        let flat_box = app
            .world_mut()
            .spawn(
                DynamicBoxBuilder::from_wh(2.0, 0.6)
                    .pos(Vec2::new(0.0, 0.3))
                    .restitution(0.0)
                    .build(),
            )
            .id();

        for _ in 0..120 {
            app.world_mut().run_schedule(FixedUpdate);
        }

        let pos = app.world().get::<Pos>(flat_box).unwrap().0;
        let rot = app.world().get::<Rot>(flat_box).unwrap();
        let ang = app.world().get::<AngVel>(flat_box).unwrap().0;
        assert!((pos.y - 0.3).abs() < 0.02, "Flat box sank: {pos:?}");
        assert!(rot.as_angle().abs() < 2e-3, "Flat box tipped on level floor: {} rad", rot.as_angle());
        assert!(ang.abs() < 1e-2, "Flat box angular jitter: {ang}");
    }
}
""",
    6: r"""
use bevy::prelude::*;
use my_xpbd::*;

fn step(app: &mut App, n: usize) {
    for _ in 0..n {
        app.world_mut().run_schedule(FixedUpdate);
    }
}

#[test]
fn ch06_runtime_pause_step_once_and_json_snapshot_roundtrip() {
    let mut app = App::new();
    app.add_plugins(NewtonPlugin);

    let ball = app
        .world_mut()
        .spawn(
            DynamicCircleBuilder::new(0.4)
                .pos(Vec2::new(0.0, 5.0))
                .vel(Vec2::new(1.5, 0.0))
                .build(),
        )
        .id();

    app.world_mut().resource_mut::<PhysicsPaused>().pause();
    let frozen_pos = app.world().get::<Pos>(ball).unwrap().0;
    step(&mut app, 10);
    assert_eq!(app.world().get::<Pos>(ball).unwrap().0, frozen_pos);

    app.world_mut().resource_mut::<PhysicsStepOnce>().request();
    step(&mut app, 1);
    let one_step_pos = app.world().get::<Pos>(ball).unwrap().0;
    assert!(one_step_pos.y < frozen_pos.y, "Single-step did not advance simulation");
    assert!(!app.world().resource::<PhysicsStepOnce>().0, "PhysicsStepOnce was not consumed");

    step(&mut app, 5);
    assert_eq!(app.world().get::<Pos>(ball).unwrap().0, one_step_pos);

    let snap = PhysicsSnapshot::capture(app.world_mut());
    let json = snap.to_json().expect("Snapshot serialization failed");
    let decoded = PhysicsSnapshot::from_json(&json).expect("Snapshot deserialization failed");

    app.world_mut().resource_mut::<PhysicsPaused>().resume();
    step(&mut app, 60);
    let expected_end = app.world().get::<Pos>(ball).unwrap().0;

    decoded.restore(app.world_mut());
    step(&mut app, 60);

    let mut q = app.world_mut().query::<&Pos>();
    let positions: Vec<Vec2> = q.iter(app.world()).map(|p| p.0).collect();
    assert_eq!(positions.len(), 1);
    assert!(
        (positions[0] - expected_end).length() < 1e-5,
        "Snapshot roundtrip diverged: {:?} vs {:?}",
        positions[0],
        expected_end
    );
}
""",
    7: r"""
use bevy::prelude::*;
use my_xpbd::*;

#[test]
fn ch07_runtime_coulomb_static_lock_sliding_and_rolling() {
    let run_ramp = |mu: f32| -> (Vec2, f32) {
        let mut app = App::new();
        app.add_plugins(NewtonPlugin);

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

        let normal = rot.rotate_vec(Vec2::Y);
        let tangent = rot.rotate_vec(Vec2::X);
        let block_size = Vec2::new(1.0, 0.6);
        let block_start = -tangent * 2.0 + normal * (ramp_size.y * 0.5 + block_size.y * 0.5);
        let block = app
            .world_mut()
            .spawn(
                DynamicBoxBuilder::new(block_size)
                    .pos(block_start)
                    .rot(rot)
                    .mass(2.0)
                    .restitution(0.0)
                    .friction_coeff(mu)
                    .build(),
            )
            .id();

        let r = 0.4f32;
        let ball_start = tangent * 1.0 + normal * (ramp_size.y * 0.5 + r);
        let ball = app
            .world_mut()
            .spawn(
                DynamicCircleBuilder::new(r)
                    .pos(ball_start)
                    .mass(1.5)
                    .restitution(0.0)
                    .friction_coeff(mu)
                    .build(),
            )
            .id();

        for _ in 0..90 {
            app.world_mut().run_schedule(FixedUpdate);
        }

        let block_disp = app.world().get::<Pos>(block).unwrap().0 - block_start;
        let ball_spin = app.world().get::<AngVel>(ball).unwrap().0;
        (block_disp, ball_spin)
    };

    let (disp_high, spin_high) = run_ramp(0.80); // mu = 0.80 > tan(30 deg) = 0.577 -> block locked!
    let (disp_low, _) = run_ramp(0.30);
    let (disp_zero, spin_zero) = run_ramp(0.00);

    assert!(
        disp_high.length() < 0.01,
        "Block with mu=0.80 > tan(30 deg) slipped on ramp: {disp_high:?}"
    );
    assert!(
        disp_low.length() > 0.5 && disp_low.length() < disp_zero.length() * 0.75,
        "Kinetic friction (mu=0.30) must slide slower than mu=0.00: low={}, zero={}",
        disp_low.length(),
        disp_zero.length()
    );
    assert!(spin_zero.abs() < 1e-4, "Frictionless ramp spun ball: {spin_zero}");
    assert!(spin_high < -2.0, "Grippy ramp did not induce clockwise rolling spin: {spin_high}");
}
""",
    8: r"""
use bevy::prelude::*;
use my_xpbd::*;

#[test]
fn ch08_runtime_xpbd_compliance_and_energy_safe_axial_damping() {
    // 1. Substep-invariant Hooke spring equilibrium: L_eq = L0 + m*g/k = 1.0 + 2*9.81/200 = 1.0981 m
    let measure_eq = |substeps: u32| -> f32 {
        let mut app = App::new();
        app.add_plugins(NewtonPlugin);
        app.insert_resource(SubstepCount(substeps));

        let anchor = app
            .world_mut()
            .spawn((StaticBody, Pos(Vec2::ZERO), CircleCollider::new(0.1)))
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

        for _ in 0..240 {
            app.world_mut().run_schedule(FixedUpdate);
        }
        app.world().get::<Pos>(bob).unwrap().0.length()
    };

    let len_8 = measure_eq(8);
    let len_24 = measure_eq(24);
    let expected = 1.0 + (2.0 * 9.81) / 200.0;
    assert!((len_8 - expected).abs() < 1e-2, "8-substep length {len_8} != {expected}");
    assert!((len_24 - expected).abs() < 1e-2, "24-substep length {len_24} != {expected}");
    assert!((len_8 - len_24).abs() < 5e-3, "Substep invariance broken: {len_8} vs {len_24}");

    // 2. Energy-passive rotational axial damping on off-center slender plank
    {
        let mut app = App::new();
        app.add_plugins(NewtonPlugin);
        app.insert_resource(Gravity(Vec2::ZERO));
        app.insert_resource(SubstepCount(1));

        let anchor = app
            .world_mut()
            .spawn((StaticBody, Pos(Vec2::new(1.5, 1.0)), CircleCollider::new(0.1)))
            .id();
        let init_vel = Vec2::new(0.0, -3.0);
        let init_ang = -2.0f32;
        let plank = app
            .world_mut()
            .spawn(
                DynamicBoxBuilder::from_wh(3.0, 0.2)
                    .pos(Vec2::ZERO)
                    .vel(init_vel)
                    .ang_vel(init_ang)
                    .mass(1.0)
                    .build(),
            )
            .id();
        let plank_i = app.world().get::<MomentOfInertia>(plank).unwrap().0;

        app.world_mut().spawn((
            DistanceJoint::new(anchor, plank, 1.0)
                .with_anchors(Vec2::ZERO, Vec2::new(1.5, 0.0))
                .with_damping(500.0),
            Compliance::from_stiffness(1.0),
        ));

        let mut max_allowed_ke = 0.5 * init_vel.length_squared() + 0.5 * plank_i * init_ang * init_ang;
        for step in 0..10 {
            app.world_mut().run_schedule(FixedUpdate);
            let v = app.world().get::<Vel>(plank).unwrap().0;
            let w = app.world().get::<AngVel>(plank).unwrap().0;
            let ke = 0.5 * v.length_squared() + 0.5 * plank_i * w * w;
            assert!(
                ke <= max_allowed_ke + 1e-2,
                "Axial joint damping injected energy at step {step}: {ke} > {max_allowed_ke}"
            );
            max_allowed_ke = max_allowed_ke.min(ke);
        }
    }
}
""",
}


# ---------------------------------------------------------------------------
# Rust & TOML Lexers (Comment Stripping, Tokenizing & Item Extraction)
# ---------------------------------------------------------------------------


def _match_raw_string(text: str, i: int) -> Optional[int]:
    """If `text[i:]` starts a Rust raw string (`r#"..."#` or `br#"..."#`), return end index."""
    n = len(text)
    if i > 0 and (text[i - 1].isalnum() or text[i - 1] == "_"):
        return None
    j = i
    if text.startswith("br", j):
        j += 2
    elif text[j] == "r":
        j += 1
    else:
        return None
    hashes = 0
    while j < n and text[j] == "#":
        hashes += 1
        j += 1
    if j >= n or text[j] != '"':
        return None
    j += 1
    closing = '"' + ("#" * hashes)
    end_pos = text.find(closing, j)
    return n if end_pos == -1 else end_pos + len(closing)


def _match_char_literal(text: str, i: int) -> Optional[int]:
    """If `text[i:]` starts a Rust char/byte literal (`'a'`, `'\\n'`, `b'a'`), return end index."""
    n = len(text)
    j = i
    if text[j] == "b":
        if i > 0 and (text[i - 1].isalnum() or text[i - 1] == "_"):
            return None
        if j + 1 >= n or text[j + 1] != "'":
            return None
        j += 1
    if j >= n or text[j] != "'":
        return None
    if j + 1 >= n:
        return None
    if text[j + 1] == "\\":
        k = j + 2
        while k < n and text[k] != "'" and text[k] != "\n":
            k += 1
        return k + 1 if (k < n and text[k] == "'") else None
    if j + 2 < n and text[j + 1] != "'" and text[j + 2] == "'":
        return j + 3
    return None  # Lifetime token like `'a` or `'static`


def scan_rust_segments(text: str) -> List[Tuple[str, int, int]]:
    """Segment Rust source into `('code' | 'comment' | 'string', start, end)` spans."""
    n = len(text)
    i = 0
    code_start = 0
    segments: List[Tuple[str, int, int]] = []

    def flush_code(upto: int) -> None:
        if upto > code_start:
            segments.append(("code", code_start, upto))

    while i < n:
        # Line comment `//...`
        if text.startswith("//", i):
            flush_code(i)
            end = text.find("\n", i + 2)
            end = n if end == -1 else end
            segments.append(("comment", i, end))
            i = end
            code_start = i
            continue

        # Nested block comment `/* ... */`
        if text.startswith("/*", i):
            flush_code(i)
            depth = 1
            j = i + 2
            while j < n and depth > 0:
                if text.startswith("/*", j):
                    depth += 1
                    j += 2
                elif text.startswith("*/", j):
                    depth -= 1
                    j += 2
                else:
                    j += 1
            segments.append(("comment", i, j))
            i = j
            code_start = i
            continue

        # Raw string `r#"..."#` / `br#"..."#`
        raw_end = _match_raw_string(text, i)
        if raw_end is not None:
            flush_code(i)
            segments.append(("string", i, raw_end))
            i = raw_end
            code_start = i
            continue

        # Byte string `b"..."` or standard string `"..."`
        if text[i] == '"' or (
            text.startswith('b"', i)
            and (i == 0 or not (text[i - 1].isalnum() or text[i - 1] == "_"))
        ):
            flush_code(i)
            j = i + (2 if text[i] == "b" else 1)
            while j < n:
                if text[j] == "\\":
                    j += 2
                elif text[j] == '"':
                    j += 1
                    break
                else:
                    j += 1
            segments.append(("string", i, j))
            i = j
            code_start = i
            continue

        # Char / byte-char literal `'x'`, `'\n'`, `b'x'`
        char_end = _match_char_literal(text, i)
        if char_end is not None:
            flush_code(i)
            segments.append(("string", i, char_end))
            i = char_end
            code_start = i
            continue

        i += 1

    flush_code(n)
    return segments


_RUST_CODE_TOKEN_RE = re.compile(
    r"""
    '[A-Za-z_][A-Za-z0-9_]*                       | # Lifetime
    0x[0-9A-Fa-f_]+(?:[iu](?:8|16|32|64|128|size))? | # Hex literal
    0b[01_]+(?:[iu](?:8|16|32|64|128|size))?      | # Binary literal
    0o[0-7_]+(?:[iu](?:8|16|32|64|128|size))?     | # Octal literal
    [0-9][0-9_]*(?:\.[0-9_]+)?(?:[eE][+-]?[0-9_]+)?(?:f32|f64|[iu](?:8|16|32|64|128|size))? | # Number
    [A-Za-z_][A-Za-z0-9_]*                        | # Identifier / keyword
    \.\.=|\.\.|<<=|>>=|<=|>=|==|!=|&&|\|\||->|=>|::|\+=|-=|\*=|/=|%=|&=|\|=|\^=|<<|>> | # Multi-char punct
    [^\s]                                           # Single-char punct
    """,
    re.VERBOSE,
)


def tokenize_rust_with_lines(text: str) -> List[Tuple[str, int]]:
    """Strip all Rust comments (`//`, `///`, `//!`, `/* */`) and return `(token, line_no)` list."""
    tokens: List[Tuple[str, int]] = []
    # Precompute newline offsets for fast line lookups
    line_starts = [0]
    for idx, ch in enumerate(text):
        if ch == "\n":
            line_starts.append(idx + 1)

    import bisect

    def line_of(pos: int) -> int:
        return bisect.bisect_right(line_starts, pos)

    for kind, start, end in scan_rust_segments(text):
        if kind == "comment":
            continue
        if kind == "string":
            tokens.append((text[start:end], line_of(start)))
        else:
            chunk = text[start:end]
            for m in _RUST_CODE_TOKEN_RE.finditer(chunk):
                tokens.append((m.group(0), line_of(start + m.start())))
    return tokens


def tokenize_toml_with_lines(text: str) -> List[Tuple[str, int]]:
    """Strip TOML `#` comments and return normalized `(token, line_no)` pairs."""
    tokens: List[Tuple[str, int]] = []
    token_re = re.compile(r'"(?:\\.|[^"\\])*"|\'[^\']*\'|[A-Za-z0-9_.*-]+|[^\s]')
    for line_no, raw_line in enumerate(text.splitlines(), 1):
        # Strip `#` outside quotes
        in_dq = False
        in_sq = False
        esc = False
        clean_chars: List[str] = []
        for ch in raw_line:
            if esc:
                clean_chars.append(ch)
                esc = False
                continue
            if ch == "\\" and in_dq:
                clean_chars.append(ch)
                esc = True
                continue
            if ch == '"' and not in_sq:
                in_dq = not in_dq
                clean_chars.append(ch)
                continue
            if ch == "'" and not in_dq:
                in_sq = not in_sq
                clean_chars.append(ch)
                continue
            if ch == "#" and not in_dq and not in_sq:
                break
            clean_chars.append(ch)
        clean_line = "".join(clean_chars)
        for m in token_re.finditer(clean_line):
            tokens.append((m.group(0), line_no))
    return tokens


def tokenize_file_for_parity(rel_path: str, text: str) -> List[Tuple[str, int]]:
    if rel_path.endswith(".rs"):
        return tokenize_rust_with_lines(text)
    if rel_path.endswith(".toml"):
        return tokenize_toml_with_lines(text)
    # Fallback line-trimmed tokens for any other text file
    out: List[Tuple[str, int]] = []
    for i, line in enumerate(text.splitlines(), 1):
        for tok in line.split():
            out.append((tok, i))
    return out


# ---------------------------------------------------------------------------
# Top-Level Rust Item Locator (`replace_item`, `delete_item`, `insert_*_item`)
# ---------------------------------------------------------------------------


@dataclass
class RustItemSpan:
    attach_start: int  # Includes contiguous preceding doc/line comments & outer `#[...]` attrs
    code_start: int  # First code character (`#` of outer attr or item keyword)
    item_end: int  # Exclusive end index (including trailing newline if present on closing line)
    core_with_vis: List[str]
    core_no_vis: List[str]
    header_display: str


def _strip_leading_visibility_and_qualifiers(tokens: List[str]) -> List[str]:
    i = 0
    n = len(tokens)
    if i < n and tokens[i] == "pub":
        i += 1
        if i < n and tokens[i] == "(":
            depth = 1
            i += 1
            while i < n and depth > 0:
                if tokens[i] == "(":
                    depth += 1
                elif tokens[i] == ")":
                    depth -= 1
                i += 1
    while i < n and tokens[i] in {"const", "async", "unsafe"}:
        # Note: keep `const` if it IS a `const NAME: ...` item rather than `const fn`!
        if tokens[i] == "const" and (i + 1 >= n or tokens[i + 1] not in {"fn", "unsafe"}):
            break
        i += 1
    return tokens[i:]


def _extract_header_tokens(text: str, segments: List[Tuple[str, int, int]], start: int, end: int) -> List[str]:
    """Extract top-level header tokens of an item, skipping leading outer `#[...]` attributes."""
    raw_tokens: List[str] = []
    for kind, s, e in segments:
        if e <= start or s >= end or kind == "comment":
            continue
        cs = max(s, start)
        ce = min(e, end)
        if kind == "string":
            raw_tokens.append(text[cs:ce])
        else:
            for m in _RUST_CODE_TOKEN_RE.finditer(text[cs:ce]):
                raw_tokens.append(m.group(0))

    # Strip leading `#[...]` outer attributes
    idx = 0
    n = len(raw_tokens)
    while idx < n and raw_tokens[idx] == "#":
        if idx + 1 < n and raw_tokens[idx + 1] == "[":
            depth = 1
            idx += 2
            while idx < n and depth > 0:
                if raw_tokens[idx] == "[":
                    depth += 1
                elif raw_tokens[idx] == "]":
                    depth -= 1
                idx += 1
        else:
            break

    # Collect header tokens up to `{`, `;`, `=`, `:` (for const/static), or `(` (after item name)
    header: List[str] = []
    angle_depth = 0
    paren_depth = 0
    bracket_depth = 0
    seen_vis_end = False
    for j in range(idx, n):
        tok = raw_tokens[j]
        # Allow `pub(crate)` parentheses before item keyword
        if not seen_vis_end and tok == "pub":
            header.append(tok)
            continue
        if not seen_vis_end and header and header[-1] == "pub" and tok == "(":
            paren_depth = 1
            header.append(tok)
            continue
        if not seen_vis_end and paren_depth > 0:
            header.append(tok)
            if tok == "(":
                paren_depth += 1
            elif tok == ")":
                paren_depth -= 1
                if paren_depth == 0:
                    seen_vis_end = True
            continue
        seen_vis_end = True

        if tok == "<":
            angle_depth += 1
            header.append(tok)
            continue
        if tok == ">" and angle_depth > 0:
            angle_depth -= 1
            header.append(tok)
            continue
        if tok == "[":
            bracket_depth += 1
            header.append(tok)
            continue
        if tok == "]" and bracket_depth > 0:
            bracket_depth -= 1
            header.append(tok)
            continue

        if angle_depth == 0 and bracket_depth == 0:
            if tok in {"{", ";", "=", "where"}:
                break
            if tok == ":" and (not raw_tokens[j : j + 2] == [":", ":"]):
                # Type annotation on `const FOO: f32 = ...` or trait supertrait
                break
            if tok == "(":
                # Tuple struct `struct Pos(pub Vec2);` or function `fn foo(...)`
                break
        header.append(tok)

    # Strip `impl<T>` generic param list right after `impl` if unassigned, keeping target type generics optional
    return header


def parse_rust_top_level_items(text: str) -> List[RustItemSpan]:
    """Locate every top-level Rust item in `text` with exact char spans."""
    segments = scan_rust_segments(text)
    n = len(text)
    items: List[RustItemSpan] = []

    brace_depth = 0
    paren_depth = 0
    bracket_depth = 0

    cur_code_start: Optional[int] = None
    in_inner_attr = False  # `#![...]` crate/module attribute at top of file

    def finish_item(end_char_inclusive: int) -> None:
        nonlocal cur_code_start, in_inner_attr
        if cur_code_start is None:
            return
        # Extend item_end to include trailing horizontal whitespace + single `\n`
        end_pos = end_char_inclusive + 1
        while end_pos < n and text[end_pos] in (" ", "\t", "\r"):
            end_pos += 1
        if end_pos < n and text[end_pos] == "\n":
            end_pos += 1

        # Walk upward from the line of `cur_code_start` to include contiguous comment lines
        line_start = text.rfind("\n", 0, cur_code_start) + 1
        attach_start = line_start
        while attach_start > 0:
            prev_nl = text.rfind("\n", 0, attach_start - 1)
            prev_line_start = 0 if prev_nl == -1 else prev_nl + 1
            prev_line = text[prev_line_start : attach_start - 1].strip()
            if not prev_line:
                break
            if prev_line.startswith("//") or prev_line.startswith("/*") or prev_line.endswith("*/") or prev_line.startswith("*"):
                attach_start = prev_line_start
            else:
                break

        header_tokens = _extract_header_tokens(text, segments, cur_code_start, end_char_inclusive + 1)
        core_no_vis = _strip_leading_visibility_and_qualifiers(header_tokens)
        if header_tokens:
            items.append(
                RustItemSpan(
                    attach_start=attach_start,
                    code_start=cur_code_start,
                    item_end=end_pos,
                    core_with_vis=header_tokens,
                    core_no_vis=core_no_vis,
                    header_display=" ".join(header_tokens),
                )
            )
        cur_code_start = None
        in_inner_attr = False

    for kind, s, e in segments:
        if kind != "code":
            continue
        i = s
        while i < e:
            ch = text[i]
            if cur_code_start is None:
                if ch.isspace():
                    i += 1
                    continue
                cur_code_start = i
                if text.startswith("#![", i):
                    in_inner_attr = True

            if ch == "{":
                brace_depth += 1
            elif ch == "}":
                brace_depth = max(0, brace_depth - 1)
                if brace_depth == 0 and paren_depth == 0 and bracket_depth == 0 and not in_inner_attr:
                    finish_item(i)
            elif ch == "(":
                paren_depth += 1
            elif ch == ")":
                paren_depth = max(0, paren_depth - 1)
            elif ch == "[":
                bracket_depth += 1
            elif ch == "]":
                bracket_depth = max(0, bracket_depth - 1)
                if in_inner_attr and bracket_depth == 0 and brace_depth == 0 and paren_depth == 0:
                    finish_item(i)
            elif ch == ";" and brace_depth == 0 and paren_depth == 0 and bracket_depth == 0:
                finish_item(i)

            i += 1

    return items


def _strip_angle_generics(tokens: List[str]) -> List[str]:
    """Remove `<...>` generic parameter lists so `fn foo` matches `fn foo<T>` if unqueried."""
    out: List[str] = []
    depth = 0
    for t in tokens:
        if t == "<":
            depth += 1
        elif t == ">" and depth > 0:
            depth -= 1
        elif depth == 0:
            out.append(t)
    return out


def find_unique_rust_item(text: str, item_query: str, rel_file: str, ctx: str) -> RustItemSpan:
    q_full = [tok for tok, _ in tokenize_rust_with_lines(item_query)]
    if not q_full:
        raise VerificationError(f"{ctx}: empty `item` selector for `{rel_file}`")
    q_no_vis = _strip_leading_visibility_and_qualifiers(q_full)
    items = parse_rust_top_level_items(text)

    exact_matches: List[RustItemSpan] = []
    relaxed_matches: List[RustItemSpan] = []

    for it in items:
        if q_full == it.core_with_vis or q_no_vis == it.core_no_vis:
            exact_matches.append(it)
            continue
        # Try without `<...>` generic brackets if query didn't specify `<`
        if "<" not in q_full:
            stripped_vis = _strip_angle_generics(it.core_with_vis)
            stripped_no_vis = _strip_angle_generics(it.core_no_vis)
            if q_full == stripped_vis or q_no_vis == stripped_no_vis:
                relaxed_matches.append(it)
                continue
            # Prefix match for e.g. `use bevy` or `fn foo` (never conflating `impl T` with `impl Trait for T`)
            if (
                len(stripped_no_vis) >= len(q_no_vis)
                and stripped_no_vis[: len(q_no_vis)] == q_no_vis
                and "for" not in stripped_no_vis[len(q_no_vis) :]
            ):
                relaxed_matches.append(it)

    matches = exact_matches if exact_matches else relaxed_matches
    if not matches:
        available = ", ".join(f"`{it.header_display}`" for it in items[:25])
        raise VerificationError(
            f"{ctx}: could not find Rust item `{item_query}` in `{rel_file}`.\n"
            f"  Available top-level items: {available or '(empty file)'}"
        )
    if len(matches) > 1:
        matched_desc = ", ".join(f"`{m.header_display}`" for m in matches)
        raise VerificationError(
            f"{ctx}: ambiguous Rust item `{item_query}` in `{rel_file}` matched {len(matches)} items: "
            f"{matched_desc}. Disambiguate the `item=\"...\"` selector."
        )
    return matches[0]


# ---------------------------------------------------------------------------
# Markdown `@step` Parser & Gates 1, 2, 3
# ---------------------------------------------------------------------------

_ATTR_RE = re.compile(
    r"""([A-Za-z_][A-Za-z0-9_-]*)\s*=\s*(?:"((?:\\.|[^"\\])*)"|'((?:\\.|[^'\\])*)')|([A-Za-z_][A-Za-z0-9_-]*)"""
)
_STEP_COMMENT_RE = re.compile(r"^\s*<!--\s*@step\b(.*?)-->\s*$", re.DOTALL)
_FENCE_OPEN_RE = re.compile(r"^(\s*)(`{3,}|~{3,})(.*)$")
_RUST_BORING_LINE_RE = re.compile(r"^(\s*)# (.*)$")
_RUST_BORING_EMPTY_RE = re.compile(r"^\s*#\s*$")
_RUST_ESCAPED_HASH_RE = re.compile(r"^(\s*)##(.*)$")


def unhide_mdbook_rust_lines(lines: Sequence[str]) -> List[str]:
    """Unhide mdBook/rustdoc `# ` boring lines while keeping `#[...]` and `#![...]` intact."""
    out: List[str] = []
    for line in lines:
        m_boring = _RUST_BORING_LINE_RE.match(line)
        if m_boring:
            out.append(m_boring.group(1) + m_boring.group(2))
            continue
        if _RUST_BORING_EMPTY_RE.match(line):
            out.append("")
            continue
        m_esc = _RUST_ESCAPED_HASH_RE.match(line)
        if m_esc:
            out.append(m_esc.group(1) + "#" + m_esc.group(2))
            continue
        out.append(line)
    return out


def _unescape_attr(val: str) -> str:
    out: List[str] = []
    i = 0
    n = len(val)
    while i < n:
        if val[i] == "\\" and i + 1 < n:
            nxt = val[i + 1]
            if nxt == "n":
                out.append("\n")
            elif nxt == "t":
                out.append("\t")
            elif nxt in ('"', "'", "\\"):
                out.append(nxt)
            else:
                out.append(val[i])
                out.append(nxt)
            i += 2
        else:
            out.append(val[i])
            i += 1
    return "".join(out)


def parse_step_attributes(raw_attr_str: str, ctx: str) -> Dict[str, str]:
    attrs: Dict[str, str] = {}
    pos = 0
    s = raw_attr_str.strip()
    while pos < len(s):
        while pos < len(s) and s[pos].isspace():
            pos += 1
        if pos >= len(s):
            break
        m = _ATTR_RE.match(s, pos)
        if not m:
            raise VerificationError(f"{ctx}: malformed `@step` attribute syntax near `{s[pos:pos+30]}`")
        if m.group(1) is not None:
            key = m.group(1)
            raw_val = m.group(2) if m.group(2) is not None else m.group(3)
            attrs[key] = _unescape_attr(raw_val)
        else:
            flag = m.group(4)
            if flag == "ignore":
                attrs["action"] = "ignore"
            else:
                attrs[flag] = "true"
        pos = m.end()
    return attrs


@dataclass
class StepEvent:
    line_no: int  # 1-based line number of `<!-- @step ... -->`
    end_comment_line: int
    action: str
    attrs: Dict[str, str]
    code_lang: Optional[str] = None
    code_body: Optional[str] = None
    fence_line_no: Optional[int] = None


@dataclass
class ParsedChapterMarkdown:
    path: Path
    steps: List[StepEvent]
    text_fences: List[Tuple[int, str]]
    raw_text: str


def _display_path(p: Path) -> str:
    try:
        return str(p.resolve().relative_to(REPO_ROOT.resolve()))
    except ValueError:
        return str(p)


def parse_markdown_chapter(md_path: Path, expected_slug: str) -> ParsedChapterMarkdown:
    """Parse a Markdown chapter and enforce Gates 1, 2, and 3."""
    if not md_path.exists():
        raise VerificationError(f"Missing Markdown chapter file: {md_path}")

    raw_text = md_path.read_text(encoding="utf-8")
    lines = raw_text.splitlines()
    n = len(lines)

    steps: List[StepEvent] = []
    text_fences: List[Tuple[int, str]] = []
    admonish_stack: List[Tuple[str, int]] = []  # (fence_char, fence_len)
    pending_step: Optional[Tuple[int, int, Dict[str, str]]] = None

    def flush_standalone_pending(before_line_1based: int) -> None:
        nonlocal pending_step
        if pending_step is None:
            return
        s_line, e_line, attrs = pending_step
        ctx = f"{_display_path(md_path)}:{s_line}"
        action = attrs.get("action")
        if action is None and attrs.get("check") == "compile" and "file" not in attrs:
            action = "check_only"
        if action in STANDALONE_ACTIONS:
            _check_gate2_visible_header(lines, s_line, action, attrs, ctx)
            steps.append(
                StepEvent(
                    line_no=s_line,
                    end_comment_line=e_line,
                    action=action,
                    attrs=attrs,
                )
            )
            pending_step = None
            return
        raise VerificationError(
            f"[Gate 1] {ctx}: `<!-- @step ... -->` with action `{action or '(missing)'}` must be "
            f"immediately followed by a ```rust or ```toml code block (saw line {before_line_1based} instead)."
        )

    i = 0
    while i < n:
        line = lines[i]
        stripped = line.strip()

        # Pop closing fence of transparent `admonish` container if matching
        if admonish_stack:
            top_ch, top_len = admonish_stack[-1]
            m_close = re.match(r"^\s*(" + re.escape(top_ch) + r"{" + str(top_len) + r",})\s*$", line)
            if m_close and len(m_close.group(1)) == top_len:
                flush_standalone_pending(i + 1)
                admonish_stack.pop()
                i += 1
                continue

        # Detect `<!-- @step ... -->` (single-line or multi-line HTML comment)
        if re.match(r"^\s*<!--\s*@step\b", line):
            flush_standalone_pending(i + 1)
            start_idx = i
            chunk_lines = [line]
            while "-->" not in chunk_lines[-1]:
                i += 1
                if i >= n:
                    raise VerificationError(
                        f"[Gate 1] {_display_path(md_path)}:{start_idx + 1}: unclosed `<!-- @step` comment"
                    )
                chunk_lines.append(lines[i])
            joined = "\n".join(chunk_lines)
            m_step = _STEP_COMMENT_RE.match(joined)
            ctx = f"{_display_path(md_path)}:{start_idx + 1}"
            if not m_step:
                raise VerificationError(
                    f"[Gate 1] {ctx}: `<!-- @step ... -->` must stand on its own line(s)"
                )
            attrs = parse_step_attributes(m_step.group(1), ctx)
            pending_step = (start_idx + 1, i + 1, attrs)
            i += 1
            continue

        # Detect opening code/container fence
        m_open = _FENCE_OPEN_RE.match(line)
        if m_open:
            fence_str = m_open.group(2)
            fence_ch = fence_str[0]
            fence_len = len(fence_str)
            info_str = m_open.group(3).strip()
            lang_token = info_str.split()[0].split(",")[0].lower() if info_str else ""

            # Transparent mdBook `admonish` callout block — scan inside it!
            if lang_token == "admonish":
                flush_standalone_pending(i + 1)
                admonish_stack.append((fence_ch, fence_len))
                i += 1
                continue

            # Regular fenced code block: scan until closing fence
            fence_open_line = i + 1
            body_lines: List[str] = []
            i += 1
            close_re = re.compile(r"^\s*" + re.escape(fence_ch) + r"{" + str(fence_len) + r",}\s*$")
            while i < n and not close_re.match(lines[i]):
                body_lines.append(lines[i])
                i += 1
            if i >= n:
                raise VerificationError(
                    f"{_display_path(md_path)}:{fence_open_line}: unclosed `{fence_str}{info_str}` fence"
                )
            effective_lines = (
                unhide_mdbook_rust_lines(body_lines)
                if lang_token in ("rust", "rs")
                else body_lines
            )
            code_body = "\n".join(effective_lines) + ("\n" if effective_lines else "")

            if lang_token in ("text", "plaintext", ""):
                text_fences.append((fence_open_line, code_body))

            is_rust_or_toml = lang_token in ("rust", "rs", "toml")
            if is_rust_or_toml:
                if pending_step is None:
                    raise VerificationError(
                        f"[Gate 1] {_display_path(md_path)}:{fence_open_line}: unannotated "
                        f"```{info_str} code block! Every Rust/TOML block MUST have an `<!-- @step ... -->` "
                        f"directive immediately above it (use `<!-- @step ignore -->` only for purely "
                        f"illustrative snippets)."
                    )
                s_line, e_line, attrs = pending_step
                pending_step = None
                ctx = f"{_display_path(md_path)}:{s_line}"

                if fence_open_line - e_line > 2:
                    raise VerificationError(
                        f"[Gate 1] {ctx}: `<!-- @step ... -->` must be immediately above the "
                        f"```{info_str} fence at line {fence_open_line} (found {fence_open_line - e_line - 1} "
                        f"intervening lines)."
                    )

                action = attrs.get("action")
                if action is None:
                    raise VerificationError(
                        f"[Gate 1] {ctx}: `@step` above ```{info_str} block must specify `action=\"...\"` "
                        f"or `ignore`."
                    )
                if action in STANDALONE_ACTIONS:
                    raise VerificationError(
                        f"[Gate 1] {ctx}: standalone action `{action}` cannot wrap a ```{info_str} block."
                    )
                if action not in CODE_BLOCK_ACTIONS:
                    raise VerificationError(
                        f"[Gate 1] {ctx}: unknown `@step` action `{action}`. "
                        f"Supported: {sorted(CODE_BLOCK_ACTIONS | STANDALONE_ACTIONS)}"
                    )

                _check_gate2_visible_header(lines, s_line, action, attrs, ctx)
                steps.append(
                    StepEvent(
                        line_no=s_line,
                        end_comment_line=e_line,
                        action=action,
                        attrs=attrs,
                        code_lang=lang_token,
                        code_body=code_body,
                        fence_line_no=fence_open_line,
                    )
                )
            else:
                if pending_step is not None:
                    s_line, e_line, attrs = pending_step
                    action = attrs.get("action")
                    if action is None and attrs.get("check") == "compile" and "file" not in attrs:
                        flush_standalone_pending(fence_open_line)
                    elif action in STANDALONE_ACTIONS:
                        flush_standalone_pending(fence_open_line)
                    else:
                        raise VerificationError(
                            f"[Gate 1] {_display_path(md_path)}:{s_line}: `@step` precedes a "
                            f"non-Rust/TOML ```{info_str} block at line {fence_open_line}."
                        )

            i += 1
            continue

        # Blank line between `<!-- @step ... -->` and its code block is allowed (at most 1 blank line)
        if pending_step is not None and stripped != "":
            flush_standalone_pending(i + 1)

        i += 1

    flush_standalone_pending(n + 1)

    # Gate 3: Check `my_xpbd/` directory tree (` ```text `) AND chapter-end GitHub reference link!
    rel_md = _display_path(md_path)
    has_my_xpbd_tree = any(
        ("my_xpbd" in body and "Cargo.toml" in body and "src" in body)
        for _, body in text_fences
    )
    if not has_my_xpbd_tree:
        raise VerificationError(
            f"[Gate 3] {rel_md}: missing a ```text directory-tree block showing `my_xpbd/` "
            f"(including `Cargo.toml` and `src/`)."
        )

    expected_url = f"https://github.com/VitalyAnkh/bevy_newton/tree/main/chapters/{expected_slug}"
    if expected_url not in raw_text:
        raise VerificationError(
            f"[Gate 3] {rel_md}: missing chapter-end reference crate link `{expected_url}`."
        )

    return ParsedChapterMarkdown(
        path=md_path,
        steps=steps,
        text_fences=text_fences,
        raw_text=raw_text,
    )


def _check_gate2_visible_header(
    lines: List[str],
    step_line_1based: int,
    action: str,
    attrs: Dict[str, str],
    ctx: str,
) -> None:
    """Gate 2: Every non-`ignore` file-mutating `@step` must visibly show `file` within 1-6 lines above."""
    if action in ("ignore", "check_only"):
        return
    target_file = attrs.get("file", "").strip()
    if not target_file:
        raise VerificationError(f"[Gate 2] {ctx}: `@step` action `{action}` requires `file=\"...\"`.")
    if target_file.startswith("/") or ".." in Path(target_file).parts:
        raise VerificationError(f"[Gate 2] {ctx}: `file=\"{target_file}\"` must be a clean relative path.")

    # Inspect 1..6 lines immediately above `step_line_1based` (0-based index `step_line_1based - 1`)
    end_idx = step_line_1based - 1
    start_idx = max(0, end_idx - 6)
    window_raw = "\n".join(lines[start_idx:end_idx])
    # Strip any HTML comments so hidden comments cannot satisfy the visible-context requirement!
    window_visible = re.sub(r"<!--.*?-->", "", window_raw, flags=re.DOTALL)
    if target_file not in window_visible:
        raise VerificationError(
            f"[Gate 2] {ctx}: target file `{target_file}` is NOT visibly mentioned within 1-6 lines "
            f"above `<!-- @step ... -->`! Human readers cannot see HTML comments — add a visible "
            f"context line such as `**`{target_file}`**` right above `<!-- @step ... -->`."
        )


# ---------------------------------------------------------------------------
# Workspace Step Execution & Cargo Helpers (Gates 4, 5, 6)
# ---------------------------------------------------------------------------


def apply_step_to_workspace(
    ws_dir: Path,
    step: StepEvent,
    md_rel: Path,
    target_dir: Path,
    network_mode: str,
) -> bool:
    """Apply a single `StepEvent` to `ws_dir`. Returns True if a compile check ran."""
    ctx = f"{md_rel}:{step.line_no}"
    action = step.action
    attrs = step.attrs

    if action == "ignore":
        return False

    if action == "check_only":
        run_cargo_check(ws_dir, target_dir, network_mode, f"{ctx} (check=\"compile\")")
        return True

    rel_file = attrs["file"].strip()
    file_path = ws_dir / rel_file

    if action == "write":
        assert step.code_body is not None
        file_path.parent.mkdir(parents=True, exist_ok=True)
        file_path.write_text(step.code_body, encoding="utf-8")

    elif action == "delete_file":
        if not file_path.exists():
            raise VerificationError(f"{ctx}: `delete_file` target `{rel_file}` does not exist")
        file_path.unlink()

    else:
        if not file_path.exists():
            raise VerificationError(
                f"{ctx}: `{action}` target `{rel_file}` does not exist yet in workspace "
                f"(use `action=\"write\"` when creating a file for the first time)."
            )
        cur_text = file_path.read_text(encoding="utf-8")

        if action == "append":
            assert step.code_body is not None
            sep = "" if (not cur_text or cur_text.endswith("\n\n")) else ("\n" if cur_text.endswith("\n") else "\n\n")
            file_path.write_text(cur_text + sep + step.code_body, encoding="utf-8")

        elif action == "prepend":
            assert step.code_body is not None
            sep = "\n" if not step.code_body.endswith("\n\n") else ""
            file_path.write_text(step.code_body + sep + cur_text, encoding="utf-8")

        elif action == "replace_item":
            assert step.code_body is not None
            item_sel = attrs.get("item", "").strip()
            if not item_sel:
                raise VerificationError(f"{ctx}: `replace_item` requires `item=\"...\"`")
            span = find_unique_rust_item(cur_text, item_sel, rel_file, ctx)
            replacement = step.code_body
            if not replacement.endswith("\n"):
                replacement += "\n"
            new_text = cur_text[: span.attach_start] + replacement + cur_text[span.item_end :]
            file_path.write_text(new_text, encoding="utf-8")

        elif action == "delete_item":
            item_sel = attrs.get("item", "").strip()
            if not item_sel:
                raise VerificationError(f"{ctx}: `delete_item` requires `item=\"...\"`")
            span = find_unique_rust_item(cur_text, item_sel, rel_file, ctx)
            new_text = cur_text[: span.attach_start] + cur_text[span.item_end :]
            file_path.write_text(new_text, encoding="utf-8")

        elif action == "insert_after_item":
            assert step.code_body is not None
            item_sel = attrs.get("item", "").strip()
            if not item_sel:
                raise VerificationError(f"{ctx}: `insert_after_item` requires `item=\"...\"`")
            span = find_unique_rust_item(cur_text, item_sel, rel_file, ctx)
            ins = step.code_body if step.code_body.endswith("\n") else step.code_body + "\n"
            new_text = cur_text[: span.item_end] + "\n" + ins + cur_text[span.item_end :]
            file_path.write_text(new_text, encoding="utf-8")

        elif action == "insert_before_item":
            assert step.code_body is not None
            item_sel = attrs.get("item", "").strip()
            if not item_sel:
                raise VerificationError(f"{ctx}: `insert_before_item` requires `item=\"...\"`")
            span = find_unique_rust_item(cur_text, item_sel, rel_file, ctx)
            ins = step.code_body if step.code_body.endswith("\n") else step.code_body + "\n"
            new_text = cur_text[: span.attach_start] + ins + "\n" + cur_text[span.attach_start :]
            file_path.write_text(new_text, encoding="utf-8")

        elif action == "replace_between":
            assert step.code_body is not None
            start_marker = attrs.get("start")
            end_marker = attrs.get("end")
            if not start_marker or not end_marker:
                raise VerificationError(f"{ctx}: `replace_between` requires `start=\"...\"` and `end=\"...\"`")
            cur_lines = cur_text.splitlines(keepends=True)
            s_matches = [idx for idx, l in enumerate(cur_lines) if start_marker in l]
            if len(s_matches) != 1:
                raise VerificationError(
                    f"{ctx}: `replace_between` start marker `{start_marker}` matched {len(s_matches)} lines in `{rel_file}` (must match 1)"
                )
            s_idx = s_matches[0]
            e_idx = None
            for idx in range(s_idx, len(cur_lines)):
                if end_marker in cur_lines[idx]:
                    e_idx = idx
                    break
            if e_idx is None:
                raise VerificationError(
                    f"{ctx}: `replace_between` end marker `{end_marker}` not found after line {s_idx + 1} in `{rel_file}`"
                )
            rep = step.code_body if step.code_body.endswith("\n") else step.code_body + "\n"
            new_text = "".join(cur_lines[:s_idx]) + rep + "".join(cur_lines[e_idx + 1 :])
            file_path.write_text(new_text, encoding="utf-8")

        elif action in ("insert_after", "insert_before"):
            assert step.code_body is not None
            anchor = attrs.get("anchor")
            if not anchor:
                raise VerificationError(f"{ctx}: `{action}` requires `anchor=\"...\"`")
            cur_lines = cur_text.splitlines(keepends=True)
            a_matches = [idx for idx, l in enumerate(cur_lines) if anchor in l]
            if len(a_matches) != 1:
                raise VerificationError(
                    f"{ctx}: `{action}` anchor `{anchor}` matched {len(a_matches)} lines in `{rel_file}` (must match 1)"
                )
            a_idx = a_matches[0]
            ins = step.code_body if step.code_body.endswith("\n") else step.code_body + "\n"
            if action == "insert_after":
                new_text = "".join(cur_lines[: a_idx + 1]) + ins + "".join(cur_lines[a_idx + 1 :])
            else:
                new_text = "".join(cur_lines[:a_idx]) + ins + "".join(cur_lines[a_idx:])
            file_path.write_text(new_text, encoding="utf-8")

        elif action == "replace_exact":
            assert step.code_body is not None
            target = attrs.get("target")
            if not target:
                raise VerificationError(f"{ctx}: `replace_exact` requires `target=\"...\"`")
            count = cur_text.count(target)
            if count != 1:
                raise VerificationError(
                    f"{ctx}: `replace_exact` target matched {count} times in `{rel_file}` (must match 1)"
                )
            rep = step.code_body.rstrip("\n") if "\n" not in target else step.code_body
            file_path.write_text(cur_text.replace(target, rep, 1), encoding="utf-8")

        else:
            raise VerificationError(f"{ctx}: unhandled action `{action}`")

    if attrs.get("check") == "compile":
        run_cargo_check(ws_dir, target_dir, network_mode, f"{ctx} (check=\"compile\")")
        return True
    return False


def list_workspace_source_files(root: Path) -> Dict[str, Path]:
    """List all tracked crate source files under `root` (ignoring `Cargo.lock` and `target/`)."""
    files: Dict[str, Path] = {}
    for p in sorted(root.rglob("*")):
        if not p.is_file():
            continue
        rel = p.relative_to(root).as_posix()
        if rel == "Cargo.lock" or rel.startswith("target/") or rel == "tests/verify_runtime.rs":
            continue
        files[rel] = p
    return files


def check_gate4_token_parity(ws_dir: Path, ref_dir: Path, label: str) -> None:
    """Gate 4: 1-to-1 file set match AND 100% comment-stripped token parity against `ref_dir`."""
    ws_files = list_workspace_source_files(ws_dir)
    ref_files = list_workspace_source_files(ref_dir)

    ws_set = set(ws_files.keys())
    ref_set = set(ref_files.keys())
    if ws_set != ref_set:
        missing = sorted(ref_set - ws_set)
        extra = sorted(ws_set - ref_set)
        raise VerificationError(
            f"[Gate 4] {label}: replayed file tree does not match `{_display_path(ref_dir)}`!\n"
            f"  Missing files: {missing or 'none'}\n"
            f"  Extra files:   {extra or 'none'}"
        )

    for rel in sorted(ref_set):
        ws_text = ws_files[rel].read_text(encoding="utf-8")
        ref_text = ref_files[rel].read_text(encoding="utf-8")
        ws_toks = tokenize_file_for_parity(rel, ws_text)
        ref_toks = tokenize_file_for_parity(rel, ref_text)

        ws_only = [t for t, _ in ws_toks]
        ref_only = [t for t, _ in ref_toks]
        if ws_only != ref_only:
            # Find exact first differing token index for an actionable diagnostic
            diff_idx = 0
            limit = min(len(ws_only), len(ref_only))
            while diff_idx < limit and ws_only[diff_idx] == ref_only[diff_idx]:
                diff_idx += 1
            ws_line = ws_toks[diff_idx][1] if diff_idx < len(ws_toks) else (ws_toks[-1][1] if ws_toks else 1)
            ref_line = ref_toks[diff_idx][1] if diff_idx < len(ref_toks) else (ref_toks[-1][1] if ref_toks else 1)
            ws_ctx = " ".join(ws_only[max(0, diff_idx - 5) : diff_idx + 8])
            ref_ctx = " ".join(ref_only[max(0, diff_idx - 5) : diff_idx + 8])
            raise VerificationError(
                f"[Gate 4] {label}: token mismatch in `{rel}` against `{_display_path(ref_dir)}/{rel}` "
                f"at token #{diff_idx} (replayed line ~{ws_line}, reference line ~{ref_line}):\n"
                f"  Replayed tokens:  ... {ws_ctx} ...\n"
                f"  Reference tokens: ... {ref_ctx} ..."
            )


def _run_cargo_cmd(
    args: Sequence[str],
    cwd: Path,
    target_dir: Path,
    network_mode: str,
    label: str,
) -> None:
    if ROOT_CARGO_LOCK.exists():
        shutil.copy2(ROOT_CARGO_LOCK, cwd / "Cargo.lock")

    env = os.environ.copy()
    env["CARGO_TARGET_DIR"] = str(target_dir)
    env["CARGO_TERM_COLOR"] = "never"
    env["CARGO_INCREMENTAL"] = "0"

    # Evict only `my_xpbd`'s own cached artifacts (<30ms) while preserving all Bevy/Serde deps,
    # preventing stale mtime fingerprints across rapid sub-second @step edits or temp dirs.
    subprocess.run(
        ["cargo", "clean", "--offline", "-p", "my_xpbd"],
        cwd=str(cwd),
        env=env,
        text=True,
        capture_output=True,
    )

    def invoke(use_offline: bool) -> subprocess.CompletedProcess[str]:
        if use_offline:
            cmd = ["cargo", args[0], "--offline", *args[1:]]
        else:
            cmd = ["cargo", *args]
        return subprocess.run(
            cmd,
            cwd=str(cwd),
            env=env,
            text=True,
            capture_output=True,
        )

    if network_mode == "offline":
        res = invoke(True)
    elif network_mode == "online":
        res = invoke(False)
    else:
        # `auto`: prefer instant `--offline` when local registry cache is populated, fallback cleanly on CI
        res = invoke(True)
        if res.returncode != 0 and (
            "--offline" in res.stderr
            or "attempting to make an HTTP request" in res.stderr
            or "no matching package named" in res.stderr
        ):
            res = invoke(False)

    if res.returncode != 0:
        tail = "\n".join((res.stdout + "\n" + res.stderr).strip().splitlines()[-45:])
        raise VerificationError(f"{label}: `cargo {' '.join(args)}` failed:\n{tail}")


def run_cargo_check(ws_dir: Path, target_dir: Path, network_mode: str, label: str) -> None:
    _run_cargo_cmd(["check", "--all-targets"], ws_dir, target_dir, network_mode, f"[Gate 5] {label}")


def run_gate6_runtime_test(
    ws_dir: Path,
    ch_idx: int,
    target_dir: Path,
    network_mode: str,
    label: str,
) -> None:
    """Gate 6: Inject ephemeral `tests/verify_runtime.rs`, execute headless physics assertions, and clean up."""
    test_dir = ws_dir / "tests"
    test_file = test_dir / "verify_runtime.rs"
    existed_dir = test_dir.exists()
    test_dir.mkdir(parents=True, exist_ok=True)
    try:
        test_file.write_text(RUNTIME_TESTS[ch_idx].lstrip(), encoding="utf-8")
        _run_cargo_cmd(
            ["test", "--test", "verify_runtime", "--", "--nocapture"],
            ws_dir,
            target_dir,
            network_mode,
            f"[Gate 6] {label}",
        )
    finally:
        if test_file.exists():
            test_file.unlink()
        if not existed_dir and test_dir.exists() and not any(test_dir.iterdir()):
            test_dir.rmdir()


# ---------------------------------------------------------------------------
# End-to-End Verification Orchestrators
# ---------------------------------------------------------------------------


def seed_workspace_from_reference(ws_dir: Path, ref_dir: Path) -> None:
    if not ref_dir.exists():
        raise VerificationError(f"Reference chapter directory missing: {ref_dir}")
    for rel, src_path in list_workspace_source_files(ref_dir).items():
        dst = ws_dir / rel
        dst.parent.mkdir(parents=True, exist_ok=True)
        shutil.copyfile(src_path, dst)


def verify_reference_crates_only(
    from_ch: int,
    upto_ch: int,
    target_dir: Path,
    network_mode: str,
) -> None:
    print(f"=== Verifying reference chapter crates ch{from_ch:02d}..ch{upto_ch:02d} (Gates 5 & 6) ===")
    target_dir.mkdir(parents=True, exist_ok=True)

    for ch_idx, _, slug in CHAPTER_SPECS:
        if not (from_ch <= ch_idx <= upto_ch):
            continue
        ref_dir = CHAPTERS_DIR / slug
        if not ref_dir.exists():
            raise VerificationError(f"Missing reference crate directory: {ref_dir}")
        if (ref_dir / "Cargo.lock").exists() or (ref_dir / "target").exists():
            raise VerificationError(
                f"`{_display_path(ref_dir)}` must not contain checked-in `Cargo.lock` or `target/`!"
            )

        with tempfile.TemporaryDirectory(prefix=f"bevy_newton_ref_{slug}_") as tmp:
            ws_dir = Path(tmp) / "my_xpbd"
            ws_dir.mkdir(parents=True, exist_ok=True)
            seed_workspace_from_reference(ws_dir, ref_dir)

            label = f"chapters/{slug}"
            print(f"  -> [{slug}] Gate 5: cargo check --all-targets ...", flush=True)
            run_cargo_check(ws_dir, target_dir, network_mode, label)
            print(f"  -> [{slug}] Gate 6: cargo test --test verify_runtime ...", flush=True)
            run_gate6_runtime_test(ws_dir, ch_idx, target_dir, network_mode, label)
            print(f"  [PASS] {slug} (files={len(list_workspace_source_files(ref_dir))})", flush=True)


def verify_language_track(
    lang: str,
    from_ch: int,
    upto_ch: int,
    target_dir: Path,
    network_mode: str,
) -> None:
    print(f"\n=== Verifying `{lang}` tutorial track: chapters {from_ch:02d}..{upto_ch:02d} (All 6 Gates) ===")
    target_dir.mkdir(parents=True, exist_ok=True)

    with tempfile.TemporaryDirectory(prefix=f"bevy_newton_replay_{lang}_") as tmp:
        ws_dir = Path(tmp) / "my_xpbd"
        ws_dir.mkdir(parents=True, exist_ok=True)

        if from_ch > 0:
            prev_slug = CHAPTER_SPECS[from_ch - 1][2]
            prev_ref = CHAPTERS_DIR / prev_slug
            print(f"  Seeding initial workspace from `chapters/{prev_slug}` (--from {from_ch})", flush=True)
            seed_workspace_from_reference(ws_dir, prev_ref)

        for ch_idx, md_name, slug in CHAPTER_SPECS:
            if not (from_ch <= ch_idx <= upto_ch):
                continue
            md_path = BOOK_DIR / lang / "src" / md_name
            md_rel = md_path.relative_to(REPO_ROOT)
            ref_dir = CHAPTERS_DIR / slug

            parsed = parse_markdown_chapter(md_path, slug)
            mutating_count = sum(1 for s in parsed.steps if s.action not in ("ignore", "check_only"))
            ignored_count = sum(1 for s in parsed.steps if s.action == "ignore")

            milestone_checks = 0
            for step in parsed.steps:
                if apply_step_to_workspace(ws_dir, step, md_rel, target_dir, network_mode):
                    milestone_checks += 1

            label = f"{lang}/{md_name} ({slug})"
            check_gate4_token_parity(ws_dir, ref_dir, label)
            run_cargo_check(ws_dir, target_dir, network_mode, label)
            run_gate6_runtime_test(ws_dir, ch_idx, target_dir, network_mode, label)

            print(
                f"  [PASS] {label}: steps={mutating_count}, ignored={ignored_count}, "
                f"mid_checks={milestone_checks}, files={len(list_workspace_source_files(ws_dir))}",
                flush=True,
            )


def main(argv: Optional[Sequence[str]] = None) -> int:
    parser = argparse.ArgumentParser(
        description="Replay and verify bevy_newton progressive tutorial chapters across all 6 gates."
    )
    parser.add_argument(
        "--from",
        dest="from_ch",
        type=int,
        default=0,
        choices=range(0, 9),
        help="First chapter index to verify (0..8, default: 0).",
    )
    parser.add_argument(
        "--upto",
        dest="upto_ch",
        type=int,
        default=8,
        choices=range(0, 9),
        help="Last chapter index to verify inclusive (0..8, default: 8).",
    )
    parser.add_argument(
        "--lang",
        choices=("zh", "en", "all"),
        default="all",
        help="Tutorial language track to replay (`zh`, `en`, or `all`; default: `all`).",
    )
    parser.add_argument(
        "--crates-only",
        action="store_true",
        help="Verify only `chapters/ch00..ch08` reference crates (Gates 5 & 6) without Markdown replay.",
    )
    parser.add_argument(
        "--network",
        choices=("auto", "offline", "online"),
        default="auto",
        help="Cargo network mode (`auto` tries `--offline` first, then falls back to online).",
    )
    parser.add_argument(
        "--target-dir",
        type=Path,
        default=DEFAULT_TARGET_DIR,
        help=f"Shared Cargo build cache directory (default: {DEFAULT_TARGET_DIR}).",
    )
    args = parser.parse_args(argv)

    if args.from_ch > args.upto_ch:
        parser.error(f"--from ({args.from_ch}) cannot exceed --upto ({args.upto_ch})")

    try:
        if args.crates_only:
            verify_reference_crates_only(args.from_ch, args.upto_ch, args.target_dir, args.network)
        else:
            langs = ("zh", "en") if args.lang == "all" else (args.lang,)
            for lang in langs:
                verify_language_track(lang, args.from_ch, args.upto_ch, args.target_dir, args.network)
    except VerificationError as exc:
        print(f"\n[VERIFY FAILED]\n{exc}", file=sys.stderr)
        return 1

    print("\nALL VERIFICATION GATES PASSED!")
    return 0


if __name__ == "__main__":
    sys.exit(main())
