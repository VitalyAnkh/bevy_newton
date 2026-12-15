//! `bevy_newton` — A 2D Extended Position-Based Dynamics (XPBD) rigid-body physics engine
//! built from scratch on modern Bevy (`0.20`).
//!
//! Covers particle dynamics, static & dynamic oriented boxes (4-axis SAT + Sutherland-Hodgman
//! contact clipping), substepping (`PhysicsSubstepSchedule`), 2D rotor orientation `Rot(cos, sin)`
//! with generalized rotational inverse mass, Coulomb static & dynamic friction, XPBD compliance
//! (`Compliance` & `DistanceJoint`), and interactive `Gizmos` debugging + JSON world snapshots.

use bevy::{ecs::schedule::ScheduleBuildSettings, prelude::*};

pub mod builders;
pub mod collision;
pub mod components;
pub mod debug;
pub mod friction;
pub mod integrator;
pub mod rotation;
pub mod solver;

pub use builders::*;
pub use collision::*;
pub use components::*;
pub use debug::*;
pub use friction::*;
pub use integrator::*;
pub use rotation::*;
pub use solver::*;

/// Default fixed physics step duration (`60 Hz`).
pub const DELTA_TIME: f32 = 1.0 / 60.0;

/// Default number of XPBD substeps per `FixedUpdate` tick (`sub_dt = 1 / 720 s`).
pub const DEFAULT_SUBSTEPS: u32 = 12;

/// Core 2D XPBD physics plugin for Bevy `0.20`.
#[derive(Debug, Default)]
pub struct NewtonPlugin;

impl Plugin for NewtonPlugin {
    fn build(&self, app: &mut App) {
        // Register reflection metadata for inspectors, scenes, and tooling.
        app.register_type::<Pos>()
            .register_type::<PrevPos>()
            .register_type::<Rot>()
            .register_type::<PrevRot>()
            .register_type::<Vel>()
            .register_type::<PreSolveVel>()
            .register_type::<AngVel>()
            .register_type::<PreSolveAngVel>()
            .register_type::<Mass>()
            .register_type::<MomentOfInertia>()
            .register_type::<Restitution>()
            .register_type::<Friction>()
            .register_type::<CircleCollider>()
            .register_type::<BoxCollider>()
            .register_type::<Collider>()
            .register_type::<Aabb>()
            .register_type::<DynamicBody>()
            .register_type::<StaticBody>()
            .register_type::<RigidBody>()
            .register_type::<Compliance>()
            .register_type::<DistanceJoint>()
            .register_type::<Gravity>()
            .register_type::<SubstepCount>()
            .register_type::<SubstepDt>()
            .register_type::<PhysicsPaused>()
            .register_type::<PhysicsStepOnce>();

        // Initialize solver resources and fixed-timestep clock.
        app.init_resource::<Gravity>()
            .init_resource::<SubstepCount>()
            .init_resource::<SubstepDt>()
            .init_resource::<PhysicsPaused>()
            .init_resource::<PhysicsStepOnce>()
            .init_resource::<CollisionPairs>()
            .init_resource::<Contacts>()
            .insert_resource(Time::<Fixed>::from_seconds(DELTA_TIME as f64));

        // Configure dedicated inner substep schedule (`N` iterations per FixedUpdate tick).
        let mut substep_schedule = Schedule::new(PhysicsSubstepSchedule);
        substep_schedule.set_build_settings(ScheduleBuildSettings::default());
        substep_schedule.configure_sets(
            (
                SubstepSet::Integrate,
                SubstepSet::SolvePositions,
                SubstepSet::UpdateVelocities,
                SubstepSet::SolveVelocities,
            )
                .chain(),
        );
        substep_schedule.add_systems(integrate.in_set(SubstepSet::Integrate));
        substep_schedule.add_systems(
            (solve_positions, solve_distance_joints)
                .chain()
                .in_set(SubstepSet::SolvePositions),
        );
        substep_schedule.add_systems(update_velocities.in_set(SubstepSet::UpdateVelocities));
        substep_schedule.add_systems(solve_velocities.in_set(SubstepSet::SolveVelocities));
        app.add_schedule(substep_schedule);

        // Configure top-level `FixedUpdate` pipeline gated by `physics_should_run`.
        app.configure_sets(
            FixedUpdate,
            (
                PhysicsSet::Broadphase,
                PhysicsSet::Substeps,
                PhysicsSet::SyncTransforms,
            )
                .chain()
                .run_if(physics_should_run),
        );

        app.add_systems(
            FixedUpdate,
            (update_aabbs, collect_collision_pairs)
                .chain()
                .in_set(PhysicsSet::Broadphase),
        );
        app.add_systems(
            FixedUpdate,
            run_substep_schedule.in_set(PhysicsSet::Substeps),
        );
        app.add_systems(
            FixedUpdate,
            (sync_transforms, consume_step_once)
                .chain()
                .in_set(PhysicsSet::SyncTransforms),
        );
    }
}
