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

pub const DELTA_TIME: f32 = 1.0 / 60.0;
pub const DEFAULT_SUBSTEPS: u32 = 12;

#[derive(Debug, Default)]
pub struct NewtonPlugin;

impl Plugin for NewtonPlugin {
    fn build(&self, app: &mut App) {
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
            .register_type::<Compliance>()
            .register_type::<DistanceJoint>()
            .register_type::<Gravity>()
            .register_type::<SubstepCount>()
            .register_type::<SubstepDt>()
            .register_type::<PhysicsPaused>()
            .register_type::<PhysicsStepOnce>();

        app.init_resource::<Gravity>()
            .init_resource::<SubstepCount>()
            .init_resource::<SubstepDt>()
            .init_resource::<PhysicsPaused>()
            .init_resource::<PhysicsStepOnce>()
            .init_resource::<CollisionPairs>()
            .init_resource::<Contacts>()
            .insert_resource(Time::<Fixed>::from_seconds(DELTA_TIME as f64));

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
