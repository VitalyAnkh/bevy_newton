use std::path::{Path, PathBuf};

use bevy::{
    color::palettes::css::{AQUA, CORAL, GOLD, LIME, MAGENTA, ORANGE_RED, SLATE_GRAY, WHITE},
    math::{Isometry2d, Rot2},
    prelude::*,
};
use serde::{Deserialize, Serialize};

use crate::{
    builders::{DynamicBoxBuilder, DynamicCircleBuilder},
    collision::update_aabbs,
    components::{
        Aabb, AngVel, BoxCollider, CircleCollider, Collider, Compliance, DistanceJoint,
        DynamicBody, Friction, Gravity, Mass, MomentOfInertia, PhysicsPaused, PhysicsStepOnce, Pos,
        PreSolveAngVel, PreSolveVel, PrevPos, Restitution, RigidBody, StaticBody, SubstepCount,
        Vel,
    },
    integrator::sync_transforms,
    rotation::{PrevRot, Rot},
    solver::Contacts,
};

/// Configuration resource for [`NewtonDebugPlugin`].
#[derive(Resource, Debug, Clone)]
pub struct DebugGizmoConfig {
    pub show_colliders: bool,
    pub show_velocities: bool,
    pub show_contacts: bool,
    pub show_com_axes: bool,
    pub show_aabbs: bool,
    pub show_joints: bool,
    pub velocity_scale: f32,
    pub normal_scale: f32,
    pub enable_controls: bool,
    pub enable_mouse_spawn: bool,
    pub enable_hud: bool,
    pub snapshot_path: PathBuf,
}

impl Default for DebugGizmoConfig {
    fn default() -> Self {
        Self {
            show_colliders: true,
            show_velocities: true,
            show_contacts: true,
            show_com_axes: true,
            show_aabbs: false,
            show_joints: true,
            velocity_scale: 0.18,
            normal_scale: 0.45,
            enable_controls: true,
            enable_mouse_spawn: true,
            enable_hud: true,
            snapshot_path: PathBuf::from("/tmp/bevy_newton_snapshot.json"),
        }
    }
}

/// Serializable state of a single physics body in a [`PhysicsSnapshot`].
#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
pub struct BodySnapshot {
    pub is_static: bool,
    pub pos: Vec2,
    pub prev_pos: Vec2,
    pub rot: Rot,
    pub prev_rot: Rot,
    pub vel: Vec2,
    pub pre_solve_vel: Vec2,
    pub ang_vel: f32,
    pub pre_solve_ang_vel: f32,
    pub mass: f32,
    pub inertia: f32,
    pub restitution: f32,
    pub friction: Friction,
    pub compliance: f32,
    pub collider: Collider,
    pub color_rgba: Option<[f32; 4]>,
}

/// Serializable state of a [`DistanceJoint`] referencing body indices in [`PhysicsSnapshot::bodies`].
#[derive(Debug, Clone, Copy, PartialEq, Serialize, Deserialize)]
pub struct JointSnapshot {
    pub body_a: usize,
    pub body_b: usize,
    pub local_anchor_a: Vec2,
    pub local_anchor_b: Vec2,
    pub rest_length: f32,
    pub damping: f32,
    pub lambda: f32,
    pub compliance: f32,
}

/// Complete deterministic snapshot of the physics world (bodies, joints, gravity, substeps).
#[derive(Debug, Clone, Default, PartialEq, Serialize, Deserialize)]
pub struct PhysicsSnapshot {
    pub gravity: Vec2,
    pub substeps: u32,
    pub bodies: Vec<BodySnapshot>,
    pub joints: Vec<JointSnapshot>,
}

impl PhysicsSnapshot {
    /// Capture every physics body, joint, and global solver parameter from `world`.
    pub fn capture(world: &mut World) -> Self {
        let gravity = world.get_resource::<Gravity>().copied().unwrap_or_default().0;
        let substeps = world
            .get_resource::<SubstepCount>()
            .copied()
            .unwrap_or_default()
            .0;

        let mut entity_list: Vec<(Entity, BodySnapshot)> = Vec::new();
        {
            let mut query = world.query::<(
                Entity,
                &Pos,
                Option<&PrevPos>,
                Option<&Rot>,
                Option<&PrevRot>,
                Option<&Vel>,
                Option<&PreSolveVel>,
                Option<&AngVel>,
                Option<&PreSolveAngVel>,
                Option<&Mass>,
                Option<&MomentOfInertia>,
                Option<&Restitution>,
                Option<&Friction>,
                Option<&Compliance>,
                Option<&StaticBody>,
            )>();

            let raw_entities: Vec<Entity> = query.iter(world).map(|item| item.0).collect();
            for entity in raw_entities {
                let col = world.get::<Collider>(entity);
                let circle = world.get::<CircleCollider>(entity);
                let rbox = world.get::<BoxCollider>(entity);
                let Some(collider) = Collider::resolve(col, circle, rbox) else {
                    continue;
                };

                let pos = world.get::<Pos>(entity).copied().unwrap_or_default().0;
                let prev_pos = world
                    .get::<PrevPos>(entity)
                    .map_or(pos, |p| p.0);
                let rot = world.get::<Rot>(entity).copied().unwrap_or(Rot::ZERO);
                let prev_rot = world
                    .get::<PrevRot>(entity)
                    .map_or(rot, |r| r.0);
                let vel = world.get::<Vel>(entity).map_or(Vec2::ZERO, |v| v.0);
                let pre_solve_vel = world
                    .get::<PreSolveVel>(entity)
                    .map_or(vel, |v| v.0);
                let ang_vel = world.get::<AngVel>(entity).map_or(0.0, |w| w.0);
                let pre_solve_ang_vel = world
                    .get::<PreSolveAngVel>(entity)
                    .map_or(ang_vel, |w| w.0);
                let mass_opt = world.get::<Mass>(entity).copied();
                let is_static = world.get::<StaticBody>(entity).is_some()
                    || matches!(world.get::<RigidBody>(entity), Some(RigidBody::Static))
                    || mass_opt.is_none_or(|m| m.inv() == 0.0);
                let mass = mass_opt.map_or(0.0, |m| m.0);
                let inertia = world
                    .get::<MomentOfInertia>(entity)
                    .map_or(0.0, |i| i.0);
                let restitution = world
                    .get::<Restitution>(entity)
                    .copied()
                    .unwrap_or_default()
                    .0;
                let friction = world
                    .get::<Friction>(entity)
                    .copied()
                    .unwrap_or_default();
                let compliance = world
                    .get::<Compliance>(entity)
                    .copied()
                    .unwrap_or_default()
                    .0;

                let color_rgba = world
                    .get::<MeshMaterial2d<ColorMaterial>>(entity)
                    .and_then(|mat_handle| {
                        world
                            .get_resource::<Assets<ColorMaterial>>()
                            .and_then(|assets| assets.get(&mat_handle.0))
                            .map(|mat| mat.color.to_srgba().to_f32_array())
                    });

                entity_list.push((
                    entity,
                    BodySnapshot {
                        is_static,
                        pos,
                        prev_pos,
                        rot,
                        prev_rot,
                        vel,
                        pre_solve_vel,
                        ang_vel,
                        pre_solve_ang_vel,
                        mass,
                        inertia,
                        restitution,
                        friction,
                        compliance,
                        collider,
                        color_rgba,
                    },
                ));
            }
        }

        // Sort deterministically by Entity bits so snapshots are reproducible.
        entity_list.sort_by_key(|(e, _)| e.to_bits());

        let mut joints = Vec::new();
        {
            let mut j_query = world.query::<(&DistanceJoint, Option<&Compliance>)>();
            for (joint, comp) in j_query.iter(world) {
                let idx_a = entity_list
                    .iter()
                    .position(|(e, _)| *e == joint.entity_a);
                let idx_b = entity_list
                    .iter()
                    .position(|(e, _)| *e == joint.entity_b);
                if let (Some(body_a), Some(body_b)) = (idx_a, idx_b) {
                    joints.push(JointSnapshot {
                        body_a,
                        body_b,
                        local_anchor_a: joint.local_anchor_a,
                        local_anchor_b: joint.local_anchor_b,
                        rest_length: joint.rest_length,
                        damping: joint.damping,
                        lambda: joint.lambda,
                        compliance: comp.map_or(0.0, |c| c.0),
                    });
                }
            }
        }

        Self {
            gravity,
            substeps,
            bodies: entity_list.into_iter().map(|(_, b)| b).collect(),
            joints,
        }
    }

    /// Restore this snapshot into `world`, replacing existing physics bodies and joints
    /// (and recreating 2D meshes if `Assets<Mesh>` and `Assets<ColorMaterial>` are loaded).
    pub fn restore(&self, world: &mut World) {
        world.insert_resource(Gravity(self.gravity));
        world.insert_resource(SubstepCount(self.substeps.max(1)));
        if let Some(mut contacts) = world.get_resource_mut::<Contacts>() {
            contacts.0.clear();
        }

        // Despawn existing physics bodies and distance joints.
        let to_despawn: Vec<Entity> = {
            let mut q = world.query_filtered::<Entity, Or<(
                With<Pos>,
                With<DistanceJoint>,
                With<CircleCollider>,
                With<BoxCollider>,
                With<Collider>,
            )>>();
            q.iter(world).collect()
        };
        for entity in to_despawn {
            let _ = world.despawn(entity);
        }

        let has_render_assets = world.contains_resource::<Assets<Mesh>>()
            && world.contains_resource::<Assets<ColorMaterial>>();

        let mut spawned_entities = Vec::with_capacity(self.bodies.len());

        for b in &self.bodies {
            let mut entity_mut = if b.is_static {
                world.spawn((
                    StaticBody,
                    RigidBody::Static,
                    Pos(b.pos),
                    b.rot,
                    Restitution(b.restitution),
                    b.friction,
                    Compliance(b.compliance),
                    Aabb::default(),
                    Transform {
                        translation: b.pos.extend(0.0),
                        rotation: Quat::from(b.rot),
                        ..default()
                    },
                ))
            } else {
                world.spawn((
                    (
                        DynamicBody,
                        RigidBody::Dynamic,
                        Pos(b.pos),
                        PrevPos(b.prev_pos),
                        b.rot,
                        PrevRot(b.prev_rot),
                        Vel(b.vel),
                        PreSolveVel(b.pre_solve_vel),
                    ),
                    (
                        AngVel(b.ang_vel),
                        PreSolveAngVel(b.pre_solve_ang_vel),
                        Mass(b.mass),
                        MomentOfInertia(b.inertia),
                        Restitution(b.restitution),
                        b.friction,
                        Compliance(b.compliance),
                        Aabb::default(),
                        Transform {
                            translation: b.pos.extend(0.0),
                            rotation: Quat::from(b.rot),
                            ..default()
                        },
                    ),
                ))
            };

            match b.collider {
                Collider::Circle { radius } => {
                    entity_mut.insert(CircleCollider::new(radius));
                }
                Collider::Box { size } => {
                    entity_mut.insert(BoxCollider::from_size(size));
                }
            }

            let entity = entity_mut.id();
            spawned_entities.push(entity);

            if has_render_assets {
                let rgba = b.color_rgba.unwrap_or(if b.is_static {
                    [0.28, 0.33, 0.42, 1.0]
                } else {
                    [0.22, 0.74, 0.97, 1.0]
                });
                let mesh_handle = {
                    let mut meshes = world.resource_mut::<Assets<Mesh>>();
                    match b.collider {
                        Collider::Circle { radius } => meshes.add(Circle::new(radius)),
                        Collider::Box { size } => meshes.add(Rectangle::new(size.x, size.y)),
                    }
                };
                let mat_handle = {
                    let mut mats = world.resource_mut::<Assets<ColorMaterial>>();
                    mats.add(Color::srgba(rgba[0], rgba[1], rgba[2], rgba[3]))
                };
                world
                    .entity_mut(entity)
                    .insert((Mesh2d(mesh_handle), MeshMaterial2d(mat_handle)));
            }
        }

        for j in &self.joints {
            if let (Some(&entity_a), Some(&entity_b)) = (
                spawned_entities.get(j.body_a),
                spawned_entities.get(j.body_b),
            ) {
                world.spawn((
                    DistanceJoint {
                        entity_a,
                        entity_b,
                        local_anchor_a: j.local_anchor_a,
                        local_anchor_b: j.local_anchor_b,
                        rest_length: j.rest_length,
                        damping: j.damping,
                        lambda: j.lambda,
                    },
                    Compliance(j.compliance),
                ));
            }
        }

        // Refresh AABBs and Transforms right after restoring.
        let _ = world.run_system_cached(update_aabbs);
        let _ = world.run_system_cached(sync_transforms);
    }

    /// Serialize this snapshot to pretty-printed JSON.
    pub fn to_json(&self) -> Result<String, serde_json::Error> {
        serde_json::to_string_pretty(self)
    }

    /// Deserialize a snapshot from JSON.
    pub fn from_json(json: &str) -> Result<Self, serde_json::Error> {
        serde_json::from_str(json)
    }

    /// Write JSON snapshot to disk.
    pub fn save_to_file(&self, path: impl AsRef<Path>) -> std::io::Result<()> {
        let json = self
            .to_json()
            .map_err(|e| std::io::Error::new(std::io::ErrorKind::InvalidData, e))?;
        std::fs::write(path, json)
    }

    /// Read JSON snapshot from disk.
    pub fn load_from_file(path: impl AsRef<Path>) -> std::io::Result<Self> {
        let json = std::fs::read_to_string(path)?;
        Self::from_json(&json)
            .map_err(|e| std::io::Error::new(std::io::ErrorKind::InvalidData, e))
    }
}

/// In-memory snapshot slot used by [`NewtonDebugPlugin`] (`K` to save, `L` to load).
#[derive(Resource, Debug, Default, Clone)]
pub struct SavedSnapshot {
    pub snapshot: Option<PhysicsSnapshot>,
    pub last_status: String,
}

#[derive(Component)]
struct DebugHudText;

#[derive(Resource, Default)]
struct SlingshotState {
    left_drag_start: Option<Vec2>,
    right_drag_start: Option<Vec2>,
    cursor_world: Option<Vec2>,
}

/// Modern Bevy 0.20 interactive physics debugger plugin using native [`Gizmos`],
/// frame-by-frame pause/single-stepping, mouse slingshot spawning, and JSON world snapshots.
#[derive(Debug, Default)]
pub struct NewtonDebugPlugin;

impl Plugin for NewtonDebugPlugin {
    fn build(&self, app: &mut App) {
        app.init_resource::<DebugGizmoConfig>()
            .init_resource::<SavedSnapshot>()
            .init_resource::<SlingshotState>()
            .add_systems(Startup, setup_debug_hud)
            .add_systems(
                Update,
                (
                    debug_keyboard_controls,
                    debug_mouse_slingshot,
                    draw_physics_gizmos,
                    update_debug_hud,
                ),
            );
    }
}

fn setup_debug_hud(mut commands: Commands, config: Res<DebugGizmoConfig>) {
    if !config.enable_hud {
        return;
    }
    commands.spawn((
        DebugHudText,
        Text::new("bevy_newton debugger"),
        TextFont {
            font_size: FontSize::Px(14.0),
            ..default()
        },
        TextColor(Color::srgb(0.92, 0.95, 0.99)),
        Node {
            position_type: PositionType::Absolute,
            top: px(12),
            left: px(12),
            ..default()
        },
    ));
}

fn debug_keyboard_controls(world: &mut World) {
    let (enabled, snapshot_path) = {
        let Some(cfg) = world.get_resource::<DebugGizmoConfig>() else {
            return;
        };
        (cfg.enable_controls, cfg.snapshot_path.clone())
    };
    if !enabled {
        return;
    }

    let (toggle_pause, step_once, save_pressed, load_pressed, t1, t2, t3, t4) = {
        let Some(keys) = world.get_resource::<ButtonInput<KeyCode>>() else {
            return;
        };
        (
            keys.just_pressed(KeyCode::Space),
            keys.just_pressed(KeyCode::KeyS) || keys.just_pressed(KeyCode::ArrowRight),
            keys.just_pressed(KeyCode::KeyK) || keys.just_pressed(KeyCode::F5),
            keys.just_pressed(KeyCode::KeyL) || keys.just_pressed(KeyCode::F9),
            keys.just_pressed(KeyCode::Digit1),
            keys.just_pressed(KeyCode::Digit2),
            keys.just_pressed(KeyCode::Digit3),
            keys.just_pressed(KeyCode::Digit4),
        )
    };

    if toggle_pause {
        world.resource_mut::<PhysicsPaused>().toggle();
    }
    if step_once {
        world.resource_mut::<PhysicsPaused>().pause();
        world.resource_mut::<PhysicsStepOnce>().request();
    }

    if t1 || t2 || t3 || t4 {
        let mut cfg = world.resource_mut::<DebugGizmoConfig>();
        if t1 {
            cfg.show_colliders = !cfg.show_colliders;
        }
        if t2 {
            cfg.show_velocities = !cfg.show_velocities;
        }
        if t3 {
            cfg.show_contacts = !cfg.show_contacts;
        }
        if t4 {
            cfg.show_aabbs = !cfg.show_aabbs;
        }
    }

    if save_pressed {
        let snap = PhysicsSnapshot::capture(world);
        let file_msg = match snap.save_to_file(&snapshot_path) {
            Ok(()) => format!(
                "Saved {} bodies to {}",
                snap.bodies.len(),
                snapshot_path.display()
            ),
            Err(err) => format!("Saved in memory (disk error: {err})"),
        };
        let mut slot = world.resource_mut::<SavedSnapshot>();
        slot.snapshot = Some(snap);
        slot.last_status = file_msg;
    }

    if load_pressed {
        let maybe_snap = world
            .resource::<SavedSnapshot>()
            .snapshot
            .clone()
            .or_else(|| PhysicsSnapshot::load_from_file(&snapshot_path).ok());

        if let Some(snap) = maybe_snap {
            let count = snap.bodies.len();
            snap.restore(world);
            world.resource_mut::<SavedSnapshot>().last_status =
                format!("Restored {count} bodies from snapshot");
        } else {
            world.resource_mut::<SavedSnapshot>().last_status =
                "No snapshot saved yet (press K first)".to_string();
        }
    }
}

#[allow(clippy::too_many_arguments)]
fn debug_mouse_slingshot(
    mut commands: Commands,
    config: Res<DebugGizmoConfig>,
    mouse: Option<Res<ButtonInput<MouseButton>>>,
    windows: Query<&Window>,
    cameras: Query<(&Camera, &GlobalTransform)>,
    mut meshes: Option<ResMut<Assets<Mesh>>>,
    mut materials: Option<ResMut<Assets<ColorMaterial>>>,
    mut slingshot: ResMut<SlingshotState>,
) {
    if !config.enable_mouse_spawn {
        return;
    }
    let (Some(mouse), Some(meshes), Some(materials)) = (mouse, meshes.as_mut(), materials.as_mut())
    else {
        return;
    };
    let (Ok(window), Ok((camera, cam_transform))) = (windows.single(), cameras.single()) else {
        return;
    };

    let world_pos = window
        .cursor_position()
        .and_then(|cursor| camera.viewport_to_world_2d(cam_transform, cursor).ok());
    slingshot.cursor_world = world_pos;

    let Some(pos) = world_pos else {
        return;
    };

    if mouse.just_pressed(MouseButton::Left) {
        slingshot.left_drag_start = Some(pos);
    }
    if mouse.just_released(MouseButton::Left)
        && let Some(start) = slingshot.left_drag_start.take()
    {
        let launch_vel = (start - pos) * 3.5;
        let radius = 0.35;
        commands.spawn((
            Mesh2d(meshes.add(Circle::new(radius))),
            MeshMaterial2d(materials.add(Color::srgb(0.25, 0.82, 0.96))),
            Transform::from_translation(start.extend(0.0)),
            DynamicCircleBuilder::new(radius)
                .pos(start)
                .vel(launch_vel)
                .restitution(0.55)
                .friction_coeff(0.45)
                .build(),
        ));
    }

    if mouse.just_pressed(MouseButton::Right) {
        slingshot.right_drag_start = Some(pos);
    }
    if mouse.just_released(MouseButton::Right)
        && let Some(start) = slingshot.right_drag_start.take()
    {
        let launch_vel = (start - pos) * 3.5;
        let size = Vec2::new(0.75, 0.55);
        commands.spawn((
            Mesh2d(meshes.add(Rectangle::new(size.x, size.y))),
            MeshMaterial2d(materials.add(Color::srgb(0.98, 0.62, 0.24))),
            Transform::from_translation(start.extend(0.0)),
            DynamicBoxBuilder::new(size)
                .pos(start)
                .rot(Rot::from_degrees(18.0))
                .vel(launch_vel)
                .ang_vel(1.5)
                .restitution(0.35)
                .friction_coeff(0.5)
                .build(),
        ));
    }
}

#[allow(clippy::type_complexity)]
fn draw_physics_gizmos(
    mut gizmos: Gizmos,
    config: Res<DebugGizmoConfig>,
    contacts: Res<Contacts>,
    slingshot: Res<SlingshotState>,
    bodies: Query<(
        &Pos,
        Option<&Rot>,
        Option<&Vel>,
        Option<&Aabb>,
        Option<&StaticBody>,
        Option<&RigidBody>,
        Option<&Mass>,
        Option<&Collider>,
        Option<&CircleCollider>,
        Option<&BoxCollider>,
    )>,
    joints: Query<&DistanceJoint>,
    positions: Query<(&Pos, Option<&Rot>)>,
) {
    for (pos, rot, vel, aabb, static_marker, rb, mass, col, circle, rbox) in &bodies {
        let Some(shape) = Collider::resolve(col, circle, rbox) else {
            continue;
        };
        let r = rot.copied().unwrap_or(Rot::ZERO);
        let is_static = static_marker.is_some()
            || matches!(rb, Some(RigidBody::Static))
            || mass.is_none_or(|m| m.inv() == 0.0);

        let outline_color: Color = if is_static {
            SLATE_GRAY.into()
        } else {
            LIME.into()
        };
        let iso = Isometry2d::new(pos.0, Rot2::radians(r.as_angle()));

        if config.show_colliders {
            match shape {
                Collider::Circle { radius } => {
                    gizmos.circle_2d(iso, radius, outline_color);
                    let spoke = pos.0 + r.rotate_vec(Vec2::X * radius);
                    gizmos.line_2d(pos.0, spoke, outline_color);
                }
                Collider::Box { size } => {
                    gizmos.rect_2d(iso, size, outline_color);
                }
            }
        }

        if config.show_com_axes && !is_static {
            let axis_len = 0.22;
            gizmos.line_2d(
                pos.0,
                pos.0 + r.rotate_vec(Vec2::X * axis_len),
                ORANGE_RED,
            );
            gizmos.line_2d(pos.0, pos.0 + r.rotate_vec(Vec2::Y * axis_len), LIME);
        }

        if config.show_velocities
            && !is_static
            && let Some(v) = vel
            && v.0.length_squared() > 1e-4
        {
            gizmos.arrow_2d(pos.0, pos.0 + v.0 * config.velocity_scale, AQUA);
        }

        if config.show_aabbs
            && let Some(box_aabb) = aabb
        {
            let center = 0.5 * (box_aabb.min + box_aabb.max);
            let size = box_aabb.max - box_aabb.min;
            gizmos.rect_2d(
                Isometry2d::from_translation(center),
                size,
                Color::srgba(1.0, 0.85, 0.2, 0.35),
            );
        }
    }

    if config.show_joints {
        for joint in &joints {
            if let (Ok((pa, ra)), Ok((pb, rb))) =
                (positions.get(joint.entity_a), positions.get(joint.entity_b))
            {
                let wa =
                    pa.0 + ra.copied().unwrap_or(Rot::ZERO).rotate_vec(joint.local_anchor_a);
                let wb =
                    pb.0 + rb.copied().unwrap_or(Rot::ZERO).rotate_vec(joint.local_anchor_b);
                gizmos.line_2d(wa, wb, GOLD);
                gizmos.circle_2d(Isometry2d::from_translation(wa), 0.06, GOLD);
                gizmos.circle_2d(Isometry2d::from_translation(wb), 0.06, GOLD);
            }
        }
    }

    if config.show_contacts {
        for c in &contacts.0 {
            gizmos.circle_2d(Isometry2d::from_translation(c.point), 0.055, CORAL);
            gizmos.arrow_2d(c.point, c.point + c.normal * config.normal_scale, MAGENTA);
        }
    }

    if let Some(cursor) = slingshot.cursor_world {
        if let Some(start) = slingshot.left_drag_start {
            gizmos.circle_2d(Isometry2d::from_translation(start), 0.35, AQUA);
            gizmos.arrow_2d(start, start + (start - cursor), WHITE);
        }
        if let Some(start) = slingshot.right_drag_start {
            gizmos.rect_2d(
                Isometry2d::from_translation(start),
                Vec2::new(0.75, 0.55),
                GOLD,
            );
            gizmos.arrow_2d(start, start + (start - cursor), GOLD);
        }
    }
}

#[allow(clippy::too_many_arguments, clippy::type_complexity)]
fn update_debug_hud(
    time: Res<Time>,
    paused: Res<PhysicsPaused>,
    substeps: Res<SubstepCount>,
    contacts: Res<Contacts>,
    saved: Res<SavedSnapshot>,
    config: Res<DebugGizmoConfig>,
    bodies: Query<Entity, Or<(With<CircleCollider>, With<BoxCollider>, With<Collider>)>>,
    mut hud_query: Query<&mut Text, With<DebugHudText>>,
) {
    let Ok(mut text) = hud_query.single_mut() else {
        return;
    };

    let dt = time.delta_secs();
    let fps = if dt > 1e-6 { 1.0 / dt } else { 0.0 };
    let state_label = if paused.0 { "PAUSED" } else { "RUNNING" };
    let body_count = bodies.iter().count();
    let snap_line = if saved.last_status.is_empty() {
        "Snapshot: [K] Save JSON | [L] Load JSON"
    } else {
        saved.last_status.as_str()
    };

    **text = format!(
        "bevy_newton Debug Inspector  [{state_label}]  FPS: {fps:>5.1}\n\
         Bodies: {body_count}  |  Contacts: {}  |  Substeps: {}\n\
         Gizmos [1..4]: Colliders={}  Vel={}  Contacts={}  AABB={}\n\
         Controls: [Space] Pause/Resume  |  [S / ->] Step 1 Frame  |  LMB/RMB Drag: Fling Ball/Box\n\
         {snap_line}",
        contacts.0.len(),
        substeps.count(),
        if config.show_colliders { "ON" } else { "off" },
        if config.show_velocities { "ON" } else { "off" },
        if config.show_contacts { "ON" } else { "off" },
        if config.show_aabbs { "ON" } else { "off" },
    );
}
