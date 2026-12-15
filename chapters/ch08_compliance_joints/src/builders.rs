use std::f32::consts::PI;

use bevy::prelude::*;

use crate::{
    components::{
        Aabb, AngVel, BoxCollider, CircleCollider, Compliance, DEFAULT_SUB_DT, DynamicBody,
        Friction, Mass,
        MomentOfInertia, Pos, PreSolveAngVel, PreSolveVel, PrevPos, Restitution, StaticBody, Vel,
    },
    rotation::{PrevRot, Rot},
};

#[derive(Bundle, Debug, Clone)]
pub struct ParticleBundle {
    pub marker: DynamicBody,
    pub pos: Pos,
    pub prev_pos: PrevPos,
    pub rot: Rot,
    pub prev_rot: PrevRot,
    pub vel: Vel,
    pub pre_solve_vel: PreSolveVel,
    pub ang_vel: AngVel,
    pub pre_solve_ang_vel: PreSolveAngVel,
    pub mass: Mass,
    pub inertia: MomentOfInertia,
    pub collider: CircleCollider,
    pub restitution: Restitution,
    pub friction: Friction,
    pub compliance: Compliance,
    pub aabb: Aabb,
}

impl Default for ParticleBundle {
    fn default() -> Self {
        let radius = 0.5;
        let mass = 1.0;
        Self {
            marker: DynamicBody,
            pos: Pos::default(),
            prev_pos: PrevPos::default(),
            rot: Rot::ZERO,
            prev_rot: PrevRot(Rot::ZERO),
            vel: Vel::default(),
            pre_solve_vel: PreSolveVel::default(),
            ang_vel: AngVel::default(),
            pre_solve_ang_vel: PreSolveAngVel::default(),
            mass: Mass(mass),
            inertia: MomentOfInertia::for_circle(mass, radius),
            collider: CircleCollider::new(radius),
            restitution: Restitution::default(),
            friction: Friction::default(),
            compliance: Compliance::RIGID,
            aabb: Aabb::default(),
        }
    }
}

impl ParticleBundle {
    pub fn new_with_pos_and_vel(pos: Vec2, vel: Vec2) -> Self {
        Self {
            pos: Pos(pos),
            prev_pos: PrevPos(pos - vel * DEFAULT_SUB_DT),
            vel: Vel(vel),
            pre_solve_vel: PreSolveVel(vel),
            ..Default::default()
        }
    }
}

#[derive(Bundle, Debug, Clone)]
pub struct DynamicBoxBundle {
    pub marker: DynamicBody,
    pub pos: Pos,
    pub prev_pos: PrevPos,
    pub rot: Rot,
    pub prev_rot: PrevRot,
    pub vel: Vel,
    pub pre_solve_vel: PreSolveVel,
    pub ang_vel: AngVel,
    pub pre_solve_ang_vel: PreSolveAngVel,
    pub mass: Mass,
    pub inertia: MomentOfInertia,
    pub collider: BoxCollider,
    pub restitution: Restitution,
    pub friction: Friction,
    pub compliance: Compliance,
    pub aabb: Aabb,
}

impl Default for DynamicBoxBundle {
    fn default() -> Self {
        let size = Vec2::ONE;
        let mass = 1.0;
        Self {
            marker: DynamicBody,
            pos: Pos::default(),
            prev_pos: PrevPos::default(),
            rot: Rot::ZERO,
            prev_rot: PrevRot(Rot::ZERO),
            vel: Vel::default(),
            pre_solve_vel: PreSolveVel::default(),
            ang_vel: AngVel::default(),
            pre_solve_ang_vel: PreSolveAngVel::default(),
            mass: Mass(mass),
            inertia: MomentOfInertia::for_box(mass, size),
            collider: BoxCollider::from_size(size),
            restitution: Restitution::default(),
            friction: Friction::default(),
            compliance: Compliance::RIGID,
            aabb: Aabb::default(),
        }
    }
}

impl DynamicBoxBundle {
    pub fn new_with_pos_and_vel(pos: Vec2, vel: Vec2) -> Self {
        Self {
            pos: Pos(pos),
            prev_pos: PrevPos(pos - vel * DEFAULT_SUB_DT),
            vel: Vel(vel),
            pre_solve_vel: PreSolveVel(vel),
            ..Default::default()
        }
    }
}

#[derive(Bundle, Debug, Default, Clone)]
pub struct StaticBoxBundle {
    pub marker: StaticBody,
    pub pos: Pos,
    pub rot: Rot,
    pub collider: BoxCollider,
    pub restitution: Restitution,
    pub friction: Friction,
    pub compliance: Compliance,
    pub aabb: Aabb,
}

#[derive(Debug, Clone)]
pub struct DynamicCircleBuilder {
    radius: f32,
    pos: Vec2,
    rot: Rot,
    vel: Vec2,
    ang_vel: f32,
    density: f32,
    explicit_mass: Option<f32>,
    explicit_inertia: Option<MomentOfInertia>,
    restitution: Restitution,
    friction: Friction,
    compliance: Compliance,
}

impl Default for DynamicCircleBuilder {
    fn default() -> Self {
        Self::new(0.5)
    }
}

impl DynamicCircleBuilder {
    pub fn new(radius: f32) -> Self {
        Self {
            radius: radius.max(1e-4),
            pos: Vec2::ZERO,
            rot: Rot::ZERO,
            vel: Vec2::ZERO,
            ang_vel: 0.0,
            density: 1.0,
            explicit_mass: None,
            explicit_inertia: None,
            restitution: Restitution::default(),
            friction: Friction::default(),
            compliance: Compliance::RIGID,
        }
    }

    pub fn pos(mut self, pos: Vec2) -> Self {
        self.pos = pos;
        self
    }

    pub fn rot(mut self, rot: Rot) -> Self {
        self.rot = rot;
        self
    }

    pub fn vel(mut self, vel: Vec2) -> Self {
        self.vel = vel;
        self
    }

    pub fn ang_vel(mut self, ang_vel: f32) -> Self {
        self.ang_vel = ang_vel;
        self
    }

    pub fn density(mut self, density: f32) -> Self {
        self.density = density.max(1e-4);
        self
    }

    pub fn mass(mut self, mass: f32) -> Self {
        self.explicit_mass = Some(mass);
        self
    }

    pub fn inertia(mut self, inertia: MomentOfInertia) -> Self {
        self.explicit_inertia = Some(inertia);
        self
    }

    pub fn restitution(mut self, e: f32) -> Self {
        self.restitution = Restitution(e);
        self
    }

    pub fn friction(mut self, friction: Friction) -> Self {
        self.friction = friction;
        self
    }

    pub fn friction_coeff(mut self, mu: f32) -> Self {
        self.friction = Friction::coefficient(mu);
        self
    }

    pub fn compliance(mut self, alpha: f32) -> Self {
        self.compliance = Compliance(alpha);
        self
    }

    pub fn build(self) -> ParticleBundle {
        let mass_val = self
            .explicit_mass
            .unwrap_or(PI * self.radius * self.radius * self.density);
        let inertia = self
            .explicit_inertia
            .unwrap_or_else(|| MomentOfInertia::for_circle(mass_val, self.radius));
        let prev_pos = self.pos - self.vel * DEFAULT_SUB_DT;
        let prev_rot = self
            .rot
            .mul(Rot::from_angle(-self.ang_vel * DEFAULT_SUB_DT))
            .normalize();

        ParticleBundle {
            marker: DynamicBody,
            pos: Pos(self.pos),
            prev_pos: PrevPos(prev_pos),
            rot: self.rot,
            prev_rot: PrevRot(prev_rot),
            vel: Vel(self.vel),
            pre_solve_vel: PreSolveVel(self.vel),
            ang_vel: AngVel(self.ang_vel),
            pre_solve_ang_vel: PreSolveAngVel(self.ang_vel),
            mass: Mass(mass_val),
            inertia,
            collider: CircleCollider::new(self.radius),
            restitution: self.restitution,
            friction: self.friction,
            compliance: self.compliance,
            aabb: Aabb::default(),
        }
    }
}

#[derive(Debug, Clone)]
pub struct DynamicBoxBuilder {
    size: Vec2,
    pos: Vec2,
    rot: Rot,
    vel: Vec2,
    ang_vel: f32,
    density: f32,
    explicit_mass: Option<f32>,
    explicit_inertia: Option<MomentOfInertia>,
    restitution: Restitution,
    friction: Friction,
    compliance: Compliance,
}

impl Default for DynamicBoxBuilder {
    fn default() -> Self {
        Self::new(Vec2::ONE)
    }
}

impl DynamicBoxBuilder {
    pub fn new(size: Vec2) -> Self {
        Self {
            size: size.max(Vec2::splat(1e-4)),
            pos: Vec2::ZERO,
            rot: Rot::ZERO,
            vel: Vec2::ZERO,
            ang_vel: 0.0,
            density: 1.0,
            explicit_mass: None,
            explicit_inertia: None,
            restitution: Restitution::default(),
            friction: Friction::default(),
            compliance: Compliance::RIGID,
        }
    }

    pub fn from_wh(width: f32, height: f32) -> Self {
        Self::new(Vec2::new(width, height))
    }

    pub fn pos(mut self, pos: Vec2) -> Self {
        self.pos = pos;
        self
    }

    pub fn rot(mut self, rot: Rot) -> Self {
        self.rot = rot;
        self
    }

    pub fn vel(mut self, vel: Vec2) -> Self {
        self.vel = vel;
        self
    }

    pub fn ang_vel(mut self, ang_vel: f32) -> Self {
        self.ang_vel = ang_vel;
        self
    }

    pub fn density(mut self, density: f32) -> Self {
        self.density = density.max(1e-4);
        self
    }

    pub fn mass(mut self, mass: f32) -> Self {
        self.explicit_mass = Some(mass);
        self
    }

    pub fn inertia(mut self, inertia: MomentOfInertia) -> Self {
        self.explicit_inertia = Some(inertia);
        self
    }

    pub fn restitution(mut self, e: f32) -> Self {
        self.restitution = Restitution(e);
        self
    }

    pub fn friction(mut self, friction: Friction) -> Self {
        self.friction = friction;
        self
    }

    pub fn friction_coeff(mut self, mu: f32) -> Self {
        self.friction = Friction::coefficient(mu);
        self
    }

    pub fn compliance(mut self, alpha: f32) -> Self {
        self.compliance = Compliance(alpha);
        self
    }

    pub fn build(self) -> DynamicBoxBundle {
        let mass_val = self
            .explicit_mass
            .unwrap_or(self.size.x * self.size.y * self.density);
        let inertia = self
            .explicit_inertia
            .unwrap_or_else(|| MomentOfInertia::for_box(mass_val, self.size));
        let prev_pos = self.pos - self.vel * DEFAULT_SUB_DT;
        let prev_rot = self
            .rot
            .mul(Rot::from_angle(-self.ang_vel * DEFAULT_SUB_DT))
            .normalize();

        DynamicBoxBundle {
            marker: DynamicBody,
            pos: Pos(self.pos),
            prev_pos: PrevPos(prev_pos),
            rot: self.rot,
            prev_rot: PrevRot(prev_rot),
            vel: Vel(self.vel),
            pre_solve_vel: PreSolveVel(self.vel),
            ang_vel: AngVel(self.ang_vel),
            pre_solve_ang_vel: PreSolveAngVel(self.ang_vel),
            mass: Mass(mass_val),
            inertia,
            collider: BoxCollider::from_size(self.size),
            restitution: self.restitution,
            friction: self.friction,
            compliance: self.compliance,
            aabb: Aabb::default(),
        }
    }
}

#[derive(Debug, Clone)]
pub struct StaticBoxBuilder {
    size: Vec2,
    pos: Vec2,
    rot: Rot,
    restitution: Restitution,
    friction: Friction,
}

impl StaticBoxBuilder {
    pub fn new(size: Vec2) -> Self {
        Self {
            size: size.max(Vec2::splat(1e-4)),
            pos: Vec2::ZERO,
            rot: Rot::ZERO,
            restitution: Restitution::default(),
            friction: Friction::default(),
        }
    }

    pub fn from_wh(width: f32, height: f32) -> Self {
        Self::new(Vec2::new(width, height))
    }

    pub fn pos(mut self, pos: Vec2) -> Self {
        self.pos = pos;
        self
    }

    pub fn rot(mut self, rot: Rot) -> Self {
        self.rot = rot;
        self
    }

    pub fn restitution(mut self, e: f32) -> Self {
        self.restitution = Restitution(e);
        self
    }

    pub fn friction(mut self, friction: Friction) -> Self {
        self.friction = friction;
        self
    }

    pub fn friction_coeff(mut self, mu: f32) -> Self {
        self.friction = Friction::coefficient(mu);
        self
    }


    pub fn build(self) -> StaticBoxBundle {
        StaticBoxBundle {
            marker: StaticBody,
            pos: Pos(self.pos),
            rot: self.rot,
            collider: BoxCollider::from_size(self.size),
            restitution: self.restitution,
            friction: self.friction,
            compliance: Compliance::RIGID,
            aabb: Aabb::default(),
        }
    }
}
