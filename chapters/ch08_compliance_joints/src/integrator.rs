use bevy::prelude::*;

use crate::{
    components::{
        AngVel, DistanceJoint, Gravity, Mass, Pos, PreSolveAngVel, PreSolveVel, PrevPos,
        StaticBody, SubstepDt,
        Vel,
    },
    rotation::{PrevRot, Rot},
};

#[allow(clippy::type_complexity)]
pub fn integrate(
    sub_dt: Res<SubstepDt>,
    gravity: Res<Gravity>,
    mut bodies: Query<
        (
            &mut Pos,
            &mut PrevPos,
            &mut Vel,
            Option<&mut PreSolveVel>,
            Option<(&mut Rot, &mut PrevRot, &mut AngVel, Option<&mut PreSolveAngVel>)>,
            &Mass,
        ),
        Without<StaticBody>,
    >,
    mut joints: Query<&mut DistanceJoint>,
) {
    let h = sub_dt.0;
    if h <= 0.0 {
        return;
    }

    for mut joint in &mut joints {
        joint.lambda = 0.0;
    }

    for (mut pos, mut prev_pos, mut vel, pre_solve_vel, rot_bundle, mass) in &mut bodies {
        if mass.inv() == 0.0 {
            continue;
        }

        prev_pos.0 = pos.0;
        vel.0 += gravity.0 * h;
        pos.0 += vel.0 * h;
        if let Some(mut pre_vel) = pre_solve_vel {
            pre_vel.0 = vel.0;
        }

        if let Some((mut rot, mut prev_rot, ang_vel, pre_solve_ang)) = rot_bundle {
            prev_rot.0 = *rot;
            if ang_vel.0 != 0.0 {
                *rot = rot.mul(Rot::from_angle(ang_vel.0 * h)).normalize();
            }
            if let Some(mut pre_ang) = pre_solve_ang {
                pre_ang.0 = ang_vel.0;
            }
        }
    }
}

#[allow(clippy::type_complexity)]
pub fn update_velocities(
    sub_dt: Res<SubstepDt>,
    mut bodies: Query<
        (
            &Pos,
            &PrevPos,
            &mut Vel,
            Option<&PreSolveVel>,
            Option<(&Rot, &PrevRot, &mut AngVel, Option<&PreSolveAngVel>)>,
            &Mass,
        ),
        Without<StaticBody>,
    >,
    mut joints: Query<&mut DistanceJoint>,
) {
    let h = sub_dt.0;
    if h <= 0.0 {
        return;
    }

    for mut joint in &mut joints {
        joint.lambda = 0.0;
    }
    let inv_h = 1.0 / h;

    for (pos, prev_pos, mut vel, pre_solve_vel, rot_bundle, mass) in &mut bodies {
        if mass.inv() == 0.0 {
            continue;
        }

        if let Some(pre_v) = pre_solve_vel
            && pos.0 == prev_pos.0 + pre_v.0 * h
        {
            vel.0 = pre_v.0;
        } else {
            vel.0 = (pos.0 - prev_pos.0) * inv_h;
        }

        if let Some((rot, prev_rot, mut ang_vel, pre_ang)) = rot_bundle {
            if let Some(pre_w) = pre_ang
                && (pre_w.0 == 0.0 && *rot == prev_rot.0)
            {
                ang_vel.0 = 0.0;
            } else {
                let delta_rot = prev_rot.0.inv().mul(*rot);
                ang_vel.0 = delta_rot.as_angle() * inv_h;
            }
        }
    }
}

pub fn sync_transforms(mut query: Query<(&mut Transform, &Pos, Option<&Rot>)>) {
    for (mut transform, pos, rot) in &mut query {
        transform.translation.x = pos.0.x;
        transform.translation.y = pos.0.y;
        if let Some(r) = rot {
            transform.rotation = Quat::from(*r);
        }
    }
}
