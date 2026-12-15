use bevy::prelude::*;

use crate::components::{Gravity, Mass, Pos, PreSolveVel, PrevPos, StaticBody, SubstepDt, Vel};

#[allow(clippy::type_complexity)]
pub fn integrate(
    sub_dt: Res<SubstepDt>,
    gravity: Res<Gravity>,
    mut bodies: Query<
        (&mut Pos, &mut PrevPos, &mut Vel, &mut PreSolveVel, &Mass),
        Without<StaticBody>,
    >,
) {
    let h = sub_dt.0;
    if h <= 0.0 {
        return;
    }
    for (mut pos, mut prev_pos, mut vel, mut pre_vel, mass) in &mut bodies {
        if mass.inv() == 0.0 {
            continue;
        }
        prev_pos.0 = pos.0;
        vel.0 += gravity.0 * h;
        pos.0 += vel.0 * h;
        pre_vel.0 = vel.0;
    }
}

#[allow(clippy::type_complexity)]
pub fn update_velocities(
    sub_dt: Res<SubstepDt>,
    mut bodies: Query<(&Pos, &PrevPos, &mut Vel, Option<&PreSolveVel>, &Mass), Without<StaticBody>>,
) {
    let h = sub_dt.0;
    if h <= 0.0 {
        return;
    }
    let inv_h = 1.0 / h;
    for (pos, prev_pos, mut vel, pre_vel, mass) in &mut bodies {
        if mass.inv() == 0.0 {
            continue;
        }
        if let Some(pv) = pre_vel
            && pos.0 == prev_pos.0 + pv.0 * h
        {
            vel.0 = pv.0;
        } else {
            vel.0 = (pos.0 - prev_pos.0) * inv_h;
        }
    }
}

pub fn sync_transforms(mut query: Query<(&mut Transform, &Pos)>) {
    for (mut transform, pos) in &mut query {
        transform.translation.x = pos.0.x;
        transform.translation.y = pos.0.y;
    }
}
