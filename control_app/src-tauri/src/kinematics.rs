use serde::{Deserialize, Serialize};
use std::f64::consts::PI;

const HIP_OFFSET: f64 = 64.0;
const UPPER_LEG: f64 = 111.4;
const LOWER_LEG: f64 = 111.4;

#[derive(Debug, Clone, Copy, PartialEq, Eq, Serialize, Deserialize)]
pub enum LegId {
    FrontLeft,
    FrontRight,
    BackLeft,
    BackRight,
}

impl LegId {
    fn is_left(&self) -> bool {
        matches!(self, LegId::FrontLeft | LegId::BackLeft)
    }
}

#[derive(Debug, Clone, Serialize, Deserialize)]
pub struct Position {
    pub x: f64,
    pub y: f64,
    pub z: f64,
}

#[derive(Debug, Clone, Serialize, Deserialize)]
pub struct JointAngles {
    pub hip: f64,
    pub knee: f64,
    pub ankle: f64,
}

fn tri_angle_from_sss(a: f64, b: f64, c: f64) -> f64 {
    let cos_val = (a * a - b * b - c * c) / (-2.0 * b * c);
    cos_val.clamp(-1.0, 1.0).acos()
}

fn tri_angle_from_ss90(a: f64, b: f64) -> f64 {
    let sin_val = (a / b).clamp(-1.0, 1.0);
    PI - sin_val.asin() - PI / 2.0
}

pub fn forward_kinematics(leg: LegId, angles: &JointAngles) -> Position {
    let (a, b, c) = (angles.hip, angles.knee, angles.ankle);

    let tx = -c.sin() * -LOWER_LEG;
    let tz = c.cos() * -LOWER_LEG;

    let tz2 = tz - UPPER_LEG;
    let lx = b.cos() * tx - b.sin() * tz2;
    let lz = b.cos() * tz2 + b.sin() * tx;

    let ly = -HIP_OFFSET;
    let sx = lx;
    let mut sy = a.cos() * ly + a.sin() * lz;
    let sz = a.cos() * lz - a.sin() * ly;

    if leg.is_left() {
        sy = -sy;
    }

    Position { x: sx, y: sy, z: sz }
}

pub fn inverse_kinematics(leg: LegId, pos: &Position) -> Option<JointAngles> {
    let x = pos.x;
    let y = if leg.is_left() { -pos.y } else { pos.y };
    let z = pos.z;

    let c = (y * y + z * z).sqrt();
    if c < HIP_OFFSET {
        return None;
    }

    let alpha1 = z.atan2(-y);
    let alpha2 = tri_angle_from_ss90(HIP_OFFSET, c);

    let d = (c * c - HIP_OFFSET * HIP_OFFSET).sqrt();
    let e = (d * d + x * x).sqrt();

    if e > UPPER_LEG + LOWER_LEG || e < (UPPER_LEG - LOWER_LEG).abs() {
        return None;
    }

    let gamma = tri_angle_from_sss(e, UPPER_LEG, LOWER_LEG);
    let beta1 = (-x).atan2(d);
    let beta2 = (PI - gamma) / 2.0;

    Some(JointAngles {
        hip: alpha1 + alpha2,
        knee: -beta1 - beta2,
        ankle: PI - gamma,
    })
}
