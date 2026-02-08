use crate::kinematics::{self, JointAngles, LegId, Position};
use serde::{Deserialize, Serialize};

#[derive(Debug, Serialize, Deserialize)]
pub struct FkResult {
    pub position: Position,
}

#[derive(Debug, Serialize, Deserialize)]
pub struct IkResult {
    pub angles: JointAngles,
    pub angles_degrees: JointAnglesDeg,
}

#[derive(Debug, Serialize, Deserialize)]
pub struct JointAnglesDeg {
    pub hip: f64,
    pub knee: f64,
    pub ankle: f64,
}

fn parse_leg(leg: &str) -> Result<LegId, String> {
    match leg.to_uppercase().as_str() {
        "FL" | "FRONT_LEFT" => Ok(LegId::FrontLeft),
        "FR" | "FRONT_RIGHT" => Ok(LegId::FrontRight),
        "BL" | "BACK_LEFT" => Ok(LegId::BackLeft),
        "BR" | "BACK_RIGHT" => Ok(LegId::BackRight),
        _ => Err(format!("Unknown leg: {}", leg)),
    }
}

#[tauri::command]
pub async fn calculate_fk(
    leg: String,
    hip_deg: f64,
    knee_deg: f64,
    ankle_deg: f64,
) -> Result<FkResult, String> {
    let leg_id = parse_leg(&leg)?;
    let angles = JointAngles {
        hip: hip_deg.to_radians(),
        knee: knee_deg.to_radians(),
        ankle: ankle_deg.to_radians(),
    };
    let position = kinematics::forward_kinematics(leg_id, &angles);
    Ok(FkResult { position })
}

#[tauri::command]
pub async fn calculate_ik(
    leg: String,
    x: f64,
    y: f64,
    z: f64,
) -> Result<IkResult, String> {
    let leg_id = parse_leg(&leg)?;
    let pos = Position { x, y, z };
    let angles = kinematics::inverse_kinematics(leg_id, &pos)
        .ok_or_else(|| format!("Position ({}, {}, {}) unreachable for leg {}", x, y, z, leg))?;

    let angles_degrees = JointAnglesDeg {
        hip: angles.hip.to_degrees(),
        knee: angles.knee.to_degrees(),
        ankle: angles.ankle.to_degrees(),
    };

    Ok(IkResult { angles, angles_degrees })
}
