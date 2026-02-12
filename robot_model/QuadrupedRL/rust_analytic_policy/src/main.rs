use serde_json::{json, Value};
use std::env;
use std::f64::consts::PI;
use std::io::{self, BufRead, Write};

const DT: f64 = 0.02;
const ACTION_SCALE: f64 = 0.25;
const SIDE_SIGN: [f64; 4] = [1.0, -1.0, 1.0, -1.0];
const FRONT_YAW_SIGN: [f64; 4] = [0.0, 0.0, -1.0, 1.0];

fn clamp(x: f64, min_x: f64, max_x: f64) -> f64 {
    if x < min_x {
        min_x
    } else if x > max_x {
        max_x
    } else {
        x
    }
}

fn env_f64(key: &str, default: f64) -> f64 {
    match env::var(key) {
        Ok(v) => v.parse::<f64>().unwrap_or(default),
        Err(_) => default,
    }
}

fn env_array4(key: &str, default: [f64; 4]) -> [f64; 4] {
    let value = match env::var(key) {
        Ok(v) => v,
        Err(_) => return default,
    };
    let parts: Vec<&str> = value.split(',').collect();
    if parts.len() != 4 {
        return default;
    }

    let mut out = default;
    for (i, p) in parts.iter().enumerate() {
        match p.trim().parse::<f64>() {
            Ok(v) => out[i] = v,
            Err(_) => return default,
        }
    }
    out
}

#[derive(Debug, Clone)]
struct Params {
    vx_sign_init: f64,
    yaw_sign_init: f64,
    thigh_fwd_sign: [f64; 4],
    phase_offsets: [f64; 4],
    duty_factor: f64,
    max_freq: f64,
    freq_base: f64,
    freq_vx: f64,
    freq_yaw: f64,
    yaw_leg_gain: f64,
    stride_base: f64,
    stride_gain: f64,
    step_height_base: f64,
    step_height_gain: f64,
    forward_straight_scale: f64,
    forward_straight_bias: f64,
    circle_vx_scale: f64,
    yaw_kp: f64,
    yaw_kd: f64,
    yaw_ki: f64,
    yaw_max_corr: f64,
    left_yaw_scale: f64,
    right_yaw_scale: f64,
    hip_turn_ff: f64,
    hip_roll_stab: f64,
    pitch_stab: f64,
    stand_damping: f64,
    move_alpha: f64,
    stand_alpha: f64,
    backward_straight_bias: f64,
}

impl Params {
    fn from_env() -> Self {
        Self {
            // Matches the kinematic probe from walk_controller.py by default.
            vx_sign_init: env_f64("JAQ_VX_SIGN_INIT", 1.0),
            yaw_sign_init: env_f64("JAQ_YAW_SIGN_INIT", 1.0),
            thigh_fwd_sign: env_array4("JAQ_THIGH_SIGNS", [-1.0, 1.0, -1.0, -1.0]),
            phase_offsets: env_array4("JAQ_PHASE_OFFSETS", [0.0, 0.5, 0.5, 0.0]),

            duty_factor: clamp(env_f64("JAQ_DUTY_FACTOR", 0.55), 0.4, 0.85),
            max_freq: env_f64("JAQ_MAX_FREQ", 3.8),
            freq_base: env_f64("JAQ_FREQ_BASE", 1.8),
            freq_vx: env_f64("JAQ_FREQ_VX", 3.0),
            freq_yaw: env_f64("JAQ_FREQ_YAW", 1.5),
            yaw_leg_gain: env_f64("JAQ_YAW_LEG_GAIN", 1.0),

            stride_base: env_f64("JAQ_STRIDE_BASE", 0.12),
            stride_gain: env_f64("JAQ_STRIDE_GAIN", 0.45),
            step_height_base: env_f64("JAQ_STEP_HEIGHT_BASE", 0.05),
            step_height_gain: env_f64("JAQ_STEP_HEIGHT_GAIN", 0.22),
            forward_straight_scale: env_f64("JAQ_FORWARD_STRAIGHT_SCALE", 1.7),
            forward_straight_bias: env_f64("JAQ_FORWARD_STRAIGHT_BIAS", 0.05),
            circle_vx_scale: env_f64("JAQ_CIRCLE_VX_SCALE", 1.4),

            yaw_kp: env_f64("JAQ_YAW_KP", 0.55),
            yaw_kd: env_f64("JAQ_YAW_KD", 0.07),
            yaw_ki: env_f64("JAQ_YAW_KI", 0.02),
            yaw_max_corr: env_f64("JAQ_YAW_MAX_CORR", 0.22),
            left_yaw_scale: env_f64("JAQ_LEFT_YAW_SCALE", 0.85),
            right_yaw_scale: env_f64("JAQ_RIGHT_YAW_SCALE", 0.85),

            hip_turn_ff: env_f64("JAQ_HIP_TURN_FF", 0.10),
            hip_roll_stab: env_f64("JAQ_HIP_ROLL_STAB", 0.10),
            pitch_stab: env_f64("JAQ_PITCH_STAB", 0.08),
            stand_damping: env_f64("JAQ_STAND_DAMPING", 0.02),

            move_alpha: env_f64("JAQ_MOVE_ALPHA", 0.50),
            stand_alpha: env_f64("JAQ_STAND_ALPHA", 0.20),
            backward_straight_bias: env_f64("JAQ_BACKWARD_STRAIGHT_BIAS", 0.04),
        }
    }
}

#[derive(Debug, Clone)]
struct AnalyticController {
    params: Params,
    phase: f64,
    last_action: [f64; 12],
    yaw_est: f64,
    yaw_target: f64,
    yaw_integral: f64,
    vx_sign: f64,
    yaw_sign: f64,
}

impl AnalyticController {
    fn new() -> Self {
        let params = Params::from_env();
        Self {
            vx_sign: if params.vx_sign_init >= 0.0 {
                1.0
            } else {
                -1.0
            },
            yaw_sign: if params.yaw_sign_init >= 0.0 {
                1.0
            } else {
                -1.0
            },
            params,
            phase: 0.0,
            last_action: [0.0; 12],
            yaw_est: 0.0,
            yaw_target: 0.0,
            yaw_integral: 0.0,
        }
    }

    fn reset(&mut self) {
        self.phase = 0.0;
        self.last_action = [0.0; 12];
        self.yaw_est = 0.0;
        self.yaw_target = 0.0;
        self.yaw_integral = 0.0;
        self.vx_sign = if self.params.vx_sign_init >= 0.0 {
            1.0
        } else {
            -1.0
        };
        self.yaw_sign = if self.params.yaw_sign_init >= 0.0 {
            1.0
        } else {
            -1.0
        };
    }

    fn act(&mut self, cmd: [f64; 3], obs: &[f64], _step: i64) -> [f64; 12] {
        let p = &self.params;

        // Actor obs layout: [0:3]=gyro*0.25, [3:6]=projected_gravity, [24:36]=joint_vel*0.05
        let gyro_z = if obs.len() >= 3 { obs[2] / 0.25 } else { 0.0 };
        let grav_x = if obs.len() >= 4 { obs[3] } else { 0.0 };
        let grav_y = if obs.len() >= 5 { obs[4] } else { 0.0 };

        let cmd_vx = clamp(cmd[0], -0.6, 0.6);
        let cmd_yaw = clamp(cmd[2], -0.8, 0.8);
        let yaw_scale = if cmd_yaw >= 0.0 {
            p.left_yaw_scale
        } else {
            p.right_yaw_scale
        };
        let cmd_vx_eff = self.vx_sign * cmd_vx;
        let cmd_yaw_eff = self.yaw_sign * cmd_yaw * yaw_scale;

        self.yaw_est += gyro_z * DT;
        self.yaw_target += cmd_yaw_eff * DT;

        let moving = cmd_vx.abs() > 0.03 || cmd_yaw.abs() > 0.05;
        let mut raw = [0.0; 12];

        if moving {
            let straight_forward = cmd_vx > 0.05 && cmd_yaw.abs() < 0.12;
            let straight_backward = cmd_vx < -0.05 && cmd_yaw.abs() < 0.12;
            let circle_mode = cmd_vx.abs() > 0.05 && cmd_yaw.abs() > 0.15;
            let yaw_err = self.yaw_target - self.yaw_est;
            self.yaw_integral = clamp(self.yaw_integral + yaw_err * DT, -1.0, 1.0);
            let yaw_corr = clamp(
                p.yaw_kp * yaw_err - p.yaw_kd * gyro_z + p.yaw_ki * self.yaw_integral,
                -p.yaw_max_corr,
                p.yaw_max_corr,
            );

            let mut freq = p.freq_base + p.freq_vx * cmd_vx.abs() + p.freq_yaw * cmd_yaw.abs();
            if straight_forward {
                freq += 0.4 * cmd_vx.abs();
            }
            let freq = clamp(freq, 0.8, p.max_freq);
            self.phase = (self.phase + DT * freq).fract();

            let swing_duration = 1.0 - p.duty_factor;

            for leg in 0..4 {
                let side = SIDE_SIGN[leg];
                let i0 = leg * 3;
                let leg_phase = (self.phase + p.phase_offsets[leg]).fract();

                let (thigh_wave, calf_wave) = if leg_phase < swing_duration {
                    let t = leg_phase / swing_duration;
                    let interp = 0.5 * (1.0 - (PI * t).cos());
                    (2.0 * interp - 1.0, -(PI * t).sin())
                } else {
                    let t = (leg_phase - swing_duration) / p.duty_factor;
                    (1.0 - 2.0 * t, 0.0)
                };

                let vx_component = if circle_mode {
                    cmd_vx_eff * p.circle_vx_scale
                } else {
                    cmd_vx_eff
                };
                let yaw_leg_component = p.yaw_leg_gain * cmd_yaw_eff * side;
                let mut leg_cmd = vx_component + yaw_leg_component;
                if cmd_vx.abs() < 0.05 && cmd_yaw.abs() > 0.15 {
                    leg_cmd = yaw_leg_component;
                }
                let leg_dir = if leg_cmd > 0.02 {
                    1.0
                } else if leg_cmd < -0.02 {
                    -1.0
                } else {
                    0.0
                };

                let mut stride = clamp(p.stride_base + p.stride_gain * leg_cmd.abs(), 0.04, 0.25);
                let mut step_h = clamp(
                    p.step_height_base + p.step_height_gain * leg_cmd.abs(),
                    0.02,
                    0.24,
                );
                if straight_forward {
                    stride = clamp(stride * p.forward_straight_scale, 0.04, 0.25);
                    step_h = clamp(
                        step_h * (1.0 + 0.5 * (p.forward_straight_scale - 1.0)),
                        0.02,
                        0.16,
                    );
                }

                let fb_sign = if leg < 2 { -1.0 } else { 1.0 };
                let mut hip_delta = -p.hip_roll_stab * grav_y * side;
                hip_delta += p.hip_turn_ff * cmd_yaw_eff * side;
                if straight_forward {
                    hip_delta += p.forward_straight_bias * side;
                }
                if straight_backward {
                    hip_delta += p.backward_straight_bias * side;
                }
                hip_delta += FRONT_YAW_SIGN[leg] * yaw_corr;

                let thigh_delta = p.thigh_fwd_sign[leg] * leg_dir * stride * thigh_wave
                    - p.pitch_stab * grav_x * fb_sign;
                let calf_delta = step_h * calf_wave;

                raw[i0] = clamp(hip_delta / ACTION_SCALE, -1.0, 1.0);
                raw[i0 + 1] = clamp(thigh_delta / ACTION_SCALE, -1.0, 1.0);
                raw[i0 + 2] = clamp(calf_delta / ACTION_SCALE, -1.0, 1.0);
            }
        } else {
            for leg in 0..4 {
                let side = SIDE_SIGN[leg];
                let fb_sign = if leg < 2 { -1.0 } else { 1.0 };
                let i0 = leg * 3;

                let hip_delta = -0.16 * grav_y * side;
                let thigh_delta = -0.10 * grav_x * fb_sign;
                let calf_delta = -0.03 * grav_x * fb_sign;

                raw[i0] = clamp(hip_delta / ACTION_SCALE, -0.6, 0.6);
                raw[i0 + 1] = clamp(thigh_delta / ACTION_SCALE, -0.6, 0.6);
                raw[i0 + 2] = clamp(calf_delta / ACTION_SCALE, -0.6, 0.6);
            }

            if obs.len() >= 36 {
                for j in 0..12 {
                    let jvel = obs[24 + j] / 0.05;
                    raw[j] += clamp(-p.stand_damping * jvel, -0.25, 0.25);
                    raw[j] = clamp(raw[j], -1.0, 1.0);
                }
            }
        }

        let alpha = if moving { p.move_alpha } else { p.stand_alpha };
        for (i, item) in raw.iter().enumerate() {
            self.last_action[i] = alpha * *item + (1.0 - alpha) * self.last_action[i];
            self.last_action[i] = clamp(self.last_action[i], -1.0, 1.0);
        }

        self.last_action
    }
}

fn parse_cmd(v: &Value) -> Result<[f64; 3], String> {
    let arr = v
        .as_array()
        .ok_or_else(|| "cmd must be a 3-element array".to_string())?;
    if arr.len() != 3 {
        return Err("cmd must have length 3".to_string());
    }
    let mut out = [0.0_f64; 3];
    for i in 0..3 {
        out[i] = arr[i]
            .as_f64()
            .ok_or_else(|| format!("cmd[{i}] must be a number"))?;
    }
    Ok(out)
}

fn parse_obs(v: &Value, field_name: &str) -> Result<Vec<f64>, String> {
    let arr = v
        .as_array()
        .ok_or_else(|| format!("{field_name} must be an array"))?;
    let mut out = Vec::with_capacity(arr.len());
    for (i, x) in arr.iter().enumerate() {
        out.push(
            x.as_f64()
                .ok_or_else(|| format!("{field_name}[{i}] must be a number"))?,
        );
    }
    Ok(out)
}

fn write_json_line(stdout: &mut dyn Write, value: &Value) -> io::Result<()> {
    writeln!(stdout, "{}", value)?;
    stdout.flush()
}

fn main() -> io::Result<()> {
    let stdin = io::stdin();
    let mut stdout = io::stdout();
    let mut controller = AnalyticController::new();

    for line_result in stdin.lock().lines() {
        let line = match line_result {
            Ok(l) => l,
            Err(err) => {
                write_json_line(&mut stdout, &json!({"error": format!("read error: {err}")}))?;
                continue;
            }
        };

        let trimmed = line.trim();
        if trimmed.is_empty() {
            continue;
        }

        let req: Value = match serde_json::from_str(trimmed) {
            Ok(v) => v,
            Err(err) => {
                write_json_line(
                    &mut stdout,
                    &json!({"error": format!("json parse error: {err}")}),
                )?;
                continue;
            }
        };

        let req_type = req.get("type").and_then(Value::as_str).unwrap_or_default();

        match req_type {
            "reset" => {
                controller.reset();
                write_json_line(&mut stdout, &json!({"status": "ok"}))?;
            }
            "act" => {
                let cmd_val = match req.get("cmd") {
                    Some(v) => v,
                    None => {
                        write_json_line(&mut stdout, &json!({"error": "missing cmd"}))?;
                        continue;
                    }
                };
                let obs_val = match req.get("obs") {
                    Some(v) => v,
                    None => {
                        write_json_line(&mut stdout, &json!({"error": "missing obs"}))?;
                        continue;
                    }
                };

                let cmd = match parse_cmd(cmd_val) {
                    Ok(c) => c,
                    Err(err) => {
                        write_json_line(&mut stdout, &json!({"error": err}))?;
                        continue;
                    }
                };
                let obs = match parse_obs(obs_val, "obs") {
                    Ok(o) => o,
                    Err(err) => {
                        write_json_line(&mut stdout, &json!({"error": err}))?;
                        continue;
                    }
                };

                let step = req.get("step").and_then(Value::as_i64).unwrap_or(0);
                let action = controller.act(cmd, &obs, step);
                write_json_line(&mut stdout, &json!({"action": action}))?;
            }
            _ => {
                write_json_line(
                    &mut stdout,
                    &json!({"error": format!("unknown request type: {req_type}")}),
                )?;
            }
        }
    }

    Ok(())
}
