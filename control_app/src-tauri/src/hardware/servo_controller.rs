use rustypot::servo::feetech::scs225_c006::Scs225C006Controller;
use serde::{Deserialize, Serialize};
use std::f64::consts::PI;
use std::time::Duration;
use thiserror::Error;
use log::{info, warn, error, debug};

struct ServoTrim {
    offset: i32,
    direction: i32,
}

const SERVO_TRIMS: [ServoTrim; 13] = [
    ServoTrim { offset: 0,    direction: 0 },  // index 0 unused
    ServoTrim { offset: 1240, direction: 1 },   // ID 1: Back Right Ankle
    ServoTrim { offset: 2839, direction: -1 },  // ID 2: Front Left Ankle
    ServoTrim { offset: 2885, direction: -1 },  // ID 3: Back Left Ankle
    ServoTrim { offset: 1263, direction: 1 },   // ID 4: Front Right Ankle
    ServoTrim { offset: 1193, direction: -1 },  // ID 5: Back Right Knee
    ServoTrim { offset: 2951, direction: 1 },   // ID 6: Front Left Knee
    ServoTrim { offset: 3025, direction: 1 },   // ID 7: Back Left Knee
    ServoTrim { offset: 1142, direction: -1 },  // ID 8: Front Right Knee
    ServoTrim { offset: 2074, direction: -1 },  // ID 9: Back Right Hip
    ServoTrim { offset: 2089, direction: -1 },  // ID 10: Front Left Hip
    ServoTrim { offset: 2071, direction: 1 },   // ID 11: Back Left Hip
    ServoTrim { offset: 2048, direction: 1 },   // ID 12: Front Right Hip
];

fn logical_to_physical(servo_id: u8, angle_rad: f64) -> f64 {
    let trim = &SERVO_TRIMS[servo_id as usize];
    let offset_rad = (trim.offset as f64 - 2048.0) * PI / 2048.0;
    angle_rad * trim.direction as f64 + offset_rad
}

fn physical_to_logical(servo_id: u8, physical_rad: f64) -> f64 {
    let trim = &SERVO_TRIMS[servo_id as usize];
    let offset_rad = (trim.offset as f64 - 2048.0) * PI / 2048.0;
    (physical_rad - offset_rad) * trim.direction as f64
}

#[derive(Error, Debug)]
pub enum ServoError {
    #[error("Serial port error: {0}")]
    Serial(#[from] serialport::Error),
    #[error("Communication error: {0}")]
    Communication(String),
    #[error("Controller not connected")]
    NotConnected,
}

#[derive(Debug, Serialize, Deserialize)]
pub struct ServoStatus {
    pub id: u8,
    pub position: Option<f64>,
    pub torque_enabled: bool,
    pub connected: bool,
}

#[derive(Debug, Serialize, Deserialize)]
pub struct ConnectionInfo {
    pub port: String,
    pub connected: bool,
    pub servo_count: usize,
}

#[derive(Debug, Serialize, Deserialize)]
pub struct ServoTelemetry {
    pub id: u8,
    pub position_deg: Option<f64>,
    pub speed: Option<f64>,
    pub load: Option<u16>,
    pub voltage: Option<f64>,
    pub temperature: Option<u8>,
}

pub struct ServoController {
    controller: Option<Scs225C006Controller>,
    port_name: Option<String>,
}

impl Default for ServoController {
    fn default() -> Self {
        Self::new()
    }
}

impl ServoController {
    pub fn new() -> Self {
        info!("🎛️ Creating new ServoController instance");
        Self {
            controller: None,
            port_name: None,
        }
    }

    pub fn connect(&mut self, port: &str) -> Result<(), ServoError> {
        info!("🔌 Attempting to connect to serial port: {}", port);
        debug!("📋 Connection parameters: baud=1000000, timeout=1000ms");
        
        let serial_port = serialport::new(port, 1_000_000)
            .timeout(Duration::from_millis(1000))
            .open()
            .map_err(|e| {
                error!("❌ Failed to open serial port {}: {}", port, e);
                ServoError::Serial(e)
            })?;

        info!("✅ Serial port {} opened successfully", port);

        let controller = Scs225C006Controller::new()
            .with_protocol_v1()
            .with_serial_port(serial_port);

        self.controller = Some(controller);
        self.port_name = Some(port.to_string());
        
        info!("🎛️ Servo controller connected to {}", port);
        Ok(())
    }

    pub fn disconnect(&mut self) {
        if let Some(port) = &self.port_name {
            info!("🔌 Disconnecting from serial port: {}", port);
        } else {
            info!("🔌 Disconnecting servo controller");
        }

        self.disable_all_torque();

        self.controller = None;
        self.port_name = None;

        info!("✅ Servo controller disconnected");
    }

    pub fn disable_all_torque(&mut self) {
        if let Some(controller) = self.controller.as_mut() {
            info!("⚡ Disabling torque on all servos before disconnect");
            for servo_id in 1..=12u8 {
                if let Err(e) = controller.write_torque_enable(servo_id, false) {
                    debug!("Servo {} torque disable failed (may not be connected): {:?}", servo_id, e);
                }
            }
        }
    }

    pub fn is_connected(&self) -> bool {
        self.controller.is_some()
    }

    pub fn get_connection_info(&self) -> ConnectionInfo {
        ConnectionInfo {
            port: self.port_name.clone().unwrap_or_default(),
            connected: self.is_connected(),
            servo_count: if self.is_connected() { 12 } else { 0 },
        }
    }

    pub fn test_servo_communication(&mut self, servo_id: u8) -> Result<ServoStatus, ServoError> {
        debug!("🔍 Testing communication with servo ID: {}", servo_id);
        let controller = self.controller.as_mut().ok_or(ServoError::NotConnected)?;
        
        // Try to read the present position to test communication (like rustypot example)
        match controller.read_present_position(servo_id) {
            Ok(positions) => {
                if let Some(&position_rad) = positions.first() {
                    let position_deg = position_rad.to_degrees();
                    info!("✅ Servo {} responded - position: {:.1}°", servo_id, position_deg);
                    
                    Ok(ServoStatus {
                        id: servo_id,
                        position: Some(position_deg),
                        torque_enabled: false, // We'd need to read this separately
                        connected: true,
                    })
                } else {
                    warn!("⚠️ Servo {} responded but no position data", servo_id);
                    Ok(ServoStatus {
                        id: servo_id,
                        position: None,
                        torque_enabled: false,
                        connected: true,
                    })
                }
            }
            Err(e) => {
                debug!("❌ Servo {} not responding: {:?}", servo_id, e);
                Ok(ServoStatus {
                    id: servo_id,
                    position: None,
                    torque_enabled: false,
                    connected: false,
                })
            }
        }
    }

    pub fn set_servo_position(&mut self, servo_id: u8, angle_radians: f64) -> Result<(), ServoError> {
        let physical = logical_to_physical(servo_id, angle_radians);
        info!("🎯 Setting servo {} to {:.1}° (physical {:.1}°)",
              servo_id, angle_radians.to_degrees(), physical.to_degrees());
        let controller = self.controller.as_mut().ok_or(ServoError::NotConnected)?;

        controller.write_goal_position(servo_id, physical)
            .map_err(|e| {
                error!("❌ Failed to set position for servo {}: {:?}", servo_id, e);
                ServoError::Communication(format!("Position write failed: {:?}", e))
            })?;

        Ok(())
    }

    pub fn set_torque_enable(&mut self, servo_id: u8, enable: bool) -> Result<(), ServoError> {
        info!("⚡ {} torque for servo {}", 
              if enable { "Enabling" } else { "Disabling" }, servo_id);
        let controller = self.controller.as_mut().ok_or(ServoError::NotConnected)?;
        
        // Use the same pattern as rustypot example with better error handling
        match controller.write_torque_enable(servo_id, enable) {
            Ok(_) => {
                info!("✅ Torque {} for servo {}", 
                      if enable { "enabled" } else { "disabled" }, servo_id);
                Ok(())
            }
            Err(e) => {
                warn!("⚠️ Torque {} failed for servo {}: {:?}, continuing anyway...", 
                      if enable { "enable" } else { "disable" }, servo_id, e);
                // Don't fail completely, like rustypot example does
                Ok(())
            }
        }
    }

    pub fn read_servo_position(&mut self, servo_id: u8) -> Result<f64, ServoError> {
        debug!("📖 Reading position from servo {}", servo_id);
        let controller = self.controller.as_mut().ok_or(ServoError::NotConnected)?;

        controller.read_present_position(servo_id)
            .map_err(|e| {
                error!("❌ Failed to read position from servo {}: {:?}", servo_id, e);
                ServoError::Communication(format!("Position read failed: {:?}", e))
            })
            .map(|pos_vec| {
                let physical = pos_vec.first().copied().unwrap_or(0.0);
                let logical = physical_to_logical(servo_id, physical);
                debug!("📍 Servo {} logical={:.1}° (physical={:.1}°)",
                       servo_id, logical.to_degrees(), physical.to_degrees());
                logical
            })
    }

    pub fn sync_set_positions(&mut self, ids: &[u8], angles_rad: &[f64]) -> Result<(), ServoError> {
        let controller = self.controller.as_mut().ok_or(ServoError::NotConnected)?;
        let physical: Vec<f64> = ids.iter().zip(angles_rad.iter())
            .map(|(&id, &a)| logical_to_physical(id, a))
            .collect();

        controller.sync_write_goal_position(ids, &physical)
            .map_err(|e| ServoError::Communication(format!("Sync write failed: {:?}", e)))
    }

    pub fn set_goal_speed(&mut self, servo_id: u8, speed: f64) -> Result<(), ServoError> {
        let controller = self.controller.as_mut().ok_or(ServoError::NotConnected)?;
        controller.write_goal_speed(servo_id, speed)
            .map_err(|e| ServoError::Communication(format!("Goal speed write failed: {:?}", e)))
    }

    pub fn set_goal_time(&mut self, servo_id: u8, time_ms: u16) -> Result<(), ServoError> {
        let controller = self.controller.as_mut().ok_or(ServoError::NotConnected)?;
        controller.write_goal_time(servo_id, time_ms)
            .map_err(|e| ServoError::Communication(format!("Goal time write failed: {:?}", e)))
    }

    pub fn read_telemetry(&mut self, servo_id: u8) -> Result<ServoTelemetry, ServoError> {
        let controller = self.controller.as_mut().ok_or(ServoError::NotConnected)?;

        let position_deg = controller.read_present_position(servo_id).ok()
            .and_then(|v| v.first().copied())
            .map(|p| physical_to_logical(servo_id, p).to_degrees());

        let speed = controller.read_present_speed(servo_id).ok()
            .and_then(|v| v.first().copied());

        let load = controller.read_present_load(servo_id).ok()
            .and_then(|v| v.first().copied());

        let voltage = controller.read_present_voltage(servo_id).ok()
            .and_then(|v| v.first().copied())
            .map(|v| v as f64 / 10.0);

        let temperature = controller.read_present_temperature(servo_id).ok()
            .and_then(|v| v.first().copied());

        Ok(ServoTelemetry { id: servo_id, position_deg, speed, load, voltage, temperature })
    }

    pub fn list_available_ports() -> Result<Vec<String>, ServoError> {
        info!("🔍 Scanning for available serial ports");
        let ports = serialport::available_ports()
            .map_err(|e| {
                error!("❌ Failed to list serial ports: {}", e);
                ServoError::Serial(e)
            })?;
        
        let port_names: Vec<String> = ports.iter().map(|p| p.port_name.clone()).collect();
        
        if port_names.is_empty() {
            warn!("⚠️ No serial ports found");
        } else {
            info!("📋 Found {} serial port(s): {:?}", port_names.len(), port_names);
        }
        
        Ok(port_names)
    }
}