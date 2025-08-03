use rustypot::servo::feetech::scs225_c006::Scs225C006Controller;
use serde::{Deserialize, Serialize};
use std::time::Duration;
use thiserror::Error;
use log::{info, warn, error, debug};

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
        
        self.controller = None;
        self.port_name = None;
        
        info!("✅ Servo controller disconnected");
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
        info!("🎯 Setting servo {} position to {:.3} radians ({:.1}°)", 
              servo_id, angle_radians, angle_radians.to_degrees());
        let controller = self.controller.as_mut().ok_or(ServoError::NotConnected)?;
        
        controller.write_goal_position(servo_id, angle_radians)
            .map_err(|e| {
                error!("❌ Failed to set position for servo {}: {:?}", servo_id, e);
                ServoError::Communication(format!("Position write failed: {:?}", e))
            })?;
        
        info!("✅ Position command sent to servo {}", servo_id);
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
        
        // Use present position like rustypot example
        controller.read_present_position(servo_id)
            .map_err(|e| {
                error!("❌ Failed to read position from servo {}: {:?}", servo_id, e);
                ServoError::Communication(format!("Position read failed: {:?}", e))
            })
            .map(|pos_vec| {
                let position = pos_vec.first().copied().unwrap_or(0.0);
                debug!("📍 Servo {} position: {:.3} radians ({:.1}°)", 
                       servo_id, position, position.to_degrees());
                position
            })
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