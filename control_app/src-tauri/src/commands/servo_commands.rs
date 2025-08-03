use crate::hardware::servo_controller::{ServoController, ServoStatus, ConnectionInfo};
use std::sync::{Arc, Mutex};
use tauri::State;
use log::{info, warn, error, debug};

// Global servo controller state
pub type ServoState = Arc<Mutex<ServoController>>;

#[tauri::command]
pub async fn list_serial_ports() -> Result<Vec<String>, String> {
    info!("🔍 Frontend requested serial port list");
    
    match ServoController::list_available_ports() {
        Ok(ports) => {
            info!("✅ Successfully listed {} ports for frontend", ports.len());
            Ok(ports)
        }
        Err(e) => {
            error!("❌ Failed to list ports for frontend: {}", e);
            Err(format!("Failed to list ports: {}", e))
        }
    }
}

#[tauri::command]
pub async fn connect_to_port(
    port: String,
    servo_state: State<'_, ServoState>,
) -> Result<ConnectionInfo, String> {
    info!("🔌 Frontend requested connection to port: {}", port);
    
    let mut controller = servo_state.lock().map_err(|e| {
        error!("❌ Mutex lock failed in connect_to_port: {}", e);
        format!("Mutex error: {}", e)
    })?;
    
    match controller.connect(&port) {
        Ok(_) => {
            let info = controller.get_connection_info();
            info!("✅ Successfully connected to {} for frontend", port);
            Ok(info)
        }
        Err(e) => {
            error!("❌ Connection to {} failed for frontend: {}", port, e);
            Err(format!("Connection failed: {}", e))
        }
    }
}

#[tauri::command]
pub async fn disconnect_from_port(
    servo_state: State<'_, ServoState>,
) -> Result<(), String> {
    info!("🔌 Frontend requested disconnection");
    
    let mut controller = servo_state.lock().map_err(|e| {
        error!("❌ Mutex lock failed in disconnect_from_port: {}", e);
        format!("Mutex error: {}", e)
    })?;
    
    controller.disconnect();
    info!("✅ Disconnected successfully for frontend");
    Ok(())
}

#[tauri::command]
pub async fn get_connection_status(
    servo_state: State<'_, ServoState>,
) -> Result<ConnectionInfo, String> {
    debug!("📊 Frontend requested connection status");
    
    let controller = servo_state.lock().map_err(|e| {
        error!("❌ Mutex lock failed in get_connection_status: {}", e);
        format!("Mutex error: {}", e)
    })?;
    
    let info = controller.get_connection_info();
    debug!("📊 Returning connection status: connected={}", info.connected);
    Ok(info)
}

#[tauri::command]
pub async fn test_servo(
    servo_id: u8,
    servo_state: State<'_, ServoState>,
) -> Result<ServoStatus, String> {
    info!("🧪 Frontend requested servo {} test", servo_id);
    
    let mut controller = servo_state.lock().map_err(|e| {
        error!("❌ Mutex lock failed in test_servo: {}", e);
        format!("Mutex error: {}", e)
    })?;
    
    match controller.test_servo_communication(servo_id) {
        Ok(status) => {
            info!("✅ Servo {} test completed for frontend: connected={}", 
                  servo_id, status.connected);
            Ok(status)
        }
        Err(e) => {
            error!("❌ Servo {} test failed for frontend: {}", servo_id, e);
            Err(format!("Servo test failed: {}", e))
        }
    }
}

#[tauri::command]
pub async fn set_servo_angle(
    servo_id: u8,
    angle_degrees: f64,
    servo_state: State<'_, ServoState>,
) -> Result<(), String> {
    info!("🎯 Frontend requested set servo {} to {:.1}°", servo_id, angle_degrees);
    
    let mut controller = servo_state.lock().map_err(|e| {
        error!("❌ Mutex lock failed in set_servo_angle: {}", e);
        format!("Mutex error: {}", e)
    })?;
    
    let angle_radians = angle_degrees.to_radians();
    match controller.set_servo_position(servo_id, angle_radians) {
        Ok(_) => {
            info!("✅ Successfully set servo {} angle for frontend", servo_id);
            Ok(())
        }
        Err(e) => {
            error!("❌ Failed to set servo {} angle for frontend: {}", servo_id, e);
            Err(format!("Failed to set servo position: {}", e))
        }
    }
}

#[tauri::command]
pub async fn get_servo_angle(
    servo_id: u8,
    servo_state: State<'_, ServoState>,
) -> Result<f64, String> {
    debug!("📖 Frontend requested servo {} angle", servo_id);
    
    let mut controller = servo_state.lock().map_err(|e| {
        error!("❌ Mutex lock failed in get_servo_angle: {}", e);
        format!("Mutex error: {}", e)
    })?;
    
    match controller.read_servo_position(servo_id) {
        Ok(radians) => {
            let degrees = radians.to_degrees();
            debug!("✅ Read servo {} angle for frontend: {:.1}°", servo_id, degrees);
            Ok(degrees)
        }
        Err(e) => {
            error!("❌ Failed to read servo {} angle for frontend: {}", servo_id, e);
            Err(format!("Failed to read servo position: {}", e))
        }
    }
}

#[tauri::command]
pub async fn set_servo_torque(
    servo_id: u8,
    enable: bool,
    servo_state: State<'_, ServoState>,
) -> Result<(), String> {
    info!("⚡ Frontend requested {} torque for servo {}", 
          if enable { "enable" } else { "disable" }, servo_id);
    
    let mut controller = servo_state.lock().map_err(|e| {
        error!("❌ Mutex lock failed in set_servo_torque: {}", e);
        format!("Mutex error: {}", e)
    })?;
    
    match controller.set_torque_enable(servo_id, enable) {
        Ok(_) => {
            info!("✅ Successfully {} torque for servo {} from frontend", 
                  if enable { "enabled" } else { "disabled" }, servo_id);
            Ok(())
        }
        Err(e) => {
            error!("❌ Failed to {} torque for servo {} from frontend: {}", 
                   if enable { "enable" } else { "disable" }, servo_id, e);
            Err(format!("Failed to set torque enable: {}", e))
        }
    }
}

#[tauri::command]
pub async fn run_servo_demo(
    servo_state: State<'_, ServoState>,
) -> Result<String, String> {
    info!("🎬 Frontend requested servo demo");
    
    let mut controller = servo_state.lock().map_err(|e| {
        error!("❌ Mutex lock failed in run_servo_demo: {}", e);
        format!("Mutex error: {}", e)
    })?;
    
    if !controller.is_connected() {
        warn!("⚠️ Demo requested but not connected to any port");
        return Err("Not connected to any port".to_string());
    }
    
    let servo_id = 2; // Default servo for demo
    info!("🎬 Starting demo sequence with servo {}", servo_id);
    
    // Test communication first
    let status = controller.test_servo_communication(servo_id)
        .map_err(|e| {
            error!("❌ Demo failed - servo {} communication test: {}", servo_id, e);
            format!("Demo failed - communication test: {}", e)
        })?;
    
    if !status.connected {
        warn!("⚠️ Demo failed - servo {} not responding", servo_id);
        return Err(format!("Servo {} not responding", servo_id));
    }
    
    info!("🎬 Demo step 1: Enabling torque for servo {}", servo_id);
    controller.set_torque_enable(servo_id, true)
        .map_err(|e| {
            error!("❌ Demo failed - torque enable for servo {}: {}", servo_id, e);
            format!("Demo failed - torque enable: {}", e)
        })?;
    
    info!("🎬 Demo step 2: Moving servo {} to 100°", servo_id);
    controller.set_servo_position(servo_id, 100.0_f64.to_radians())
        .map_err(|e| {
            error!("❌ Demo failed - position set for servo {}: {}", servo_id, e);
            format!("Demo failed - position set: {}", e)
        })?;
    
    info!("🎬 Demo step 3: Disabling torque for servo {}", servo_id);
    controller.set_torque_enable(servo_id, false)
        .map_err(|e| {
            error!("❌ Demo failed - torque disable for servo {}: {}", servo_id, e);
            format!("Demo failed - torque disable: {}", e)
        })?;
    
    let result = format!("Demo completed successfully for servo {}", servo_id);
    info!("✅ {}", result);
    Ok(result)
}