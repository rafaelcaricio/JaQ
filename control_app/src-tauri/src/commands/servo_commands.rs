use crate::hardware::servo_controller::{ServoController, ServoStatus, ServoTelemetry, ConnectionInfo};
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
pub async fn scan_for_servos(
    servo_state: State<'_, ServoState>,
) -> Result<Vec<u8>, String> {
    info!("🔍 Frontend requested servo scan");
    
    // Check connection first (release mutex quickly)
    {
        let controller = servo_state.lock().map_err(|e| {
            error!("❌ Mutex lock failed in scan_for_servos: {}", e);
            format!("Mutex error: {}", e)
        })?;
        
        if !controller.is_connected() {
            warn!("⚠️ Scan requested but not connected to any port");
            return Err("Not connected to any port".to_string());
        }
    }
    
    info!("🔍 Starting servo scan for IDs 1-12");
    let mut found_servos = Vec::new();
    
    for servo_id in 1..=12u8 {
        debug!("🔍 Testing servo ID {}", servo_id);
        
        // Acquire mutex for each servo test (release quickly)
        let test_result = {
            let mut controller = servo_state.lock().map_err(|e| {
                error!("❌ Mutex lock failed for servo {}: {}", servo_id, e);
                format!("Mutex error: {}", e)
            })?;
            
            controller.test_servo_communication(servo_id)
        };
        
        match test_result {
            Ok(status) => {
                if status.connected {
                    info!("✅ Found servo at ID {}", servo_id);
                    found_servos.push(servo_id);
                } else {
                    debug!("❌ No response from servo ID {}", servo_id);
                }
            }
            Err(e) => {
                debug!("❌ Error testing servo ID {}: {}", servo_id, e);
            }
        }
        
        // Small delay between tests to avoid overwhelming the bus
        tokio::time::sleep(tokio::time::Duration::from_millis(10)).await;
    }
    
    if found_servos.is_empty() {
        warn!("⚠️ No servos found in scan range 1-12");
        info!("💡 Try checking:");
        info!("💡 - Servo power connections");
        info!("💡 - Servo ID configuration (might be outside 1-12 range)");
        info!("💡 - Baud rate settings");
        info!("💡 - Physical wiring (TX/RX)");
    } else {
        info!("🎯 Scan complete: found {} servo(s) at IDs: {:?}", 
              found_servos.len(), found_servos);
    }
    
    Ok(found_servos)
}


#[tauri::command]
pub async fn move_servo_to_position(
    servo_id: u8,
    target_degrees: f64,
    servo_state: State<'_, ServoState>,
) -> Result<String, String> {
    info!("🎯 Moving servo {} to {:.1}°", servo_id, target_degrees);
    
    // Step 1: Read current position and enable torque (like rustypot example)
    info!("📖 Reading current position...");
    let current_pos = {
        let mut controller = servo_state.lock().map_err(|e| {
            error!("❌ Mutex lock failed: {}", e);
            format!("Mutex error: {}", e)
        })?;
        
        if !controller.is_connected() {
            return Err("Not connected to any port".to_string());
        }
        
        let current_pos = match controller.read_servo_position(servo_id) {
            Ok(pos_rad) => {
                let pos_deg = pos_rad.to_degrees();
                info!("📍 Servo {} current position: {:.1}°", servo_id, pos_deg);
                pos_deg
            }
            Err(e) => {
                error!("❌ Failed to read current position from servo {}: {}", servo_id, e);
                return Err(format!("Failed to read current position: {}", e));
            }
        };
        
        // Step 2: Enable torque (like rustypot example)
        info!("⚡ Enabling torque for servo {}...", servo_id);
        controller.set_torque_enable(servo_id, true).map_err(|e| format!("Torque enable failed: {}", e))?;
        
        current_pos
    }; // controller dropped here
    
    // Sleep after torque enable (like rustypot example)
    tokio::time::sleep(tokio::time::Duration::from_millis(100)).await;
    
    // Step 3: Send movement command
    {
        let mut controller = servo_state.lock().map_err(|e| {
            format!("Mutex error: {}", e)
        })?;
        
        info!("🎯 Moving servo {} from {:.1}° to {:.1}°", servo_id, current_pos, target_degrees);
        let target_rad = target_degrees.to_radians();
        controller.set_servo_position(servo_id, target_rad).map_err(|e| format!("Position set failed: {}", e))?;
    } // controller dropped here
    
    // Sleep after movement command (like rustypot example)
    tokio::time::sleep(tokio::time::Duration::from_millis(100)).await;
    
    // Step 4: Wait for movement to complete and read final position (reduced from 1200ms for faster response)
    tokio::time::sleep(tokio::time::Duration::from_millis(400)).await;
    
    let final_pos = {
        let mut controller = servo_state.lock().map_err(|e| {
            format!("Mutex error: {}", e)
        })?;
        
        match controller.read_servo_position(servo_id) {
            Ok(pos_rad) => {
                let pos_deg = pos_rad.to_degrees();
                info!("🏁 Servo {} final position: {:.1}°", servo_id, pos_deg);
                pos_deg
            }
            Err(e) => {
                warn!("⚠️ Failed to read final position from servo {}: {}", servo_id, e);
                target_degrees // Assume it worked
            }
        }
    }; // controller dropped here
    
    let result = format!(
        "Servo {} moved from {:.1}° to {:.1}° (target: {:.1}°)", 
        servo_id, current_pos, final_pos, target_degrees
    );
    info!("✅ {}", result);
    Ok(result)
}

#[tauri::command]
pub async fn disable_all_servos(
    servo_state: State<'_, ServoState>,
) -> Result<(), String> {
    info!("🛑 Emergency: disabling all servo torque");

    let mut controller = servo_state.lock().map_err(|e| {
        format!("Mutex error: {}", e)
    })?;

    if !controller.is_connected() {
        return Err("Not connected to any port".to_string());
    }

    controller.disable_all_torque();
    info!("✅ All servos disabled");
    Ok(())
}

#[tauri::command]
pub async fn sync_set_positions(
    servo_ids: Vec<u8>,
    angles_degrees: Vec<f64>,
    servo_state: State<'_, ServoState>,
) -> Result<(), String> {
    info!("🎯 Sync write {} servos", servo_ids.len());
    let angles_rad: Vec<f64> = angles_degrees.iter().map(|d| d.to_radians()).collect();

    let mut controller = servo_state.lock().map_err(|e| format!("Mutex error: {}", e))?;
    controller.sync_set_positions(&servo_ids, &angles_rad)
        .map_err(|e| format!("Sync write failed: {}", e))
}

#[tauri::command]
pub async fn set_goal_speed(
    servo_id: u8,
    speed: f64,
    servo_state: State<'_, ServoState>,
) -> Result<(), String> {
    let mut controller = servo_state.lock().map_err(|e| format!("Mutex error: {}", e))?;
    controller.set_goal_speed(servo_id, speed)
        .map_err(|e| format!("Goal speed failed: {}", e))
}

#[tauri::command]
pub async fn set_goal_time(
    servo_id: u8,
    time_ms: u16,
    servo_state: State<'_, ServoState>,
) -> Result<(), String> {
    let mut controller = servo_state.lock().map_err(|e| format!("Mutex error: {}", e))?;
    controller.set_goal_time(servo_id, time_ms)
        .map_err(|e| format!("Goal time failed: {}", e))
}

#[tauri::command]
pub async fn read_servo_telemetry(
    servo_id: u8,
    servo_state: State<'_, ServoState>,
) -> Result<ServoTelemetry, String> {
    let mut controller = servo_state.lock().map_err(|e| format!("Mutex error: {}", e))?;
    controller.read_telemetry(servo_id)
        .map_err(|e| format!("Telemetry read failed: {}", e))
}

#[tauri::command]
pub async fn read_all_positions(
    servo_state: State<'_, ServoState>,
) -> Result<Vec<(u8, Option<f64>)>, String> {
    let mut controller = servo_state.lock().map_err(|e| format!("Mutex error: {}", e))?;

    if !controller.is_connected() {
        return Err("Not connected".to_string());
    }

    let mut results = Vec::new();
    for id in 1..=12u8 {
        let pos = controller.read_servo_position(id).ok().map(|r| r.to_degrees());
        results.push((id, pos));
    }
    Ok(results)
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