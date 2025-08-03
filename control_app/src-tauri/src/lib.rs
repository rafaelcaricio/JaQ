mod hardware;
mod commands;

use hardware::servo_controller::ServoController;
use commands::servo_commands::{ServoState, *};
use std::sync::{Arc, Mutex};
use log::{info, error};

// Learn more about Tauri commands at https://tauri.app/develop/calling-rust/
#[tauri::command]
fn greet(name: &str) -> String {
    format!("Hello, {}! You've been greeted from Rust!", name)
}

#[cfg_attr(mobile, tauri::mobile_entry_point)]
pub fn run() {
    // Initialize logging
    env_logger::Builder::from_default_env()
        .filter_level(log::LevelFilter::Info)
        .init();
    
    info!("🚀 Starting JaQ Robot Control Application");
    info!("📋 Stage 1: Foundation and Core Setup");
    
    // Initialize servo controller state
    let servo_controller = Arc::new(Mutex::new(ServoController::new()));
    info!("🎛️ Servo controller initialized");

    match tauri::Builder::default()
        .plugin(tauri_plugin_opener::init())
        .manage(servo_controller)
        .invoke_handler(tauri::generate_handler![
            greet,
            list_serial_ports,
            connect_to_port,
            disconnect_from_port,
            get_connection_status,
            test_servo,
            set_servo_angle,
            get_servo_angle,
            set_servo_torque,
            scan_for_servos,
            move_servo_to_position,
            run_servo_demo
        ])
        .run(tauri::generate_context!()) {
        Ok(_) => info!("✅ Application shut down successfully"),
        Err(e) => error!("❌ Application error: {}", e),
    }
}
