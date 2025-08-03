use rustypot::servo::feetech::scs225_c006::Scs225C006Controller;
use std::{thread, time::Duration};

fn main() -> Result<(), Box<dyn std::error::Error>> {
    let serial_port = serialport::new("/dev/cu.usbmodem5A680113791", 1_000_000)
        .timeout(Duration::from_millis(1000))
        .open()?;

    let mut c = Scs225C006Controller::new()
        .with_protocol_v1()
        .with_serial_port(serial_port);
    let servo_id = 2;
    // Try a simple read operation first to test communication
    println!("Testing communication with servo ID 1...");

    // Try reading the servo ID register first (simpler operation)
    match c.read_id(servo_id) {
        Ok(ids) => println!("✓ Successfully read servo IDs: {:?}", ids),
        Err(e) => {
            println!("✗ Failed to read servo ID: {:?}", e);
            println!("This suggests communication issues. Check:");
            println!("1. Servo is powered on");
            println!("2. Servo ID is set to 1");
            println!("3. Serial cable is properly connected");
            println!("4. Baud rate matches (should be 1M)");
            return Ok(());
        }
    }

    c.write_torque_enable(servo_id, true).unwrap_or_else(|e| {
        println!("Warning: Torque enable failed: {}, continuing anyway...", e);
    });
    thread::sleep(Duration::from_millis(100));
    c.write_goal_position(servo_id, 100_f64.to_radians())
        .unwrap();
    thread::sleep(Duration::from_millis(1000));

    // Disable torque when done (ignore errors)
    println!("Disabling torque...");
    c.write_torque_enable(servo_id, false).unwrap_or_else(|e| {
        println!("Warning: Torque disable failed: {}", e);
    });
    Ok(())
}
