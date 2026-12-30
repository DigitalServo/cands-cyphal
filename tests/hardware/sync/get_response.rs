use std::{f64::consts::PI, thread, time::Duration};

use super::{set_and_print, start_p2p};
use crate::{check_parameters, current_limit, enable_drive, print_state, require_drive_on, require_parameters, Deadline, Servo, TestResult, CHANNEL};

#[test]
#[ignore = "rotates the motor"]
fn get_response() -> TestResult {
    let mut servo = Servo::connect()?;
    require_parameters(check_parameters(&mut servo)?)?;

    set_and_print(&mut servo, "DriveMode", &["P2PControlBiSSCMTL".to_string()])?;
    // Absolute: 0.0, Incremental: 1.0
    set_and_print(&mut servo, "P2PIncrementMode", &[0.0])?;
    servo.stop_on_drop();
    require_drive_on(enable_drive(&mut servo)?)?;
    set_and_print(&mut servo, "PositionCtrlBandwidth", &[400.0])?;

    start_p2p(&mut servo, &[2.0 * PI, 10.0, current_limit(0.05)])?;

    let (mut position, mut force) = (0.0, 0.0);
    let deadline = Deadline::new();
    while servo.get_scalar_response::<f64>(CHANNEL, "p2pstatus")? != Some(0.0) {
        if let Some(x) = servo.get_scalar_response(CHANNEL, "position")? { position = x; }
        if let Some(x) = servo.get_scalar_response(CHANNEL, "force")? { force = x; }
        print_state(position, force);
        thread::sleep(Duration::from_millis(10));
        require_drive_on(servo.get_scalar_response(CHANNEL, "drive")?)?;
        deadline.check()?;
    }
    println!("\nP2P task have finished");

    servo.stop()
}
