use std::{f64::consts::PI, thread, time::Duration};

use super::{set_and_print, start_p2p};
use crate::{check_parameters, enable_drive, require_drive_on, require_parameters, Deadline, Servo, TestResult, CHANNEL};

#[test]
#[ignore = "rotates the motor"]
fn p2p_drive() -> TestResult {
    let mut servo = Servo::connect()?;
    require_parameters(check_parameters(&mut servo)?)?;

    set_and_print(&mut servo, "DriveMode", &["P2PControlBiSSCMTL".to_string()])?;
    // Absolute: 0.0, Incremental: 1.0
    set_and_print(&mut servo, "P2PIncrementMode", &[0.0])?;

    servo.stop_on_drop();
    require_drive_on(enable_drive(&mut servo)?)?;

    set_and_print(&mut servo, "PositionCtrlBandwidth", &[400.0])?;

    // Poll the status without waiting for each reply.
    start_p2p(&mut servo, &[2.0 * PI, 1.0])?;
    let deadline = Deadline::new();
    loop {
        servo.send_digitalservo_get_value_request(CHANNEL, "p2pstatus")?;
        thread::sleep(Duration::from_millis(10));
        if servo.get_scalar_response_from_buffer::<f64>(CHANNEL, "p2pstatus")? == Some(0.0) { break; }
        require_drive_on(servo.get_scalar_response(CHANNEL, "drive")?)?;
        deadline.check()?;
    }
    println!("P2P task have finished");

    // Poll the status by request and response.
    start_p2p(&mut servo, &[-2.0 * PI, 1.0])?;
    let deadline = Deadline::new();
    while servo.get_scalar_response::<f64>(CHANNEL, "p2pstatus")? != Some(0.0) {
        require_drive_on(servo.get_scalar_response(CHANNEL, "drive")?)?;
        deadline.check()?;
    }
    println!("P2P task have finished");

    servo.stop()
}
