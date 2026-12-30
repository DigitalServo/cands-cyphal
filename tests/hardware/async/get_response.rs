use std::{f64::consts::PI, time::Duration};

use super::{get_f64, set_and_print, start_p2p};
use crate::{check_parameters, current_limit, enable_drive, print_state, require_drive_on, require_parameters, Deadline, Servo, TestResult};

#[tokio::test]
#[ignore = "rotates the motor"]
async fn async_get_response() -> TestResult {
    let mut servo = Servo::connect()?;
    require_parameters(check_parameters(&mut servo)?)?;

    set_and_print(&mut servo, "DriveMode", &["P2PControlBiSSCMTL".to_string()]).await?;
    // Absolute: 0.0, Incremental: 1.0
    set_and_print(&mut servo, "P2PIncrementMode", &[0.0]).await?;
    servo.stop_on_drop();
    require_drive_on(enable_drive(&mut servo)?)?;
    set_and_print(&mut servo, "PositionCtrlBandwidth", &[400.0]).await?;

    start_p2p(&mut servo, &[2.0 * PI, 1.0, current_limit(0.5)]).await?;

    let (mut position, mut force) = (0.0, 0.0);
    let deadline = Deadline::new();
    while get_f64(&mut servo, "p2pstatus").await? != Some(0.0) {
        if let Some(x) = get_f64(&mut servo, "position").await? { position = x; }
        if let Some(x) = get_f64(&mut servo, "force").await? { force = x; }
        print_state(position, force);
        tokio::time::sleep(Duration::from_millis(10)).await;
        require_drive_on(get_f64(&mut servo, "drive").await?)?;
        deadline.check()?;
    }
    println!("\nP2P task have finished");

    servo.stop()
}
