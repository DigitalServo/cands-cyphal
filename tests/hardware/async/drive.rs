use std::f64::consts::PI;

use super::{get_f64, set_and_print, start_p2p};
use crate::{check_parameters, enable_drive, require_drive_on, require_parameters, Deadline, Servo, TestResult};

#[tokio::test]
#[ignore = "rotates the motor"]
async fn async_p2p_drive() -> TestResult {
    let mut servo = Servo::connect()?;
    require_parameters(check_parameters(&mut servo)?)?;

    set_and_print(&mut servo, "DriveMode", &["P2PControlBiSSCMTL".to_string()]).await?;
    // Absolute: 0.0, Incremental: 1.0
    set_and_print(&mut servo, "P2PIncrementMode", &[0.0]).await?;
    servo.stop_on_drop();
    require_drive_on(enable_drive(&mut servo)?)?;
    set_and_print(&mut servo, "PositionCtrlBandwidth", &[400.0]).await?;

    for position in [2.0 * PI, -2.0 * PI] {
        start_p2p(&mut servo, &[position, 1.0]).await?;
        let deadline = Deadline::new();
        while get_f64(&mut servo, "p2pstatus").await? != Some(0.0) {
            require_drive_on(get_f64(&mut servo, "drive").await?)?;
            deadline.check()?;
        }
        println!("P2P task have finished");
    }

    servo.stop()
}
