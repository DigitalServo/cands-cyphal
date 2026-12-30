use std::{thread, time::Duration};

use super::set_and_print;
use crate::{reset_drive, Servo, TestResult};

/// Receive an error which a servo notifies. It only prints whether the error was detected.
#[test]
#[ignore = "enables the drive"]
fn error_handler() -> TestResult {
    let mut servo = Servo::connect()?;

    set_and_print(&mut servo, "DriveMode", &["ErrorTest".to_string()])?;
    reset_drive(&mut servo)?;
    servo.stop_on_drop();
    set_and_print(&mut servo, "drive", &[true])?;

    for _ in 0..10 {
        if servo.get_error(None)?.is_some() {
            println!("detect error");
            break;
        }
        thread::sleep(Duration::from_millis(500));
    }

    servo.stop()
}
