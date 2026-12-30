use std::time::Duration;

use super::set_and_print;
use crate::{reset_drive, Servo, TestResult};

/// Receive an error which a servo notifies. It only prints whether the error was detected.
#[tokio::test]
#[ignore = "enables the drive"]
async fn async_error_handler() -> TestResult {
    let mut servo = Servo::connect()?;

    set_and_print(&mut servo, "DriveMode", &["ErrorTest".to_string()]).await?;
    reset_drive(&mut servo)?;
    servo.stop_on_drop();
    set_and_print(&mut servo, "drive", &[true]).await?;

    for _ in 0..10 {
        if servo.get_error(None)?.is_some() {
            println!("detect error");
            break;
        }
        tokio::time::sleep(Duration::from_millis(500)).await;
    }

    servo.stop()
}
