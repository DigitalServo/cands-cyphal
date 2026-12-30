use crate::{check_parameters, require_parameters, Servo, TestResult, CHANNEL};

/// This test only reads a value.
#[test]
#[ignore = "requires an actual servo"]
fn check_status() -> TestResult {
    let mut servo = Servo::connect()?;
    let ret = servo.get_scalar_response::<f64>(CHANNEL, "drive")?;
    println!("\"drive\": {ret:?}");
    Ok(())
}

/// This test only reads values.
#[test]
#[ignore = "requires an actual servo"]
fn check_motor_parameters() -> TestResult {
    let mut servo = Servo::connect()?;
    require_parameters(check_parameters(&mut servo)?)
}
