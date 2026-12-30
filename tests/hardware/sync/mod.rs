mod check_status;
mod drive;
mod error;
mod get_response;

use cands_cyphal::serde::digitalservo::dictionary::{DigitalServoPrimitiveData, IntoDigitalServoDataType};

use crate::{Servo, TestResult, CHANNEL};

/// Set a value, and print the value read back.
fn set_and_print<T>(servo: &mut Servo, key: &str, value: &[T]) -> TestResult
where
    T: Clone + IntoDigitalServoDataType + Into<DigitalServoPrimitiveData>
{
    servo.send_digitalservo_set_value(CHANNEL, key, value)?;
    let ret = servo.send_digitalservo_get_value(CHANNEL, key)?;
    println!("{:?}: {:?}", key, ret.last().map(|x| &x.data.value));
    Ok(())
}

fn start_p2p(servo: &mut Servo, command: &[f64]) -> TestResult {
    servo.send_digitalservo_set_value(CHANNEL, "cmdarray", command)?;
    servo.send_digitalservo_set_value(CHANNEL, "setting", &[true])?;
    servo.send_digitalservo_set_value(CHANNEL, "execute", &[true])?;
    Ok(())
}
