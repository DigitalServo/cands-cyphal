//! `drive`, `error` and `get_response` use async functions of `CANInterface`, and `interface` uses `AsyncCANInterface`.

mod drive;
mod error;
mod get_response;
mod interface;

use cands_cyphal::serde::digitalservo::dictionary::{DigitalServoPrimitiveData, IntoDigitalServoDataType};

use crate::{Servo, TestResult, CHANNEL};

/// Set a value, and print the value read back.
async fn set_and_print<T>(servo: &mut Servo, key: &str, value: &[T]) -> TestResult
where
    T: Clone + IntoDigitalServoDataType + Into<DigitalServoPrimitiveData>
{
    servo.async_send_digitalservo_set_value(CHANNEL, key, value).await?;
    let ret = servo.async_send_digitalservo_get_value(CHANNEL, key).await?;
    println!("{:?}: {:?}", key, ret.last().map(|x| &x.data.value));
    Ok(())
}

async fn get_f64(servo: &mut Servo, key: &str) -> TestResult<Option<f64>> {
    let ret = servo.async_send_digitalservo_get_value(CHANNEL, key).await?;
    Ok(match ret.last().and_then(|x| x.data.value.first()) {
        Some(DigitalServoPrimitiveData::F64(x)) => Some(*x),
        _ => None,
    })
}

async fn start_p2p(servo: &mut Servo, command: &[f64]) -> TestResult {
    servo.async_send_digitalservo_set_value(CHANNEL, "cmdarray", command).await?;
    servo.async_send_digitalservo_set_value(CHANNEL, "setting", &[true]).await?;
    servo.async_send_digitalservo_set_value(CHANNEL, "execute", &[true]).await?;
    Ok(())
}
