//! Tests with an actual servo connected via USB (channel 1).
//!
//! **Most of them rotate the motor.** They are ignored by default. Run them by
//! ```sh
//! cargo test --features usb-ftdi,async --test hardware -- --ignored --test-threads=1 --nocapture
//! ```
//! The drive is disabled when a test finishes, fails, or panics, but **not** when it is killed (e.g., Ctrl-C)
//! or USB is disconnected. Be ready to cut the power off.

mod sync;
mod r#async;

use std::{ops::{Deref, DerefMut}, sync::{Mutex, MutexGuard}, time::{Duration, Instant}};

use cands_cyphal::{AsyncCANInterface, CANInterface};

type TestResult<T = ()> = Result<T, Box<dyn std::error::Error>>;

const CHANNEL: u8 = 1;
const TIMEOUT: Duration = Duration::from_millis(50);
const RETRY_COUNT: u32 = 20;

/// Upper limit of time to finish one P2P motion
const MOTION_TIMEOUT: Duration = Duration::from_secs(60);

/// The device can be opened by only one test at a time.
static DEVICE: Mutex<()> = Mutex::new(());

fn lock_device() -> MutexGuard<'static, ()> {
    DEVICE.lock().unwrap_or_else(|e| e.into_inner())
}

/// `CANInterface` which disables the drive when it is dropped, if the drive may be enabled.
struct Servo {
    canif: CANInterface,
    may_be_driving: bool,
    _lock: MutexGuard<'static, ()>,
}

impl Servo {
    fn connect() -> TestResult<Self> {
        let _lock = lock_device();
        let mut canif = CANInterface::new()?;
        canif.set_timeout(TIMEOUT);
        canif.set_retry_count(RETRY_COUNT);
        Ok(Self { canif, may_be_driving: false, _lock })
    }

    /// Call this before enabling the drive: it may be enabled even if the request results in an error.
    fn stop_on_drop(&mut self) {
        self.may_be_driving = true;
    }

    /// Disable the drive, and report its failure as that of the test.
    fn stop(mut self) -> TestResult {
        self.canif.drive_disable(CHANNEL)?;
        self.may_be_driving = false;
        Ok(())
    }
}

impl Drop for Servo {
    fn drop(&mut self) {
        if !self.may_be_driving { return; }
        match self.canif.drive_disable(CHANNEL) {
            Ok(()) => eprintln!("The drive was disabled."),
            Err(e) => eprintln!("FAILED TO DISABLE THE DRIVE: {e}"),
        }
    }
}

impl Deref for Servo {
    type Target = CANInterface;
    fn deref(&self) -> &CANInterface { &self.canif }
}

impl DerefMut for Servo {
    fn deref_mut(&mut self) -> &mut CANInterface { &mut self.canif }
}

fn async_interface() -> AsyncCANInterface {
    AsyncCANInterface::new()
}

/// Without these parameters, a servo finishes P2P control immediately without rotating the motor,
/// because its control period is `1 / SamplingFreq`.
fn check_parameters(canif: &mut CANInterface) -> cands_cyphal::Result<Vec<&'static str>> {
    // P2P control does not use "SpeedCtrlBandwidth", so that it may be zero.
    const REQUIRED: [&str; 12] = [
        "SamplingFreq", "R", "Ld", "Lq", "Phi", "Poles", "Jm",
        "CurrentLimit", "CurrentCtrlBandwidth", "PLLBandwidth", "PLLOmegaLPFBandwidth", "ABSEncResolution",
    ];
    let mut unset = vec![];
    for key in REQUIRED {
        let value = canif.get_scalar_response::<f64>(CHANNEL, key)?;
        println!("{key:?}: {value:?}");
        if !value.is_some_and(|x| x.is_finite() && x != 0.0) { unset.push(key); }
    }
    Ok(unset)
}

fn require_parameters(unset: Vec<&'static str>) -> TestResult {
    if unset.is_empty() { Ok(()) } else { Err(format!("parameters of the servo are not set: {unset:?}").into()) }
}

/// Return a servo from the error state: it ignores `drive = true` until it receives `drive = false`.
fn reset_drive(canif: &mut CANInterface) -> cands_cyphal::Result<()> {
    canif.send_digitalservo_set_value(CHANNEL, "drive", &[false])?;
    std::thread::sleep(Duration::from_millis(500));
    // Discard old error notifications.
    canif.get_error(Some(CHANNEL)).map(|_| ())
}

/// Enable the drive, and return the state of the servo. An error may occur just after the control started.
fn enable_drive(canif: &mut CANInterface) -> cands_cyphal::Result<Option<f64>> {
    reset_drive(canif)?;
    canif.send_digitalservo_set_value(CHANNEL, "drive", &[true])?;

    let mut state = None;
    for _ in 0..5 {
        std::thread::sleep(Duration::from_millis(100));
        state = canif.get_scalar_response(CHANNEL, "drive")?;
        if state != Some(1.0) { break; }
    }
    println!("\"drive\": {state:?}");
    Ok(state)
}

/// `state` is the value of "drive". 0: off, 1: on, 2: error.
///
/// "p2pstatus" is not updated after an error, so that this must be checked while waiting for a motion.
fn require_drive_on(state: Option<f64>) -> TestResult {
    match state {
        Some(1.0) => Ok(()),
        Some(2.0) => Err("the servo stopped due to an error (\"drive\" is 2)".into()),
        _ => Err(format!("the drive is not enabled (\"drive\" is {state:?})").into()),
    }
}

/// Limit of time to wait for a motion
struct Deadline(Instant);

impl Deadline {
    fn new() -> Self {
        Self(Instant::now() + MOTION_TIMEOUT)
    }

    fn check(&self) -> TestResult {
        if Instant::now() < self.0 { Ok(()) } else { Err("the motion did not finish in time".into()) }
    }
}

/// current_ref = tau_ref / mParamPhi / (mParamPoles/(T)2);
fn current_limit(tau_limit: f64) -> f64 {
    const NUM_OF_POLES: f64 = 16.0;
    const PHI: f64 = 0.0172;
    tau_limit / PHI / (NUM_OF_POLES / 2.0)
}

fn print_state(position: f64, force: f64) {
    use std::io::Write;
    print!("\rposition: {position:.03}, force: {force:.03}");
    let _ = std::io::stdout().flush();
}
