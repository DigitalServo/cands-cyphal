use std::{f64::consts::PI, time::Duration};

use cands_cyphal::AsyncCANInterface;

use crate::{async_interface, check_parameters, enable_drive, lock_device, print_state, require_drive_on, require_parameters, Deadline, TestResult, CHANNEL, RETRY_COUNT, TIMEOUT};

/// The same motion as `async_p2p_drive`, while the position and force are monitored like GUI.
#[tokio::test]
#[ignore = "rotates the motor"]
async fn async_interface_p2p_drive() -> TestResult {
    let _lock = lock_device();
    let can = async_interface();
    can.set_timeout(TIMEOUT);
    can.set_retry_count(RETRY_COUNT);
    can.connect().await?;

    // The drive must be disabled whether or not the motion succeeded.
    let result = p2p_drive(&can).await;
    let stopped = can.drive_disable(CHANNEL).await;
    if let Err(e) = &stopped { eprintln!("FAILED TO DISABLE THE DRIVE: {e}"); }

    // Wait until the device is closed, so that the next test can open it.
    can.disconnect().await;

    result?;
    Ok(stopped?)
}

/// It must not panic, because the caller disables the drive after this function returns.
async fn p2p_drive(can: &AsyncCANInterface) -> TestResult {
    require_parameters(can.run(check_parameters).await?)?;

    can.set_value(CHANNEL, "DriveMode", &["P2PControlBiSSCMTL".to_string()]).await?;
    // Absolute: 0.0, Incremental: 1.0
    can.set_value(CHANNEL, "P2PIncrementMode", &[0.0]).await?;
    require_drive_on(can.run(enable_drive).await?)?;
    can.set_value(CHANNEL, "PositionCtrlBandwidth", &[400.0]).await?;

    let position = can.watch_value(CHANNEL, "position", Duration::from_millis(100));
    let force = can.watch_value(CHANNEL, "force", Duration::from_millis(100));
    let latest = |x: &tokio::sync::watch::Receiver<cands_cyphal::Reading>| {
        x.borrow().value.as_ref()
            .and_then(|x| x.first().cloned())
            .and_then(|x| f64::try_from(x).ok())
            .unwrap_or(f64::NAN)
    };

    for target in [2.0 * PI, -2.0 * PI] {
        can.set_value(CHANNEL, "cmdarray", &[target, 1.0]).await?;
        can.set_value(CHANNEL, "setting", &[true]).await?;
        can.set_value(CHANNEL, "execute", &[true]).await?;

        let deadline = Deadline::new();
        while can.get_scalar::<f64>(CHANNEL, "p2pstatus").await? != 0.0 {
            print_state(latest(&position), latest(&force));
            require_drive_on(Some(can.get_scalar(CHANNEL, "drive").await?))?;
            deadline.check()?;
        }
        println!("\nP2P task have finished");
    }
    Ok(())
}
