use std::{sync::{Arc, Mutex}, time::{Duration, Instant}};

use cands_interface::simulator::Simulator;
use cands_presentation::cyphal::digitalservo::{dictionary::Dict, string::Str};

use super::*;
use crate::{CanFrame, CyphalMiddleware, CyphalRxAssembler, TCAN455xTranceiver};

/// Requests in order of arrival: "channel:key" for set, "channel:key?" for get
type Log = Arc<Mutex<Vec<String>>>;

/// Servos on all channels. A get returns the number of gets so far. Channel 9 does not reply.
fn servos(simulator: &Simulator, log: Log) {
    let node = CyphalMiddleware::<64>::new(0);
    let mut assembler = CyphalRxAssembler::new();
    let mut gets = 0.0;

    simulator.set_responder(move |frame| {
        let Some(request) = assembler.push(&node.parse_frame(frame.id, &frame.data).unwrap()).unwrap() else { return vec![] };
        let channel = request.props.destination_node_id;
        let (port_id, payload) = if request.props.port_id == 0x81 {
            log.lock().unwrap().push(format!("{channel}:{}", Dict::deserialize(&request.payload).unwrap().key));
            (0x87, vec![0])
        } else {
            let key = Str::deserialize(&request.payload).unwrap().value;
            log.lock().unwrap().push(format!("{channel}:{key}?"));
            gets += 1.0;
            (0x80, Dict::serialize(&key, &[gets]))
        };
        if channel == 9 { return vec![]; }
        CyphalMiddleware::<64>::new(channel).create_response_data(127, port_id, &payload, payload.len()).unwrap()
            .into_iter()
            .map(|x| CanFrame { id: x.xid, extended: true, data: x.payload[..x.payload_size].to_vec() })
            .collect()
    });
}

async fn connected() -> (Simulator, Log, AsyncCANInterface<Simulator>) {
    let (simulator, log) = (Simulator::new(), Log::default());
    servos(&simulator, log.clone());
    let handle = simulator.clone();
    let interface = AsyncCANInterface::with_opener(move || {
        CANInterface::with_tranceiver(TCAN455xTranceiver::with_driver(handle.clone()))
    });
    interface.set_timeout(Duration::from_millis(10));
    interface.set_retry_count(3);
    interface.connect().await.unwrap();
    (simulator, log, interface)
}

/// Keep the thread busy, so that the following requests are queued.
fn occupy(interface: &AsyncCANInterface<Simulator>) -> impl std::future::Future<Output = Result<()>> {
    interface.call(Kind::Read, |_| { std::thread::sleep(Duration::from_millis(50)); Ok(()) })
}

#[tokio::test]
async fn set_and_get_from_multiple_tasks() {
    let (_, log, interface) = connected().await;
    let tasks: Vec<_> = (1..=8).map(|channel| {
        let interface = interface.clone();
        tokio::spawn(async move {
            for _ in 0..10 {
                interface.set_value(channel, "cmdval", &[1.0]).await?;
                interface.get_scalar::<f64>(channel, "position").await?;
            }
            Ok::<(), Error>(())
        })
    }).collect();
    for task in tasks { task.await.unwrap().unwrap(); }
    // No request was retried.
    assert_eq!(log.lock().unwrap().len(), 160);

    assert!(matches!(interface.get_scalar::<bool>(1, "position").await, Err(Error::TypeMismatch)));
    assert!(interface.set_value::<String>(1, "DriveMode", &[]).await.is_err());
}

/// The executor is not blocked while a servo does not reply.
#[tokio::test]
async fn caller_is_not_blocked() {
    let (_, _, interface) = connected().await;
    interface.set_timeout(Duration::from_millis(100));
    let mut ticks = 0;
    let request = interface.set_value(9, "cmdval", &[1.0]);
    tokio::pin!(request);
    let ret = loop {
        tokio::select! {
            ret = &mut request => break ret,
            _ = tokio::time::sleep(Duration::from_millis(5)) => ticks += 1,
        }
    };
    assert!(ret.unwrap_err().is_timeout());
    assert!(ticks > 20, "{ticks}");
}

#[tokio::test]
async fn stop_precedes_and_cancels_waiting_writes() {
    let (_, log, interface) = connected().await;

    let busy = occupy(&interface);
    let enable = tokio::spawn({ let x = interface.clone(); async move { x.drive_enable(1).await } });
    let any = tokio::spawn({ let x = interface.clone(); async move { x.run(|_| Ok(())).await } });
    let other = tokio::spawn({ let x = interface.clone(); async move { x.set_value(2, "cmdval", &[1.0]).await } });
    let read = tokio::spawn({ let x = interface.clone(); async move { x.get_value(1, "position").await } });
    tokio::time::sleep(Duration::from_millis(20)).await;
    interface.drive_disable(1).await.unwrap();

    busy.await.unwrap();
    assert!(matches!(enable.await.unwrap(), Err(Error::Canceled)));
    assert!(matches!(any.await.unwrap(), Err(Error::Canceled)));
    other.await.unwrap().unwrap();
    read.await.unwrap().unwrap();
    assert_eq!(*log.lock().unwrap(), ["1:drive", "1:cmdval", "1:cmdarray", "2:cmdval", "1:position?"]);

    // Requests after the stop are processed.
    interface.drive_enable(1).await.unwrap();
}

#[tokio::test]
async fn dropped_request_is_still_processed() {
    let (_, log, interface) = connected().await;
    let ret = tokio::time::timeout(Duration::from_millis(1), interface.drive_disable(1)).await;
    assert!(ret.is_err());
    interface.get_value(1, "position").await.unwrap();
    assert_eq!(*log.lock().unwrap(), ["1:drive", "1:cmdval", "1:cmdarray", "1:position?"]);
}

#[tokio::test]
async fn watch_latest_value() {
    let (_, log, interface) = connected().await;
    let mut a = interface.watch_value(1, "position", Duration::from_millis(10));
    let b = interface.watch_value(1, "position", Duration::from_secs(10));
    let dead = interface.watch_value(9, "position", Duration::from_millis(10));

    // Only the latest one is received even if a receiver is slow.
    tokio::time::sleep(Duration::from_millis(300)).await;
    a.changed().await.unwrap();
    let reading = a.borrow_and_update().clone();
    let count = log.lock().unwrap().iter().filter(|x| *x == "1:position?").count();
    assert!(reading.is_valid && count >= 5, "{reading:?} {count}");
    assert!(b.borrow().is_valid);
    assert_eq!(*dead.borrow(), Reading { value: None, is_valid: false });

    // Reading stops when nobody needs it.
    drop((a, b, dead));
    tokio::time::sleep(Duration::from_millis(50)).await;
    let count = log.lock().unwrap().len();
    tokio::time::sleep(Duration::from_millis(100)).await;
    assert_eq!(log.lock().unwrap().len(), count);
}

#[tokio::test]
async fn watch_is_not_prevented_by_successive_requests() {
    let (_, _, interface) = connected().await;
    let mut position = interface.watch_value(1, "position", Duration::from_millis(1));
    let task = tokio::spawn({
        let interface = interface.clone();
        async move { loop { let _ = tokio::join!(interface.set_value(1, "cmdval", &[1.0]), interface.set_value(1, "cmdval", &[2.0])); } }
    });
    for _ in 0..10 {
        tokio::time::timeout(Duration::from_secs(1), position.changed()).await.unwrap().unwrap();
        position.borrow_and_update();
    }
    task.abort();
}

#[tokio::test]
async fn detect_disconnection_and_reconnect() {
    let (simulator, _, interface) = connected().await;
    let mut connection = interface.connection();
    let mut position = interface.watch_value(1, "position", Duration::from_millis(5));
    position.wait_for(|x| x.is_valid).await.unwrap();

    simulator.unplug();
    connection.wait_for(|x| *x == ConnectionState::Disconnected).await.unwrap();
    // The last value is left, but it is not valid.
    let reading = position.wait_for(|x| !x.is_valid).await.unwrap().clone();
    assert!(reading.value.is_some());
    assert!(interface.drive_disable(1).await.unwrap_err().is_disconnected());
    assert!(interface.connect().await.unwrap_err().is_disconnected());

    simulator.replug();
    interface.connect().await.unwrap();
    assert_eq!(*interface.connection().borrow(), ConnectionState::Connected);
    position.wait_for(|x| x.is_valid).await.unwrap();
    // Settings are kept.
    assert_eq!(interface.run(|x| Ok((x.timeout, x.retry_count))).await.unwrap(), (Duration::from_millis(10), 3));
}

#[tokio::test]
async fn detect_disconnection_while_idle() {
    let (simulator, _, interface) = connected().await;
    simulator.unplug();
    let mut connection = interface.connection();
    tokio::time::timeout(Duration::from_secs(2), connection.wait_for(|x| *x == ConnectionState::Disconnected))
        .await.unwrap().unwrap();
}

#[tokio::test]
async fn survive_panic() {
    let (_, _, interface) = connected().await;
    assert!(interface.run(|_| -> Result<()> { panic!("intended") }).await.is_err());
    interface.connect().await.unwrap();
    interface.set_value(1, "cmdval", &[1.0]).await.unwrap();
}

#[tokio::test]
async fn thread_stops_after_processing_all_requests() {
    let (_, log, interface) = connected().await;
    let mut connection = interface.connection();
    let position = interface.watch_value(1, "position", Duration::from_secs(10));
    drop(interface.call(Kind::Write(Some(1)), |x| x.send_digitalservo_set_value(1, "cmdval", &[1.0])));
    drop(interface);

    let start = Instant::now();
    while connection.changed().await.is_ok() {}
    assert!(start.elapsed() < Duration::from_secs(1));
    assert!(log.lock().unwrap().contains(&"1:cmdval".to_string()));
    drop(position);
}
