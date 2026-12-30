use std::{sync::{Arc, Mutex}, time::{Duration, Instant}};

use cands_interface::simulator::Simulator;
use cands_presentation::cyphal::digitalservo::{dictionary::{Dict, DigitalServoPrimitiveData}, string::Str};

use crate::{CANInterface, CanFrame, CyphalMiddleware, CyphalRxAssembler, Error, TCAN455xTranceiver, RX_COMPLETE_FIFO_SIZE};

const CHANNEL: u8 = 1;
const PC: u8 = 127;

/// Create CAN frames which a child node sends to PC.
fn reply(node: &mut CyphalMiddleware<64>, service_id: u16, payload: &[u8]) -> Vec<CanFrame> {
    node.create_response_data(PC, service_id, payload, payload.len()).unwrap()
        .into_iter()
        .map(|x| CanFrame { id: x.xid, extended: true, data: x.payload[..x.payload_size].to_vec() })
        .collect()
}

/// A child node which stores the last set value, and returns it. The first `ignored` requests are lost.
fn servo(simulator: &Simulator, mut ignored: usize, result_code: u8) {
    let mut node = CyphalMiddleware::<64>::new(CHANNEL);
    let mut assembler = CyphalRxAssembler::new();
    let mut stored: Vec<u8> = vec![];

    simulator.set_responder(move |frame| {
        let packet = node.parse_frame(frame.id, &frame.data).unwrap();
        let Some(request) = assembler.push(&packet).unwrap() else { return vec![] };
        if ignored > 0 { ignored -= 1; return vec![]; }

        match request.props.port_id {
            0x81 => {
                stored = request.payload[..request.payload_size].to_vec();
                reply(&mut node, 0x87, &[result_code])
            },
            0x82 => {
                assert_eq!(Str::deserialize(&request.payload).unwrap().value, Dict::deserialize(&stored).unwrap().key);
                reply(&mut node, 0x81, &stored)
            },
            _ => vec![]
        }
    });
}

fn interface() -> (Simulator, CANInterface<Simulator>) {
    let simulator = Simulator::new();
    let mut interface = CANInterface::with_tranceiver(TCAN455xTranceiver::with_driver(simulator.clone())).unwrap();
    interface.set_timeout(Duration::from_millis(10));
    interface.set_retry_count(3);
    (simulator, interface)
}

fn f64s(x: &[f64]) -> Vec<DigitalServoPrimitiveData> {
    x.iter().map(|&x| x.into()).collect()
}

#[test]
fn set_and_get() {
    let (simulator, mut interface) = interface();
    servo(&simulator, 0, 0);

    // Single-frame and multi-frame transfers
    for len in [1, 4, 7, 15, 30] {
        let value: Vec<f64> = (0..len).map(|x| x as f64 * 1.5).collect();
        interface.send_digitalservo_set_value(CHANNEL, "cmdarray", &value).unwrap();
        assert_eq!(interface.get_vector_response(CHANNEL, "cmdarray").unwrap(), Some(f64s(&value)));
        assert_eq!(interface.get_scalar_response::<f64>(CHANNEL, "cmdarray").unwrap(), Some(0.0));
        assert!(matches!(interface.get_scalar_response::<bool>(CHANNEL, "cmdarray"), Err(Error::TypeMismatch)));
    }
}

#[tokio::test]
async fn async_set_and_get_in_spawned_task() {
    let (simulator, mut interface) = interface();
    servo(&simulator, 2, 0);

    // The futures must be Send.
    tokio::spawn(async move {
        interface.async_send_digitalservo_set_value(CHANNEL, "cmdval", &[2.0]).await?;
        let ret = interface.async_send_digitalservo_get_value(CHANNEL, "cmdval").await?;
        assert_eq!(ret[0].data.value, f64s(&[2.0]));
        Ok::<(), Error>(())
    }).await.unwrap().unwrap();
}

#[test]
fn retry_until_reply() {
    let (simulator, mut interface) = interface();
    servo(&simulator, 2, 0);
    interface.send_digitalservo_set_value(CHANNEL, "drive", &[true]).unwrap();
    assert_eq!(simulator.transmitted().len(), 3);
}

#[test]
fn timeout_and_rejection_are_distinguished() {
    let (simulator, mut interface) = interface();
    let err = interface.send_digitalservo_set_value(CHANNEL, "drive", &[true]).unwrap_err();
    assert!(err.is_timeout() && !err.is_disconnected());
    assert_eq!(simulator.transmitted().len(), 3);
    assert_eq!(interface.get_scalar_response::<bool>(CHANNEL, "drive").unwrap(), None);

    servo(&simulator, 0, 5);
    let err = interface.send_digitalservo_set_value(CHANNEL, "drive", &[true]).unwrap_err();
    assert!(matches!(err, Error::Rejected { channel: CHANNEL, code: 5, .. }));
}

#[tokio::test]
async fn disconnection_is_reported_immediately() {
    let (simulator, mut interface) = interface();
    interface.set_timeout(Duration::from_secs(10));

    // Unplugged while waiting for a reply
    let start = Instant::now();
    simulator.unplug_after(20);
    assert!(interface.send_digitalservo_get_value(CHANNEL, "drive").unwrap_err().is_disconnected());
    simulator.replug();
    simulator.unplug_after(20);
    assert!(interface.async_send_digitalservo_set_value(CHANNEL, "drive", &[true]).await.unwrap_err().is_disconnected());
    assert!(interface.get_scalar_response::<bool>(CHANNEL, "drive").unwrap_err().is_disconnected());
    assert!(interface.get_vector_response(CHANNEL, "drive").unwrap_err().is_disconnected());
    assert!(start.elapsed() < Duration::from_secs(2));
}

/// A late reply to the previous request must not be regarded as the reply to a new request.
#[test]
fn old_replies_are_discarded() {
    let (simulator, mut interface) = interface();
    let mut node = CyphalMiddleware::<64>::new(CHANNEL);

    for frame in reply(&mut node, 0x87, &[0]) { simulator.receive_from_bus(frame); }
    assert!(interface.send_digitalservo_set_value(CHANNEL, "drive", &[true]).unwrap_err().is_timeout());

    for frame in reply(&mut node, 0x81, &Dict::serialize("p2pstatus", &[0.0])) { simulator.receive_from_bus(frame); }
    assert!(interface.send_digitalservo_get_value(CHANNEL, "p2pstatus").unwrap_err().is_timeout());
}

/// Surplus results of a retried request must not be mistaken for the result of the next request.
#[test]
fn surplus_results_after_retry_are_discarded() {
    let (simulator, mut interface) = interface();
    interface.set_timeout(Duration::from_millis(30));

    // The first request is processed so slowly that it is retried: results return 40 ms after each of the requests.
    // After that, requests are lost.
    let handle = simulator.clone();
    let mut node = CyphalMiddleware::<64>::new(CHANNEL);
    let mut count = 0;
    simulator.set_responder(move |_| {
        count += 1;
        if count <= 2 {
            let (handle, frames) = (handle.clone(), reply(&mut node, 0x87, &[0]));
            std::thread::spawn(move || {
                std::thread::sleep(Duration::from_millis(40));
                for frame in frames { handle.receive_from_bus(frame); }
            });
        }
        vec![]
    });

    interface.send_digitalservo_set_value(CHANNEL, "savetoflash", &[true]).unwrap();
    assert_eq!(simulator.transmitted().len(), 2);
    assert!(interface.send_digitalservo_set_value(CHANNEL, "drive", &[true]).unwrap_err().is_timeout());
}

#[test]
fn stop_is_sent_immediately_after_retry() {
    let (simulator, mut interface) = interface();
    interface.set_timeout(Duration::from_millis(200));
    interface.set_retry_count(2);
    servo(&simulator, 1, 0);
    interface.send_digitalservo_set_value(CHANNEL, "cmdval", &[1.0]).unwrap();

    let count = simulator.transmitted().len();
    let handle = std::thread::spawn(move || interface.drive_disable(CHANNEL));
    std::thread::sleep(Duration::from_millis(50));
    let sent = simulator.transmitted()[count..].to_vec();
    assert_eq!(sent.len(), 1);
    assert_eq!(Dict::deserialize(&sent[0].data).unwrap().value, vec![DigitalServoPrimitiveData::Bool(false)]);
    handle.join().unwrap().unwrap();
}

#[test]
fn corrupted_data_does_not_disturb_others() {
    let (simulator, mut interface) = interface();
    let mut node = CyphalMiddleware::<64>::new(CHANNEL);
    let value: Vec<f64> = vec![1.0; 10];
    let payload = Dict::serialize("cmdarray", &value);

    let mut corrupted = reply(&mut node, 0x81, &payload);
    corrupted[0].data[20] ^= 1;
    let not_cyphal = [
        CanFrame { id: 0x123, extended: false, data: vec![0xE0] },
        CanFrame { id: 0x123, extended: true, data: vec![] },
    ];
    for frame in corrupted.into_iter().chain(not_cyphal).chain(reply(&mut node, 0x81, &payload)) {
        simulator.receive_from_bus(frame);
    }

    let mut received = vec![];
    while let Some(data) = interface.get_key_value(Some("cmdarray"), None).unwrap() { received.extend(data); }
    interface.load_frames().unwrap();
    received.extend(interface.get_key_value(Some("cmdarray"), None).unwrap().unwrap_or_default());
    assert_eq!(received.len(), 1);
    assert_eq!(received[0].data.value, f64s(&value));
    assert_eq!(interface.rx_error_count, 2);
}

#[test]
fn unread_transfers_do_not_exhaust_memory() {
    let (simulator, mut interface) = interface();
    let node = Arc::new(Mutex::new(CyphalMiddleware::<64>::new(CHANNEL)));
    for i in 0..RX_COMPLETE_FIFO_SIZE + 100 {
        for frame in reply(&mut node.lock().unwrap(), 0x100, &(i as u32).to_le_bytes()) { simulator.receive_from_bus(frame); }
        interface.load_frames().unwrap();
    }
    assert_eq!(interface.rx_complete_fifo.len(), RX_COMPLETE_FIFO_SIZE);
    assert_eq!(interface.rx_complete_fifo.last().unwrap().payload[..4], (RX_COMPLETE_FIFO_SIZE as u32 + 99).to_le_bytes());
}

#[test]
fn malformed_dictionary_is_ignored() {
    let (simulator, mut interface) = interface();
    let mut node = CyphalMiddleware::<64>::new(CHANNEL);
    for payload in [vec![200; 63], vec![1, b'k', 0x0c, 255], Dict::serialize("drive", &[true])] {
        for frame in reply(&mut node, 0x80, &payload) { simulator.receive_from_bus(frame); }
    }
    let received = interface.get_key_value(None, None).unwrap().unwrap();
    assert_eq!(received.len(), 1);
    assert_eq!(received[0].data.key, "drive");
}
