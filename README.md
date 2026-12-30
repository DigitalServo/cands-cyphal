# DigitalServo USB CAN Interface
This is a packaged library for a usb device which has a serial converter FT232H and CAN FD controller TCAN4550, which use Cyphal communication.

## Asynchronous interface
Enable the feature `async` to use `AsyncCANInterface`.
A dedicated thread owns `CANInterface` and processes requests one by one, so that a caller is never blocked.

```toml
cands_cyphal = { version = "0.2.0", features = ["usb-ftdi", "async"] }
```

- `drive_disable` is processed prior to waiting requests, and cancels waiting writes to the same channel.
  **It is not an emergency stop**: it waits for the request being processed, and does not work while USB is disconnected.
- `watch_value` reads a value periodically, and keeps only the latest one.
- Dropping the interface or closing an application does not disable the drives.

### Example: Tauri
```rust
use std::time::Duration;
use cands_cyphal::{serde::digitalservo::dictionary::DigitalServoPrimitiveData, AsyncCANInterface, ConnectionState};
use tauri::{ipc::Channel, AppHandle, Emitter, Manager, State};

type Can<'a> = State<'a, AsyncCANInterface>;

#[derive(Clone, serde::Serialize)]
struct Reading { value: Option<Vec<DigitalServoPrimitiveData>>, is_valid: bool }

#[tauri::command]
async fn connect(can: Can<'_>) -> Result<(), String> {
    can.connect().await.map_err(|e| e.to_string())
}

#[tauri::command]
async fn set_velocity(can: Can<'_>, channel: u8, value: f64) -> Result<(), String> {
    can.set_value(channel, "cmdval", &[value]).await.map_err(|e| e.to_string())
}

#[tauri::command]
async fn stop(can: Can<'_>, channel: u8) -> Result<(), String> {
    can.drive_disable(channel).await.map_err(|e| e.to_string())
}

/// Send the latest value to the frontend whenever it changes.
#[tauri::command]
async fn watch(can: Can<'_>, channel: u8, key: String, on_change: Channel<Reading>) -> Result<(), String> {
    let mut receiver = can.watch_value(channel, &key, Duration::from_millis(100));
    tauri::async_runtime::spawn(async move {
        while receiver.changed().await.is_ok() {
            let latest = receiver.borrow_and_update().clone();
            if on_change.send(Reading { value: latest.value, is_valid: latest.is_valid }).is_err() { break; }
        }
    });
    Ok(())
}

/// Emit an event when the device is connected or disconnected.
fn notify_connection(app: AppHandle) {
    let mut connection = app.state::<AsyncCANInterface>().connection();
    tauri::async_runtime::spawn(async move {
        while connection.changed().await.is_ok() {
            let is_connected = *connection.borrow_and_update() == ConnectionState::Connected;
            let _ = app.emit("can-connection", is_connected);
        }
    });
}

pub fn run() {
    let can = AsyncCANInterface::new();
    can.set_timeout(Duration::from_millis(150));

    tauri::Builder::default()
        .manage(can)
        .invoke_handler(tauri::generate_handler![connect, set_velocity, stop, watch])
        .setup(|app| { notify_connection(app.handle().clone()); Ok(()) })
        .run(tauri::generate_context!())
        .expect("error while running tauri application");
}
```

## Test
`cargo test --features async` uses a simulator, and requires no hardware.

`tests/hardware` uses an actual servo (channel 1) connected via USB. **Most of these tests rotate the motor.**
They are ignored unless they are explicitly requested:

```sh
cargo test --features usb-ftdi,async --test hardware -- --ignored --test-threads=1 --nocapture
# Only read values without driving
cargo test --features usb-ftdi,async --test hardware -- --ignored --test-threads=1 --nocapture check_
```

The drive is disabled when a test finishes or fails, but not when it is killed (e.g., Ctrl-C) or USB is disconnected.
