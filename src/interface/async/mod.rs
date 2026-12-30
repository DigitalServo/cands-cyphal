//! Asynchronous interface for applications which must not be blocked, e.g., GUI.
//!
//! A dedicated thread owns [`CANInterface`], and processes requests one by one:
//! the next request is never sent until the current one is replied or times out.

mod worker;

#[cfg(test)]
mod tests;

use std::{sync::mpsc, thread, time::Duration};

use cands_presentation::cyphal::digitalservo::dictionary::{DigitalServoPrimitiveData, IntoDigitalServoDataType};
use tokio::sync::{oneshot, watch};

use crate::{CANInterface, CyphalError, DefaultDriver, Error, Result, TCAN455xDriver};
use worker::{Command, Job, Kind, Worker};

#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum ConnectionState {
    Connected,
    Disconnected,
}

/// Latest value of a periodically read key
#[derive(Debug, Clone, PartialEq, Default)]
pub struct Reading {
    /// The last value which was successfully read. `None` if it has never been read.
    pub value: Option<Vec<DigitalServoPrimitiveData>>,
    /// Whether the last trial succeeded. If `false`, `value` is old.
    pub is_valid: bool,
}

/// Asynchronous interface.
///
/// Clones share the same thread. The thread stops after all clones are dropped and all requests are processed.
/// The drives are **not** disabled at that time.
///
/// A request is put in the queue when its future is polled first.
/// After that, it is processed even if the future is dropped.
///
/// None of the methods requires a tokio runtime, but all of the futures can be awaited in it.
pub struct AsyncCANInterface<D: TCAN455xDriver + 'static = DefaultDriver> {
    commands: mpsc::Sender<Command<D>>,
    connection: watch::Receiver<ConnectionState>,
}

impl<D: TCAN455xDriver + 'static> Clone for AsyncCANInterface<D> {
    fn clone(&self) -> Self {
        Self { commands: self.commands.clone(), connection: self.connection.clone() }
    }
}

#[cfg(any(feature="usb-ftdi", feature="raspberrypi", feature="raspberrypi_cm"))]
impl AsyncCANInterface {
    /// Start a thread. It is not connected to the device until [`Self::connect`] is called.
    #[allow(clippy::new_without_default)]
    pub fn new() -> Self {
        Self::with_opener(CANInterface::new)
    }
}

impl<D: TCAN455xDriver + 'static> AsyncCANInterface<D> {

    /// Start a thread with an arbitrary function to open a device. The function is called at each connection.
    pub fn with_opener(opener: impl FnMut() -> Result<CANInterface<D>> + Send + 'static) -> Self {
        let (commands, receiver) = mpsc::channel();
        let (state, connection) = watch::channel(ConnectionState::Disconnected);

        thread::Builder::new()
            .name("cands".into())
            .spawn(move || Worker::new(opener, receiver, state).run())
            .expect("failed to spawn a thread");

        Self { commands, connection }
    }

    /// Open the device. If it has already been connected, it does nothing.
    pub async fn connect(&self) -> Result<()> {
        let (reply, receiver) = oneshot::channel();
        self.send(Command::Connect(reply));
        receiver.await.unwrap_or(Err(Error::NotConnected))
    }

    /// Close the device. The drives are **not** disabled.
    pub async fn disconnect(&self) {
        let (reply, receiver) = oneshot::channel();
        self.send(Command::Disconnect(reply));
        let _ = receiver.await;
    }

    /// Connection state. Disconnection is detected within about 1 second even if no request is called.
    pub fn connection(&self) -> watch::Receiver<ConnectionState> {
        self.connection.clone()
    }

    /// See [`CANInterface::set_timeout`]. The setting is kept after reconnection.
    pub fn set_timeout(&self, timeout: Duration) {
        self.send(Command::SetTimeout(timeout));
    }

    /// See [`CANInterface::set_retry_count`]. The setting is kept after reconnection.
    pub fn set_retry_count(&self, retry_count: u32) {
        self.send(Command::SetRetryCount(retry_count));
    }

    /// See [`CANInterface::send_digitalservo_set_value`].
    pub async fn set_value<T>(&self, channel: u8, key: &str, value: &[T]) -> Result<()>
    where
        T: Clone + IntoDigitalServoDataType + Into<DigitalServoPrimitiveData> + Send + 'static
    {
        if value.is_empty() {
            return Err(Error::Transport(CyphalError::InvalidPayloadLength));
        }
        let (key, value) = (key.to_string(), value.to_vec());
        self.call(Kind::Write(Some(channel)), move |x| x.send_digitalservo_set_value(channel, &key, &value)).await
    }

    /// See [`CANInterface::send_digitalservo_get_value`]. It returns the latest value.
    pub async fn get_value(&self, channel: u8, key: &str) -> Result<Vec<DigitalServoPrimitiveData>> {
        let key: String = key.to_string();
        self.call(Kind::Read, move |x| {
            let mut data = x.send_digitalservo_get_value(channel, &key)?;
            Ok(data.pop().map(|x| x.data.value).unwrap_or_default())
        }).await
    }

    /// It returns the first element of [`Self::get_value`].
    pub async fn get_scalar<T: TryFrom<DigitalServoPrimitiveData>>(&self, channel: u8, key: &str) -> Result<T> {
        self.get_value(channel, key).await?
            .into_iter()
            .next()
            .and_then(|x| T::try_from(x).ok())
            .ok_or(Error::TypeMismatch)
    }

    /// See [`CANInterface::drive_enable`].
    pub async fn drive_enable(&self, channel: u8) -> Result<()> {
        self.call(Kind::Write(Some(channel)), move |x| x.drive_enable(channel)).await
    }

    /// See [`CANInterface::drive_disable`].
    ///
    /// It is processed prior to all of the waiting requests.
    /// Waiting requests which may write to the same channel are canceled, so that they do not enable the drive again.
    ///
    /// **This is not an emergency stop.** It waits for the request being processed, and fails if the device is disconnected.
    pub async fn drive_disable(&self, channel: u8) -> Result<()> {
        self.call(Kind::Stop(channel), move |x| x.drive_disable(channel)).await
    }

    /// Run any process on the thread. Other requests wait until it finishes.
    ///
    /// It is regarded as writing to all channels, i.e., canceled by [`Self::drive_disable`] if it is waiting.
    pub async fn run<T: Send + 'static>(
        &self,
        f: impl FnOnce(&mut CANInterface<D>) -> Result<T> + Send + 'static
    ) -> Result<T> {
        self.call(Kind::Write(None), f).await
    }

    /// Read a value periodically, and keep only the latest one.
    ///
    /// Reading stops when all of the receivers are dropped, and continues after reconnection.
    /// If the same key is already being read, its value is shared, and the shorter interval is applied.
    ///
    /// Actual intervals may be longer, because requests are processed one by one.
    /// Each reading is not retried; `Reading::is_valid` becomes `false` instead.
    pub fn watch_value(&self, channel: u8, key: &str, interval: Duration) -> watch::Receiver<Reading> {
        let (sender, receiver) = watch::channel(Reading::default());
        self.send(Command::Watch { channel, key: key.to_string(), interval, sender });
        receiver
    }

    /// The request is put in the queue when this function is called.
    fn call<T: Send + 'static>(
        &self,
        kind: Kind,
        f: impl FnOnce(&mut CANInterface<D>) -> Result<T> + Send + 'static
    ) -> impl std::future::Future<Output = Result<T>> + Send + 'static {
        let (reply, receiver) = oneshot::channel();

        let job: Job<D> = Box::new(move |interface| {
            let ret: Result<T> = interface.and_then(f);
            let is_disconnected: bool = matches!(&ret, Err(e) if e.is_disconnected());
            let _ = reply.send(ret);
            is_disconnected
        });
        self.send(Command::Run(kind, job));

        async move { receiver.await.unwrap_or(Err(Error::NotConnected)) }
    }

    /// If the thread has stopped, `command` is dropped, and its caller receives an error via the closed channel.
    fn send(&self, command: Command<D>) {
        let _ = self.commands.send(command);
    }
}
