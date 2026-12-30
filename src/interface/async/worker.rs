use std::{
    collections::VecDeque,
    panic::{catch_unwind, AssertUnwindSafe},
    sync::mpsc::{Receiver, RecvTimeoutError, TryRecvError},
    time::{Duration, Instant},
};

use tokio::sync::{oneshot, watch};

use super::{ConnectionState, Reading};
use crate::interface::sync::{DEFAULT_RETRY_COUNT, DEFAULT_TIMEOUT};
use crate::{CANInterface, Error, Result, TCAN455xDriver};

/// Interval to check the connection while there is nothing to do
const HEARTBEAT_INTERVAL: Duration = Duration::from_millis(500);

/// Process to be run on the thread. It returns whether the device was disconnected.
/// When it cannot be run, an error is given to be sent to its caller.
pub(super) type Job<D> = Box<dyn FnOnce(Result<&mut CANInterface<D>>) -> bool + Send>;

#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub(super) enum Kind {
    Read,
    /// It may write to a channel. `None` means any channel.
    Write(Option<u8>),
    /// Disable the drive of a channel.
    Stop(u8),
}

pub(super) enum Command<D: TCAN455xDriver> {
    Connect(oneshot::Sender<Result<()>>),
    Disconnect(oneshot::Sender<()>),
    SetTimeout(Duration),
    SetRetryCount(u32),
    Run(Kind, Job<D>),
    Watch { channel: u8, key: String, interval: Duration, sender: watch::Sender<Reading> },
}

struct Watch {
    channel: u8,
    key: String,
    interval: Duration,
    next: Instant,
    /// One sender per call of `watch_value`
    senders: Vec<watch::Sender<Reading>>,
    latest: Reading,
}

pub(super) struct Worker<D: TCAN455xDriver, F> {
    opener: F,
    commands: Receiver<Command<D>>,
    state: watch::Sender<ConnectionState>,
    interface: Option<CANInterface<D>>,
    timeout: Duration,
    retry_count: u32,
    stops: VecDeque<Job<D>>,
    jobs: VecDeque<(Kind, Job<D>)>,
    watches: Vec<Watch>,
    /// All handles have been dropped.
    is_closed: bool,
}

impl<D: TCAN455xDriver, F: FnMut() -> Result<CANInterface<D>>> Worker<D, F> {

    pub fn new(opener: F, commands: Receiver<Command<D>>, state: watch::Sender<ConnectionState>) -> Self {
        Self {
            opener,
            commands,
            state,
            interface: None,
            timeout: DEFAULT_TIMEOUT,
            retry_count: DEFAULT_RETRY_COUNT,
            stops: VecDeque::new(),
            jobs: VecDeque::new(),
            watches: vec![],
            is_closed: false,
        }
    }

    pub fn run(mut self) {
        loop {
            self.accept_commands();

            // Commands are accepted after each process, so that a stop waits for one process at most.
            if let Some(job) = self.stops.pop_front() {
                self.run_job(job);
                continue;
            }
            if let Some((_, job)) = self.jobs.pop_front() {
                self.run_job(job);
                self.accept_commands();
                if !self.stops.is_empty() { continue; }
            } else if self.is_closed {
                return;
            }
            // Watches are processed alternately with jobs, so that successive jobs do not prevent them.
            self.read_watched_value();
        }
    }

    /// Accept all commands which have already been sent. If there is nothing to do, wait for a command.
    fn accept_commands(&mut self) {
        loop {
            match self.commands.try_recv() {
                Ok(command) => self.accept(command),
                Err(TryRecvError::Disconnected) => { self.is_closed = true; return },
                Err(TryRecvError::Empty) => break,
            }
        }
        if !self.stops.is_empty() || !self.jobs.is_empty() {
            return;
        }

        self.watches.retain_mut(|x| {
            x.senders.retain(|sender| !sender.is_closed());
            !x.senders.is_empty()
        });

        let received = if self.interface.is_none() {
            self.commands.recv().map_err(|_| RecvTimeoutError::Disconnected)
        } else {
            let wait: Duration = self.watches.iter()
                .map(|x| x.next.saturating_duration_since(Instant::now()))
                .fold(HEARTBEAT_INTERVAL, Duration::min);
            if wait.is_zero() { return; }
            self.commands.recv_timeout(wait)
        };

        match received {
            Ok(command) => self.accept(command),
            Err(RecvTimeoutError::Disconnected) => self.is_closed = true,
            Err(RecvTimeoutError::Timeout) => self.run_job(Box::new(|interface| {
                matches!(interface.and_then(|x| x.load_frames()), Err(e) if e.is_disconnected())
            })),
        }
    }

    fn accept(&mut self, command: Command<D>) {
        match command {
            Command::Connect(reply) => { let _ = reply.send(self.connect()); },
            Command::Disconnect(reply) => {
                self.disconnect();
                let _ = reply.send(());
            },
            Command::SetTimeout(timeout) => {
                self.timeout = timeout;
                self.apply_settings();
            },
            Command::SetRetryCount(retry_count) => {
                self.retry_count = retry_count;
                self.apply_settings();
            },
            Command::Run(Kind::Stop(channel), job) => {
                // A write called before the stop must not be processed after it.
                let (canceled, jobs): (VecDeque<_>, VecDeque<_>) = std::mem::take(&mut self.jobs)
                    .into_iter()
                    .partition(|(kind, _)| matches!(kind, Kind::Write(x) if x.is_none_or(|x| x == channel)));
                self.jobs = jobs;
                for (_, job) in canceled { job(Err(Error::Canceled)); }
                self.stops.push_back(job);
            },
            Command::Run(kind, job) => self.jobs.push_back((kind, job)),
            Command::Watch { channel, key, interval, sender } => {
                match self.watches.iter_mut().find(|x| x.channel == channel && x.key == key) {
                    Some(watch) => {
                        sender.send_replace(watch.latest.clone());
                        watch.senders.push(sender);
                        watch.interval = watch.interval.min(interval);
                        watch.next = watch.next.min(Instant::now() + interval);
                    },
                    None => self.watches.push(Watch {
                        channel, key, interval,
                        next: Instant::now(),
                        senders: vec![sender],
                        latest: Reading::default(),
                    }),
                }
            },
        }
    }

    fn connect(&mut self) -> Result<()> {
        if self.interface.is_none() {
            let interface = catch_unwind(AssertUnwindSafe(&mut self.opener)).unwrap_or(Err(Error::NotConnected))?;
            self.interface = Some(interface);
            self.apply_settings();
            self.state.send_replace(ConnectionState::Connected);
        }
        Ok(())
    }

    fn disconnect(&mut self) {
        if self.interface.take().is_none() { return; }

        self.state.send_replace(ConnectionState::Disconnected);
        for watch in &mut self.watches { watch.update(None); }
    }

    fn apply_settings(&mut self) {
        if let Some(interface) = &mut self.interface {
            interface.set_timeout(self.timeout);
            interface.set_retry_count(self.retry_count);
        }
    }

    fn run_job(&mut self, job: Job<D>) {
        let interface: Result<&mut CANInterface<D>> = self.interface.as_mut().ok_or(Error::NotConnected);

        // The state of the interface is unknown after a panic, so that it is opened again.
        if catch_unwind(AssertUnwindSafe(|| job(interface))).unwrap_or(true) {
            self.disconnect();
        }
        // `run` may have changed the settings.
        self.apply_settings();
    }

    /// Read the most delayed one.
    fn read_watched_value(&mut self) {
        let Some(interface) = &mut self.interface else { return };
        let now: Instant = Instant::now();
        let Some(watch) = self.watches.iter_mut().filter(|x| x.next <= now).min_by_key(|x| x.next) else { return };

        interface.set_retry_count(1);
        let ret = interface.send_digitalservo_get_value(watch.channel, &watch.key);
        interface.set_retry_count(self.retry_count);

        let is_disconnected: bool = matches!(&ret, Err(e) if e.is_disconnected());
        watch.update(ret.ok().and_then(|mut x| x.pop()).map(|x| x.data.value));
        watch.next = Instant::now() + watch.interval;

        if is_disconnected { self.disconnect(); }
    }
}

impl Watch {
    /// Receivers are notified only when something changes.
    fn update(&mut self, value: Option<Vec<cands_presentation::cyphal::digitalservo::dictionary::DigitalServoPrimitiveData>>) {
        let latest: Reading = match value {
            Some(value) => Reading { value: Some(value), is_valid: true },
            None => Reading { value: self.latest.value.take(), is_valid: false },
        };
        for sender in &self.senders {
            sender.send_if_modified(|x| {
                let is_modified: bool = *x != latest;
                if is_modified { *x = latest.clone(); }
                is_modified
            });
        }
        self.latest = latest;
    }
}
