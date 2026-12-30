use std::fmt;

use cands_interface::Error as InterfaceError;
use cands_transport::cyphal::CyphalError;

pub type Result<T> = std::result::Result<T, Error>;

/// Error of [`crate::CANInterface`]
///
/// Corrupted data on the bus is not an error: it is discarded and counted (see `CANInterface::rx_error_count`).
#[derive(Debug)]
#[non_exhaustive]
pub enum Error {
    /// Error of the IO layer. Retrying is meaningless, and it is returned immediately.
    Interface(InterfaceError),
    /// Data to be sent cannot be converted into Cyphal frames.
    Transport(CyphalError),
    /// A child node did not reply within the specified number of times.
    Timeout { channel: u8, key: String },
    /// A child node replied, but its result code was not zero within the specified number of times.
    Rejected { channel: u8, key: String, code: u8 },
    /// Received data cannot be converted into the requested type.
    TypeMismatch,
    /// `AsyncCANInterface` is not connected to the interface device.
    NotConnected,
    /// The request was canceled before it was sent, because the drive was disabled.
    Canceled,
}

impl Error {
    /// Whether the interface device is unavailable (e.g., the USB cable was unplugged).
    /// `CANInterface` should be instantiated again in this case.
    pub fn is_disconnected(&self) -> bool {
        match self {
            Self::Interface(e) => e.is_disconnected(),
            Self::NotConnected => true,
            _ => false,
        }
    }

    /// Whether a child node did not reply.
    pub fn is_timeout(&self) -> bool {
        matches!(self, Self::Timeout { .. })
    }
}

impl fmt::Display for Error {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        match self {
            Self::Interface(e) => e.fmt(f),
            Self::Transport(e) => e.fmt(f),
            Self::Timeout { channel, key } => write!(f, "no reply from channel {channel} (key: {key:?})"),
            Self::Rejected { channel, key, code } => write!(f, "channel {channel} replied result code {code:#04x} (key: {key:?})"),
            Self::TypeMismatch => write!(f, "type mismatch"),
            Self::NotConnected => write!(f, "not connected to the interface device"),
            Self::Canceled => write!(f, "canceled because the drive was disabled"),
        }
    }
}

impl std::error::Error for Error {
    fn source(&self) -> Option<&(dyn std::error::Error + 'static)> {
        match self {
            Self::Interface(e) => Some(e),
            Self::Transport(e) => Some(e),
            _ => None,
        }
    }
}

impl From<InterfaceError> for Error {
    fn from(err: InterfaceError) -> Self { Self::Interface(err) }
}

impl From<CyphalError> for Error {
    fn from(err: CyphalError) -> Self { Self::Transport(err) }
}
