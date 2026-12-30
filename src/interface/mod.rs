mod sync;
pub use sync::{CANInterface, RX_COMPLETE_FIFO_SIZE};

// "async" is a reserved word.
#[cfg(feature="async")]
mod r#async;
#[cfg(feature="async")]
pub use r#async::{AsyncCANInterface, ConnectionState, Reading};
