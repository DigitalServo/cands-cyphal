#[cfg(all(feature="drvcan_v1", feature="drvcan_v2"))]
compile_error!("Features \"drvcan_v1\" and \"drvcan_v2\" are mutually exclusive.");

pub use cands_interface::{CanFrame, DefaultDriver, Error as InterfaceError, SIDConfig, TCAN455xDriver, TCAN455xTranceiver, XIDConfig};
pub use cands_transport::cyphal::{CyphalError, CyphalMiddleware, CyphalRxAssembler, CyphalRxData, CyphalRxFrame, CyphalRxPacketType, CRC_SIZE_BYTES};
pub use cands_presentation::cyphal as serde;

mod error;
pub use error::{Error, Result};

mod interface;
pub use interface::{CANInterface, RX_COMPLETE_FIFO_SIZE};
#[cfg(feature="async")]
pub use interface::{AsyncCANInterface, ConnectionState, Reading};

mod special_instructions;
pub use special_instructions::digitalservo;
