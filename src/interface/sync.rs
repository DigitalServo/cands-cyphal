use cands_interface::{DefaultDriver, SIDConfig, TCAN455xDriver, TCAN455xTranceiver, XIDConfig};
use cands_transport::cyphal::{CyphalMiddleware, CyphalRxAssembler, CyphalRxFrame, CyphalTxPacket};

#[cfg(any(feature="raspberrypi", feature="raspberrypi_cm"))]
use cands_interface::GPIO_INPUT_PIN_NUM;

use crate::Result;

const MTU_CAN_FD: usize = 64;

const NODE_ID: u8 = 127;

const SIDF: [SIDConfig; 2] = [
    SIDConfig { sft: 3, sfec: 0, sidf1: 0x123, sidf2: 0x456 },
    SIDConfig { sft: 3, sfec: 5, sidf1: 0x123, sidf2: 0x456 },
];

const XIDF: [XIDConfig; 1] = [
    XIDConfig { eft: 0, efec: 0, eidf1: 0x55555, eidf2: 0x77777 },
];

/// Maximum number of received transfers kept in `CANInterface::rx_complete_fifo`.
/// The oldest ones are discarded, so that transfers nobody reads do not exhaust memory.
pub const RX_COMPLETE_FIFO_SIZE: usize = 1024;

#[cfg(feature="drvcan_v2")]
pub(super) const DEFAULT_TIMEOUT: std::time::Duration = std::time::Duration::from_millis(50);
#[cfg(feature="drvcan_v2")]
pub(super) const DEFAULT_RETRY_COUNT: u32 = 20;


pub struct CANInterface<D: TCAN455xDriver = DefaultDriver> {
    pub middleware: CyphalMiddleware<MTU_CAN_FD>,
    pub driver: TCAN455xTranceiver<D>,
    pub rx_complete_fifo: Vec<CyphalRxFrame>,
    /// Number of received frames or transfers discarded because of corruption
    pub rx_error_count: u64,
    pub(crate) rx_assembler: CyphalRxAssembler,
    #[cfg(feature="drvcan_v2")]
    pub timeout: std::time::Duration,
    #[cfg(feature="drvcan_v2")]
    pub retry_count: u32,
    #[cfg(feature="drvcan_v2")]
    pub(crate) expected_results: std::collections::BTreeMap<u8, crate::digitalservo::v2::ExpectedResults>,
}

#[cfg(any(feature="usb-ftdi", feature="raspberrypi", feature="raspberrypi_cm"))]
impl CANInterface {
    pub fn new() -> Result<Self> {
        Self::with_tranceiver(TCAN455xTranceiver::new()?)
    }
}

#[cfg(any(feature="raspberrypi", feature="raspberrypi_cm"))]
impl CANInterface {
    pub fn gpi_read(&mut self, channel: usize) -> bool {
        self.driver.gpi_read(channel)
    }

    pub fn gpi_read_all(&mut self) -> [bool; GPIO_INPUT_PIN_NUM] {
        self.driver.gpi_read_all()
    }
}

impl<D: TCAN455xDriver> CANInterface<D> {

    /// Instantiate with an arbitrary tranceiver, and initialize it.
    pub fn with_tranceiver(driver: TCAN455xTranceiver<D>) -> Result<Self> {
        let mut interface: Self = Self {
            middleware: CyphalMiddleware::new(NODE_ID),
            driver,
            rx_complete_fifo: vec![],
            rx_error_count: 0,
            rx_assembler: CyphalRxAssembler::new(),
            #[cfg(feature="drvcan_v2")]
            timeout: DEFAULT_TIMEOUT,
            #[cfg(feature="drvcan_v2")]
            retry_count: DEFAULT_RETRY_COUNT,
            #[cfg(feature="drvcan_v2")]
            expected_results: Default::default(),
        };
        interface.init()?;

        Ok(interface)
    }

    pub fn init(&mut self) -> Result<()> {

        self.driver.setup(&SIDF, &XIDF)?;
        self.reset_rx_fifo();

        // Message: dummy transfer_id to make intentional missmatch of current_transfer_id in slaves and that in this system.
        let now: u128 = std::time::SystemTime::now()
            .duration_since(std::time::UNIX_EPOCH)
            .map_or(0, |x| x.as_millis());
        self.middleware.transfer_id = (now % 32) as u8;

        Ok(())
    }

    pub fn reset_rx_fifo(&mut self) {
        self.rx_complete_fifo.clear();
        self.rx_assembler.clear();
        #[cfg(feature="drvcan_v2")]
        self.expected_results.clear();
    }

    pub fn send_message(&mut self, subject_id: u16, payload: &[u8]) -> Result<()> {
        let packets = self.middleware.create_message_data(subject_id, payload, payload.len())?;
        self.transmit(&packets)
    }

    pub fn send_response(&mut self, service_id: u16, channel: u8, payload: &[u8]) -> Result<()> {
        let packets = self.middleware.create_response_data(channel, service_id, payload, payload.len())?;
        self.transmit(&packets)
    }

    pub fn send_request(&mut self, service_id: u16, channel: u8, payload: &[u8]) -> Result<()> {
        let packets = self.middleware.create_request_data(channel, service_id, payload, payload.len())?;
        self.transmit(&packets)
    }

    fn transmit(&mut self, packets: &[CyphalTxPacket<MTU_CAN_FD>]) -> Result<()> {
        for packet in packets {
            self.driver.transmit(packet.xid, &packet.payload[..packet.payload_size])?;
        }
        Ok(())
    }

    /// Load received frames from a device, and put completed transfers on `rx_complete_fifo`.
    ///
    /// It returns an error only when communication with the device failed.
    /// Corrupted data is discarded and counted by `rx_error_count`.
    pub fn load_frames(&mut self) -> Result<()> {

        // Cyphal uses only extended IDs.
        for frame in self.driver.receive()?.iter().filter(|x| x.extended) {
            let transfer = self.middleware
                .parse_frame(frame.id, &frame.data)
                .and_then(|packet| self.rx_assembler.push(&packet));

            match transfer {
                Ok(Some(transfer)) => self.rx_complete_fifo.push(transfer),
                Ok(None) => {},
                Err(_) => self.rx_error_count += 1,
            }
        }

        let excess: usize = self.rx_complete_fifo.len().saturating_sub(RX_COMPLETE_FIFO_SIZE);
        self.rx_complete_fifo.drain(..excess);

        Ok(())
    }

    /// Take transfers for which `f` returns `Some` out of `rx_complete_fifo`. The others are left.
    #[cfg(any(feature="drvcan_v1", feature="drvcan_v2"))]
    pub(crate) fn take_transfers<T>(&mut self, mut f: impl FnMut(&CyphalRxFrame) -> Option<T>) -> Vec<T> {
        let mut taken: Vec<T> = vec![];
        self.rx_complete_fifo.retain(|transfer| match f(transfer) {
            Some(x) => { taken.push(x); false },
            None => true,
        });
        taken
    }
}

#[cfg(feature="drvcan_v2")]
impl<D: TCAN455xDriver> CANInterface<D> {
    pub fn set_timeout(&mut self, timeout: std::time::Duration) {
        self.timeout = timeout;
    }

    pub fn set_retry_count(&mut self, retry_count: u32) {
        self.retry_count = retry_count;
    }

    pub fn reset_settings(&mut self) {
        self.timeout = DEFAULT_TIMEOUT;
        self.retry_count = DEFAULT_RETRY_COUNT;
    }
}
