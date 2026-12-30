use cands_transport::cyphal::CyphalRxData;

use cands_presentation::cyphal::digitalservo::dictionary::{Dict, DigitalServoPrimitiveData, IntoDigitalServoDataType};

use crate::{CANInterface, Result, TCAN455xDriver};

mod shorthand;

impl<D: TCAN455xDriver> CANInterface<D> {

    pub fn send_digitalservo_message<T: Clone + IntoDigitalServoDataType + Into<DigitalServoPrimitiveData>>(&mut self, key: &str, value: &[T]) -> Result<()> {
        const SUBJECT_ID: u16 = 0x488;
        let payload:Vec<u8> = Dict::serialize(key, value);
        self.send_message(SUBJECT_ID, &payload)
    }

    pub fn send_digitalservo_response<T: Clone + IntoDigitalServoDataType + Into<DigitalServoPrimitiveData>>(&mut self, channel: u8, key: &str, value: &[T]) -> Result<()> {
        const SERVICE_ID: u16 = 0x81;
        let payload:Vec<u8> = Dict::serialize(key, &value);
        self.send_response(SERVICE_ID, channel, &payload)
    }

    pub fn send_digitalservo_request(&mut self, channel: u8, key: &str) -> Result<()> {
        const SERVICE_ID: u16 = 0x80;
        let payload:Vec<u8> = Dict::serialize(key, &[0.0]);
        self.send_request(SERVICE_ID, channel, &payload)
    }

    pub fn get_key_value(&mut self) -> Result<Option<Vec<CyphalRxData<Dict>>>> {
        const TARGET_PORT_ID: [u16; 3] = [0x80, 0x81, 0x488];

        self.load_frames()?;

        // Data which cannot be deserialized is discarded.
        let data: Vec<CyphalRxData<Dict>> = self
            .take_transfers(|transfer| {
                TARGET_PORT_ID.contains(&transfer.props.port_id).then(|| {
                    Dict::deserialize(&transfer.payload).ok().map(|data| CyphalRxData { data, props: transfer.props })
                })
            })
            .into_iter()
            .flatten()
            .collect();

        Ok(if data.is_empty() { None } else { Some(data) })
    }

}
