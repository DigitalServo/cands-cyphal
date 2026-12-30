use cands_presentation::cyphal::digitalservo::dictionary::Dict;
use cands_transport::cyphal::{CyphalRxData, CyphalRxFrame};

use crate::{CANInterface, Result, TCAN455xDriver};

const RESULT_PORT_ID: u16 = 0x87;
const ERROR_PORT_ID: u16 = 0x17C0;
const KEY_VALUE_PORT_ID: [u16; 3] = [0x80, 0x81, 0x488];

fn non_empty<T>(x: Vec<T>) -> Option<Vec<T>> {
    if x.is_empty() { None } else { Some(x) }
}

fn is_sent_from(transfer: &CyphalRxFrame, source_node_id: Option<u8>) -> bool {
    source_node_id.is_none_or(|x| x == transfer.props.source_node_id)
}

impl<D: TCAN455xDriver> CANInterface<D> {

    pub fn clear_rx_complete_fifo(&mut self) {
        self.rx_complete_fifo.clear();
    }

    pub fn clear_rx_incomplete_fifo(&mut self) {
        self.rx_assembler.clear();
    }

    /// The latest result in transfers which have already been loaded. It returns 0xFF if there is no result.
    pub fn get_digitalservo_general_status(&mut self) -> u8 {
        self.take_first_byte(RESULT_PORT_ID, None).last().map_or(0xFF, |x| x.data)
    }

    pub fn get_key_value(&mut self, key: Option<&str>, source_node_id: Option<u8>) -> Result<Option<Vec<CyphalRxData<Dict>>>> {
        self.load_frames()?;

        Ok(non_empty(self.take_transfers(|transfer| {
            if !KEY_VALUE_PORT_ID.contains(&transfer.props.port_id) || !is_sent_from(transfer, source_node_id) {
                return None;
            }
            let data: Dict = Dict::deserialize(&transfer.payload).ok()?;
            key.is_none_or(|x| x == data.key).then_some(CyphalRxData { data, props: transfer.props })
        })))
    }

    pub fn get_result(&mut self, source_node_id: Option<u8>) -> Result<Option<Vec<CyphalRxData<u8>>>> {
        self.load_frames()?;
        Ok(non_empty(self.take_first_byte(RESULT_PORT_ID, source_node_id)))
    }

    pub fn get_error(&mut self, source_node_id: Option<u8>) -> Result<Option<Vec<CyphalRxData<u8>>>> {
        self.load_frames()?;
        Ok(non_empty(self.take_first_byte(ERROR_PORT_ID, source_node_id)))
    }

    fn take_first_byte(&mut self, port_id: u16, source_node_id: Option<u8>) -> Vec<CyphalRxData<u8>> {
        self.take_transfers(|transfer| {
            if transfer.props.port_id != port_id || !is_sent_from(transfer, source_node_id) {
                return None;
            }
            transfer.payload.first().map(|&data| CyphalRxData { data, props: transfer.props })
        })
    }
}
