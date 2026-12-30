use std::{thread, time};

use cands_presentation::cyphal::digitalservo::dictionary::DigitalServoPrimitiveData;

use crate::{CANInterface, Error, Result, TCAN455xDriver};

impl<D: TCAN455xDriver> CANInterface<D> {
    pub fn drive_enable(&mut self, channel: u8) -> Result<()> {

        self.send_digitalservo_set_value(channel, "cmdval", &[0.0])?;
        thread::sleep(time::Duration::from_millis(50));

        self.send_digitalservo_set_value(channel, "cmdarray", &[0.0, 0.0, 0.0, 0.0])?;
        thread::sleep(time::Duration::from_millis(50));

        self.send_digitalservo_set_value(channel, "drive", &[true])?;
        thread::sleep(time::Duration::from_millis(50));

        Ok(())
    }

    pub fn drive_disable(&mut self, channel: u8) -> Result<()> {

        // Stopping must not be delayed by surplus results of the previous request.
        self.set_value_in_advance(channel, "drive", &[false])?;

        self.send_digitalservo_set_value(channel, "drive", &[false])?;
        thread::sleep(time::Duration::from_millis(100));

        self.send_digitalservo_set_value(channel, "cmdval", &[0.0])?;
        thread::sleep(time::Duration::from_millis(50));

        self.send_digitalservo_set_value(channel, "cmdarray", &[0.0, 0.0, 0.0, 0.0])?;
        thread::sleep(time::Duration::from_millis(50));

        Ok(())
    }


    pub fn drive_enable_all(&mut self) -> Result<()> {

        self.send_digitalservo_message("cmdval", &[0.0])?;
        thread::sleep(time::Duration::from_millis(50));

        self.send_digitalservo_message("cmdarray", &[0.0, 0.0, 0.0, 0.0])?;
        thread::sleep(time::Duration::from_millis(50));

        self.send_digitalservo_message("drive", &[true])?;
        thread::sleep(time::Duration::from_millis(50));

        Ok(())
    }

    pub fn drive_disable_all(&mut self) -> Result<()> {

        self.send_digitalservo_message("drive", &[false])?;
        thread::sleep(time::Duration::from_millis(50));

        self.send_digitalservo_message("cmdval", &[0.0])?;
        thread::sleep(time::Duration::from_millis(50));

        self.send_digitalservo_message("cmdarray", &[0.0, 0.0, 0.0, 0.0])?;
        thread::sleep(time::Duration::from_millis(50));

        Ok(())
    }

    pub fn send_cmdval(&mut self, channel: u8, value: f64) -> Result<()> {
        self.send_digitalservo_set_value(channel, "cmdval", &[value])
    }

    pub fn send_cmdarray(&mut self, channel: u8, value: &[f64]) -> Result<()> {
        self.send_digitalservo_set_value(channel, "cmdarray", value)
    }


    /// It returns `None` when a child node did not reply.
    pub fn get_vector_response(&mut self, channel: u8, key: &str) -> Result<Option<Vec<DigitalServoPrimitiveData>>> {
        match self.send_digitalservo_get_value(channel, key) {
            Ok(mut ret) => Ok(ret.pop().map(|x| x.data.value)),
            Err(Error::Timeout { .. }) => Ok(None),
            Err(err) => Err(err),
        }
    }

    /// It returns `None` when a child node did not reply.
    pub fn get_scalar_response<T: TryFrom<DigitalServoPrimitiveData>>(&mut self, channel: u8, key: &str) -> Result<Option<T>> {
        first_as(self.get_vector_response(channel, key)?)
    }

    /// It returns `None` when no data has been received. It neither sends a request nor waits for data.
    pub fn get_scalar_response_from_buffer<T: TryFrom<DigitalServoPrimitiveData>>(&mut self, channel: u8, key: &str) -> Result<Option<T>> {
        let last = self.get_key_value(Some(key), Some(channel))?.and_then(|mut x| x.pop());
        first_as(last.map(|x| x.data.value))
    }

}

fn first_as<T: TryFrom<DigitalServoPrimitiveData>>(value: Option<Vec<DigitalServoPrimitiveData>>) -> Result<Option<T>> {
    match value.and_then(|x| x.into_iter().next()) {
        Some(x) => T::try_from(x).map(Some).map_err(|_| Error::TypeMismatch),
        None => Ok(None),
    }
}
