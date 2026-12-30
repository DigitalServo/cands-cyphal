use std::{thread, time::{Duration, Instant}};

use cands_presentation::cyphal::digitalservo::{
    dictionary::{Dict, DigitalServoPrimitiveData, IntoDigitalServoDataType},
    string::Str,
};
use cands_transport::cyphal::CyphalRxData;

use crate::{CANInterface, Error, Result, TCAN455xDriver};

const POLLING_INTERVAL: Duration = Duration::from_millis(2);

const MESSAGE_SUBJECT_ID: u16 = 0x488;
const LEGACY_SERVICE_ID: u16 = 0x80;
const SET_VALUE_SERVICE_ID: u16 = 0x81;
const GET_VALUE_SERVICE_ID: u16 = 0x82;

/// Request which requires a reply from a child node.
///
/// The synchronous and asynchronous functions share this, and differ only in how to wait.
trait Request<D: TCAN455xDriver> {
    type Reply;

    /// Discard replies to previous requests, so that they are not mistaken for the reply to this request.
    /// It returns `false` while such replies may still arrive.
    fn discard_old_replies(&self, interface: &mut CANInterface<D>) -> Result<bool>;
    fn send(&self, interface: &mut CANInterface<D>) -> Result<()>;
    fn poll(&mut self, interface: &mut CANInterface<D>) -> Result<Option<Self::Reply>>;
    /// Error when all of the retries failed
    fn into_error(self) -> Error;
}

/// Results which have not arrived yet
pub(crate) struct ExpectedResults {
    count: usize,
    /// Results are regarded as lost after this.
    deadline: Instant,
}

struct SetValue<'a> {
    channel: u8,
    key: &'a str,
    payload: Vec<u8>,
    rejected_code: Option<u8>,
}

impl<'a> SetValue<'a> {
    fn new<T>(channel: u8, key: &'a str, value: &[T]) -> Self
    where
        T: Clone + IntoDigitalServoDataType + Into<DigitalServoPrimitiveData>
    {
        Self { channel, key, payload: Dict::serialize(key, value), rejected_code: None }
    }
}

impl<D: TCAN455xDriver> Request<D> for SetValue<'_> {
    type Reply = ();

    /// A result has no information about its request.
    /// If requests were sent more times than results were received (i.e., after retries), the rest may arrive later.
    fn discard_old_replies(&self, interface: &mut CANInterface<D>) -> Result<bool> {
        let received: usize = interface.get_result(Some(self.channel))?.map_or(0, |x| x.len());
        interface.count_received_results(self.channel, received);

        let is_done: bool = interface.expected_results
            .get(&self.channel)
            .is_none_or(|x| Instant::now() >= x.deadline);
        if is_done {
            interface.expected_results.remove(&self.channel);
        }
        Ok(is_done)
    }

    fn send(&self, interface: &mut CANInterface<D>) -> Result<()> {
        interface.send_request(SET_VALUE_SERVICE_ID, self.channel, &self.payload)?;

        // Wait for `timeout` after the end of this trial.
        let deadline: Instant = Instant::now() + 2 * interface.timeout;
        let expected = interface.expected_results
            .entry(self.channel)
            .or_insert(ExpectedResults { count: 0, deadline });
        expected.count += 1;
        expected.deadline = deadline;
        Ok(())
    }

    fn poll(&mut self, interface: &mut CANInterface<D>) -> Result<Option<()>> {
        let Some(results) = interface.get_result(Some(self.channel))? else { return Ok(None) };
        interface.count_received_results(self.channel, results.len());
        match results.iter().find(|x| x.data != 0) {
            Some(rejected) => { self.rejected_code = Some(rejected.data); Ok(None) },
            None => Ok(Some(()))
        }
    }

    fn into_error(self) -> Error {
        let (channel, key) = (self.channel, self.key.to_string());
        match self.rejected_code {
            Some(code) => Error::Rejected { channel, key, code },
            None => Error::Timeout { channel, key },
        }
    }
}

struct GetValue<'a> {
    channel: u8,
    key: &'a str,
}

impl<D: TCAN455xDriver> Request<D> for GetValue<'_> {
    type Reply = Vec<CyphalRxData<Dict>>;

    /// Data has its key, so that late data is at least the value of the same key.
    fn discard_old_replies(&self, interface: &mut CANInterface<D>) -> Result<bool> {
        interface.get_key_value(Some(self.key), Some(self.channel)).map(|_| true)
    }

    fn send(&self, interface: &mut CANInterface<D>) -> Result<()> {
        interface.send_digitalservo_get_value_request(self.channel, self.key)
    }

    fn poll(&mut self, interface: &mut CANInterface<D>) -> Result<Option<Self::Reply>> {
        interface.get_key_value(Some(self.key), Some(self.channel))
    }

    fn into_error(self) -> Error {
        Error::Timeout { channel: self.channel, key: self.key.to_string() }
    }
}

impl<D: TCAN455xDriver> CANInterface<D> {

    fn count_received_results(&mut self, channel: u8, received: usize) {
        let Some(expected) = self.expected_results.get_mut(&channel) else { return };
        expected.count = expected.count.saturating_sub(received);
        if expected.count == 0 {
            self.expected_results.remove(&channel);
        }
    }

    /// If a request would wait for surplus results, send it once immediately without waiting for them.
    /// A normal request must follow it to confirm the result. Use this only for a value which can be set repeatedly.
    pub(super) fn set_value_in_advance<T>(&mut self, channel: u8, key: &str, value: &[T]) -> Result<()>
    where
        T: Clone + IntoDigitalServoDataType + Into<DigitalServoPrimitiveData>
    {
        let request = SetValue::new(channel, key, value);
        if request.discard_old_replies(self)? { Ok(()) } else { request.send(self) }
    }

    fn request<R: Request<D>>(&mut self, mut request: R) -> Result<R::Reply> {
        while !request.discard_old_replies(self)? {
            thread::sleep(POLLING_INTERVAL);
        }

        for _ in 0..self.retry_count {
            request.send(self)?;

            let start: Instant = Instant::now();
            loop {
                if let Some(reply) = request.poll(self)? {
                    return Ok(reply);
                }
                if start.elapsed() >= self.timeout { break; }
                thread::sleep(POLLING_INTERVAL);
            }
        }
        Err(request.into_error())
    }

    async fn async_request<R: Request<D>>(&mut self, mut request: R) -> Result<R::Reply> {
        while !request.discard_old_replies(self)? {
            tokio::time::sleep(POLLING_INTERVAL).await;
        }

        for _ in 0..self.retry_count {
            request.send(self)?;

            let start: Instant = Instant::now();
            loop {
                if let Some(reply) = request.poll(self)? {
                    return Ok(reply);
                }
                if start.elapsed() >= self.timeout { break; }
                tokio::time::sleep(POLLING_INTERVAL).await;
            }
        }
        Err(request.into_error())
    }

    /// [DEPRECATED IN RELIABLE PROCESS]
    ///
    /// It does not requires a child node replying.
    ///
    /// In the worst case, the request would lost when a child node failed to receive a packet due to insufficient processing capacity.
    ///
    pub fn send_digitalservo_message<T>(&mut self, key: &str, value: &[T]) -> Result<()>
    where
        T: Clone + IntoDigitalServoDataType + Into<DigitalServoPrimitiveData>
    {
        self.send_message(MESSAGE_SUBJECT_ID, &Dict::serialize(key, value))
    }

    #[deprecated]
    /// [DEPRECATED]
    ///
    /// It does not requires a child node replying.
    ///
    /// In the worst case, the request would lost when a child node failed to receive a packet due to insufficient processing capacity.
    ///
    pub fn send_digitalservo_response<T>(&mut self, channel: u8, key: &str, value: &[T]) -> Result<()>
    where
        T: Clone + IntoDigitalServoDataType + Into<DigitalServoPrimitiveData>
    {
        self.send_response(LEGACY_SERVICE_ID, channel, &Dict::serialize(key, value))
    }

    #[deprecated]
    /// [DEPRECATED]
    ///
    /// It does not requires a child node replying in a certain time
    ///
    /// in the worst case, the request would lost when a child node failed to receive a packet due to insufficient processing capacity.
    ///
    pub fn send_digitalservo_request(&mut self, channel: u8, key: &str) -> Result<()> {
        self.send_request(LEGACY_SERVICE_ID, channel, &Dict::serialize(key, &[0.0]))
    }

    /// It requires a child node replying a result when it successfully receive a message.
    ///
    /// In case of communication failure (e.g., a child node failed to receive), this function would retry to send a message.
    /// If no acknowledge signal returns within the specified number of times, this function returns [`Error::Timeout`],
    /// or [`Error::Rejected`] when a child node replied a non-zero result.
    /// An error of the interface device is returned immediately without retrying.
    ///
    /// If the previous request to the same channel was retried, this function waits for its surplus results
    /// (up to about Self::timeout), so that they are not mistaken for the result of this request.
    ///
    /// A timeout for each trial and the limit number of retries are in Self::timeout and Self::retry_count.
    /// These can be set by
    /// ```ignore
    /// self.set_retry_count(retry_count);
    /// self.set_timeout(timeout);
    /// ```
    ///
    pub fn send_digitalservo_set_value<T>(&mut self, channel: u8, key: &str, value: &[T]) -> Result<()>
    where
        T: Clone + IntoDigitalServoDataType + Into<DigitalServoPrimitiveData>
    {
        self.request(SetValue::new(channel, key, value))
    }

    /// Asynchronous version of [`Self::send_digitalservo_set_value`]. It must be called in a tokio runtime.
    pub async fn async_send_digitalservo_set_value<T>(&mut self, channel: u8, key: &str, value: &[T]) -> Result<()>
    where
        T: Clone + IntoDigitalServoDataType + Into<DigitalServoPrimitiveData>
    {
        self.async_request(SetValue::new(channel, key, value)).await
    }

    /// [DEPRECATED IN RELIABLE PROCESS]
    ///
    /// It does not requires a child node replying in a certain time
    /// (in the worst case, the request would lost when a child node failed to receive a packet due to insufficient processing capacity).
    ///
    /// It can be used as non-blocking process.
    /// Use this only in cyclic operation and get data in after the cycle.
    ///
    pub fn send_digitalservo_get_value_request(&mut self, channel: u8, key: &str) -> Result<()> {
        self.send_request(GET_VALUE_SERVICE_ID, channel, &Str::serialize(key))
    }

    /// It requires a child node replying data when it successfully receive a message.
    ///
    /// In case of communication failure (e.g., a child node failed to receive), this function would retry to send a message.
    /// If no data returns within the specified number of times, this function returns [`Error::Timeout`].
    /// An error of the interface device is returned immediately without retrying.
    ///
    /// Data of the same key which was received before calling this function is discarded.
    ///
    /// A timeout for each trial and the limit number of retries are in Self::timeout and Self::retry_count.
    /// These can be set by
    /// ```ignore
    /// self.set_retry_count(retry_count);
    /// self.set_timeout(timeout);
    /// ```
    ///
    pub fn send_digitalservo_get_value(&mut self, channel: u8, key: &str) -> Result<Vec<CyphalRxData<Dict>>> {
        self.request(GetValue { channel, key })
    }

    /// Asynchronous version of [`Self::send_digitalservo_get_value`]. It must be called in a tokio runtime.
    pub async fn async_send_digitalservo_get_value(&mut self, channel: u8, key: &str) -> Result<Vec<CyphalRxData<Dict>>> {
        self.async_request(GetValue { channel, key }).await
    }
}
