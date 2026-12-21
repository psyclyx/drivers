//! Native AUX adapter model with a sparse DPCD target and trace.
#![forbid(unsafe_code)]
use core::time::Duration;
use dp::aux::Request;
use dp_aux::{Aux, Data, Message};
use hw::{Diag, Instant, Kind, Sleep};
use std::collections::BTreeMap;

/// Receiver-specific DPCD behavior.
pub trait Receiver {
    /// Process a valid command at its delivery time.
    fn command(&mut self, now: Instant, address: u32, data: Data<'_>) -> Result<(), Kind>;
}
/// An ordinary read/write DPCD image. Unwritten bytes read zero.
#[derive(Default)]
pub struct Memory {
    bytes: BTreeMap<u32, u8>,
}
impl Memory {
    /// Read a byte directly for inspection.
    pub fn get(&self, address: u32) -> u8 {
        self.bytes.get(&address).copied().unwrap_or(0)
    }
    /// Set one byte of the simulated receiver.
    pub fn set(&mut self, address: u32, value: u8) {
        self.bytes.insert(address, value);
    }
}
impl Receiver for Memory {
    fn command(&mut self, _: Instant, address: u32, data: Data<'_>) -> Result<(), Kind> {
        match data {
            Data::Read(dst) => {
                for (i, b) in dst.iter_mut().enumerate() {
                    *b = self.get(address.checked_add(i as u32).ok_or(Kind::Invalid)?);
                }
            }
            Data::Write(src) => {
                for (i, &v) in src.iter().enumerate() {
                    self.set(address.checked_add(i as u32).ok_or(Kind::Invalid)?, v);
                }
            }
        }
        Ok(())
    }
}

/// Adapter and target timing.
#[derive(Default, Debug, Clone, Copy, PartialEq, Eq)]
pub struct ModelConfig {
    /// Nonzero values allow cancellation before receiver delivery.
    pub latency: Duration,
}
/// One-shot fault after a number of intervening requests.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum Fault {
    /// Reject before delivery.
    Before(usize, Kind),
    /// Lose completion after the receiver has consumed the bytes.
    After(usize, Kind),
    /// Remove permanently before delivery.
    Gone(usize),
}
/// Trace at the native wire boundary.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct Event {
    /// Time submitted.
    pub issued: Instant,
    /// Command fields.
    pub request: Request,
    /// Receiver status. Absent if delivery did not take place.
    pub delivered: Option<Result<(), Kind>>,
    /// Client status. Absent if the client cancelled.
    pub returned: Option<Result<(), Kind>>,
}
/// A native AUX adapter with an interchangeable receiver.
pub struct Model<R = Memory> {
    config: ModelConfig,
    /// Target device.
    pub receiver: R,
    /// Requests and statuses, in issue order. Payloads are never logged.
    pub events: Vec<Event>,
    fault: Option<Fault>,
    gone: bool,
}
impl Default for Model {
    fn default() -> Self {
        Self::new(Memory::default(), ModelConfig::default())
    }
}
impl<R> Model<R> {
    /// Attach a target.
    pub fn new(receiver: R, config: ModelConfig) -> Self {
        Self {
            receiver,
            config,
            events: Vec::new(),
            fault: None,
            gone: false,
        }
    }
    /// Construction settings.
    pub const fn config(&self) -> ModelConfig {
        self.config
    }
    /// Replace the pending one-shot failure.
    pub fn inject(&mut self, fault: Fault) {
        self.fault = Some(fault);
    }
    /// Detach the adapter permanently.
    pub fn vanish(&mut self) {
        self.gone = true;
    }
    fn next(&mut self) -> Option<Fault> {
        match self.fault.take()? {
            f @ (Fault::Before(0, _) | Fault::After(0, _) | Fault::Gone(0)) => return Some(f),
            Fault::Before(n, k) => self.inject(Fault::Before(n - 1, k)),
            Fault::After(n, k) => self.inject(Fault::After(n - 1, k)),
            Fault::Gone(n) => self.inject(Fault::Gone(n - 1)),
        }
        None
    }
}
impl<R: Receiver> Aux for Model<R> {
    type Error = Kind;
    async fn transfer<H: Sleep + Diag + ?Sized>(
        &mut self,
        h: &H,
        msg: Message<'_>,
    ) -> Result<(), Kind> {
        let request = msg.request();
        let i = self.events.len();
        self.events.push(Event {
            issued: h.now(),
            request,
            delivered: None,
            returned: None,
        });
        hw::wait::delay(h, self.config.latency).await;
        let fault = self.next();
        if matches!(fault, Some(Fault::Gone(_))) {
            self.vanish();
        }
        let result = if self.gone {
            Err(Kind::Gone)
        } else if let Some(Fault::Before(_, k)) = fault {
            Err(k)
        } else {
            let status = self
                .receiver
                .command(h.now(), request.address(), msg.into_data());
            self.events[i].delivered = Some(status);
            match fault {
                Some(Fault::After(_, k)) => Err(k),
                _ => status,
            }
        };
        self.events[i].returned = Some(result);
        result
    }
}
