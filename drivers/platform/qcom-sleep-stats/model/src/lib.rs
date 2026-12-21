//! Synthetic subsystem publishers and a shared timer with updates
//! injected between the first and second record scans.
#![forbid(unsafe_code)]
#![warn(missing_docs)]
use hw::{BusAddr, Kind};
use qcom_sleep_stats::{BYTES, Record};
use sim::{Device, Sim};
use std::collections::VecDeque;
/// Serialize one producer record without relying on CPU layout.
#[must_use]
pub fn bytes(record: Record) -> [u8; BYTES] {
    let mut value = [0; BYTES];
    value[..4].copy_from_slice(&record.version.to_le_bytes());
    value[4..8].copy_from_slice(&record.count.to_le_bytes());
    value[8..16].copy_from_slice(&record.last_entered.to_le_bytes());
    value[16..24].copy_from_slice(&record.last_exited.to_le_bytes());
    value[24..].copy_from_slice(&record.accumulated.to_le_bytes());
    value
}
/// One timer event.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Action {
    /// Move the timer to this absolute tick.
    Set(u64),
    /// Publish a record at the specified offset.
    Write(usize, Record),
    /// Fault the counter access.
    Fail(Kind),
}
/// Deterministic producer and timer for an SMEM mapping.
pub struct Model {
    base: BusAddr,
    /// Current timer value.
    pub tick: u64,
    /// Number of architectural counter reads.
    pub reads: usize,
    /// Injected changes at the next counter reads.
    pub actions: VecDeque<Action>,
    gone: Option<usize>,
}
impl Model {
    /// Bind the physical base address used for synthetic publications.
    #[must_use]
    pub fn new(base: BusAddr, tick: u64) -> Self {
        Self {
            base,
            tick,
            reads: 0,
            actions: VecDeque::new(),
            gone: None,
        }
    }
    /// Update a record in the device view of shared memory.
    pub fn write<D: Device>(&self, s: &Sim<D>, offset: usize, record: Record) {
        s.with_bus(|bus| bus.write(self.base.offset(offset as u64), &bytes(record)));
    }
    /// Lose the counter on a one-based access.
    pub fn vanish_at(&mut self, read: usize) {
        self.gone = Some(read);
    }
    /// Timer callback for batch collection.
    pub fn read<D: Device>(&mut self, s: &Sim<D>) -> Result<u64, Kind> {
        self.reads += 1;
        if self.gone.is_some_and(|n| self.reads >= n) {
            return Err(Kind::Gone);
        }
        match self.actions.pop_front() {
            Some(Action::Set(v)) => self.tick = v,
            Some(Action::Write(at, value)) => self.write(s, at, value),
            Some(Action::Fail(e)) => return Err(e),
            None => {}
        }
        Ok(self.tick)
    }
}
