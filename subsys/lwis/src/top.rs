//! Shared top-device scratch bytes. Linux `lwis_top_register_io`.
//! One owner serializes reads, writes and masked updates.
use crate::event::HEARTBEAT_PERIOD;

/// Size of the software scratch bank.
pub const SCRATCH_SIZE: usize = 16;

/// Top-device scratch memory. Zeroed on initialization and [`Self::clear`].
#[derive(Debug, Clone, Default)]
pub struct Scratch([u8; SCRATCH_SIZE]);
impl Scratch {
    /// Fresh, empty bank.
    #[must_use]
    pub const fn new() -> Self {
        Self([0; SCRATCH_SIZE])
    }
    /// A scalar read is a one-byte slice.
    #[must_use]
    pub fn read(&self, offset: usize, len: usize) -> Option<&[u8]> {
        if offset >= SCRATCH_SIZE {
            return None;
        }
        self.0.get(offset..offset.checked_add(len)?)
    }
    /// Write the whole slice or leave the bank unchanged.
    pub fn write(&mut self, offset: usize, values: &[u8]) -> Option<()> {
        if offset >= SCRATCH_SIZE {
            return None;
        }
        self.0
            .get_mut(offset..offset.checked_add(values.len())?)?
            .copy_from_slice(values);
        Some(())
    }
    /// Replace selected bits and return the resulting byte.
    pub fn modify(&mut self, offset: usize, mask: u8, value: u8) -> Option<u8> {
        let byte = self.0.get_mut(offset)?;
        *byte = (*byte & !mask) | (value & mask);
        Some(*byte)
    }
    /// Clear storage on the final close.
    pub fn clear(&mut self) {
        self.0.fill(0);
    }
}

/// Heartbeat cadence for a device with active subscribers.
/// The caller drives this from a timer or worker.
#[derive(Debug, Clone, Copy, Default)]
pub struct Heartbeat {
    next: Option<hw::Instant>,
}
impl Heartbeat {
    /// Update the subscription state. Enabling starts immediately.
    pub fn enable(&mut self, now: hw::Instant, on: bool) {
        if !on {
            self.next = None;
        } else if self.next.is_none() {
            self.next = Some(now);
        }
    }
    /// Next absolute deadline, if armed.
    #[must_use]
    pub const fn deadline(&self) -> Option<hw::Instant> {
        self.next
    }
    /// Return one heartbeat when due and advance from the observation
    /// time. No burst is sent after a long suspension.
    #[must_use]
    pub fn tick(&mut self, now: hw::Instant) -> bool {
        if self.next.is_none_or(|at| at > now) {
            return false;
        }
        let next = now + HEARTBEAT_PERIOD;
        self.next = (next > now).then_some(next);
        true
    }
}
