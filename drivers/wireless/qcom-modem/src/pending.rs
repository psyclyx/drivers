//! Correlation of service completions independent of QMI transaction numbers.
use crate::{
    Error, Fault, Result,
    error::{CONFLICT, MISMATCH},
};
/// Service-specific completion key.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Key {
    /// Command number.
    pub id: u16,
    /// Optional client-provided token or sequence number.
    pub token: Option<u32>,
}

impl Key {
    /// Select an operation and, when available, a unique token.
    pub const fn new(id: u16, token: Option<u32>) -> Self {
        Self { id, token }
    }
}
/// Most recent matched deferred status.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Outcome {
    /// Original completion key.
    pub key: Key,
    /// Service error code, zero on success.
    pub result: u16,
}

impl Outcome {
    /// Translate nonzero service status into a controller error.
    pub fn check(self) -> Result<()> {
        if self.result == 0 {
            Ok(())
        } else {
            Err(Error::Device(Fault::Deferred(self.result)))
        }
    }
}
#[derive(Default)]
pub(crate) struct Tracker {
    pub(crate) pending: Option<Key>,
    pub(crate) outcome: Option<Outcome>,
}
impl Tracker {
    pub(crate) fn start(&mut self, key: Key) {
        self.pending = Some(key);
        self.outcome = None;
    }
    pub(crate) fn complete(&mut self, key: Key, result: u16) -> bool {
        if self.pending != Some(key) {
            return false;
        }
        self.pending = None;
        self.outcome = Some(Outcome { key, result });
        true
    }
    pub(crate) fn checked(&self, key: Key) -> Result<()> {
        if self.pending == Some(key) || self.outcome.is_some_and(|v| v.key == key) {
            Ok(())
        } else {
            Err(MISMATCH)
        }
    }
    pub(crate) fn reject(&mut self) -> Result<()> {
        if self.outcome.is_some() {
            return Err(CONFLICT);
        }
        self.pending = None;
        Ok(())
    }
}
