//! Per-direction wire lengths. linux: st54spi_message.
use crate::{Invalid, Result};
use spi::Transfer;
/// Wire and user data lengths.
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq)]
pub struct Counts {
    /// Bytes supplied by the client.
    pub tx: usize,
    /// Received bytes requested.
    pub rx: usize,
    /// Clocks in byte units.
    pub total: usize,
}

impl Counts {
    /// Append a phase represented by separate input and output sizes.
    /// Duplex phases must have equal sizes. Each direction has an
    /// independent user-buffer limit, even if the sum exceeds it.
    pub const fn add(self, tx: usize, rx: usize, limit: usize) -> Option<Self> {
        if tx == 0 && rx == 0 || tx != 0 && rx != 0 && tx != rx {
            return None;
        }
        let n = if tx > rx { tx } else { rx };
        if tx > limit.saturating_sub(self.tx)
            || rx > limit.saturating_sub(self.rx)
            || n > (i32::MAX as usize).saturating_sub(self.total)
            || self.tx > limit
            || self.rx > limit
        {
            return None;
        }
        Some(Self {
            tx: self.tx + tx,
            rx: self.rx + rx,
            total: self.total + n,
        })
    }
    /// Validate every phase before selecting the chip.
    pub fn check(ops: &[Transfer<'_>], limit: usize) -> Result<Self> {
        let mut count = Self::default();
        for op in ops {
            let n = op.checked_len().ok_or(Invalid::Length)?;
            let (tx, rx) = match op {
                Transfer::Write(_) => (n, 0),
                Transfer::Read(..) => (0, n),
                Transfer::Duplex(..) => (n, n),
            };
            count = count.add(tx, rx, limit).ok_or(Invalid::Length)?;
        }
        if count.total == 0 {
            return Err(Invalid::Length.into());
        }
        Ok(count)
    }
}
