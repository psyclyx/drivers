//! Threaded VDROOP_INT service. The interrupt bits are W1C, but
//! EVENT_CNT_OILO0..EVENT_CNT_UVLO1 clear on read.
//! linux: max77779_get_irq, max77779_clr_irq, evt_cnt_rd_and_clr.
use super::{CNT_CFG, COUNT, Cause, INT, MASK};
use crate::{Controller, Invalid, Result, error::bus};
use hw::{Diag, Sleep};
use i2c::I2c;

/// Reading of a single hardware counter.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Count {
    /// Neither an enabled comparator with counting on nor a threshold fired.
    Idle,
    /// Accumulated hardware value through the time of this read.
    Value(u8),
    /// A cancelled or failed read may already have cleared the counter.
    Uncertain,
}

/// All enabled events observed together, including lower priority trips.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Batch {
    /// VDROOP_INT layout, excluding masked causes.
    pub latched: u8,
    /// Still asserted or newly latched after service. Arrange another pass.
    pub pending: u8,
    counts: [Count; 4],
}
impl Batch {
    /// Count for the selected comparator. A zero is a valid reading.
    pub const fn count(&self, cause: Cause) -> Count {
        self.counts[cause as usize]
    }
    /// Set a high bit for each cause reported by either type of interrupt.
    pub const fn comparators(&self) -> u8 {
        (self.latched & 0xf0) | (self.latched << 4)
    }
}

/// One observation in progress. The presence of a flight means the W1C
/// may have taken effect. Never replay that write against a newer event.
pub(crate) struct Flight {
    batch: Batch,
    enabled: u8,
    unread: u8,
}
impl Flight {
    pub(super) const fn new(raw: u8, enabled: u8, counting: bool) -> Self {
        let latched = raw & enabled;
        let unread = (latched & 0x0f) | if counting { latched >> 4 } else { 0 };
        Self {
            batch: Batch {
                latched,
                pending: 0,
                counts: [Count::Idle; 4],
            },
            enabled,
            unread,
        }
    }
}

impl Controller {
    /// Warnings retained after a failed or cancelled service. Apply urgent
    /// limits even when the bus is unavailable. Resume with [`Self::take_droop`].
    pub const fn held_droop(&self) -> u8 {
        match &self.droop {
            Some(f) => f.batch.latched,
            None => 0,
        }
    }

    /// Drain one snapshot with the parent masked by the caller. Deliver the
    /// returned warnings before acknowledging [`crate::Source::Droop`].
    /// Check the parent again, including after a zero or interrupted pass.
    ///
    /// A retry finishes the saved snapshot. A cancelled W1C is resolved by
    /// a fresh status read. A bit still set there will be captured on the
    /// next pass. Counter samples can include trips after the snapshot.
    /// The hardware coalesces repeated trips on one line.
    pub async fn take_droop<B: I2c + ?Sized, H: Sleep + Diag + ?Sized>(
        &mut self,
        b: &mut B,
        h: &H,
    ) -> Result<Batch> {
        self.running()?;
        if self.droop.is_none() {
            let enabled = !self.c.read_reg8(b, h, MASK).await.map_err(bus)?;
            let counting = self.c.read_reg8(b, h, CNT_CFG).await.map_err(bus)? & 1 != 0;
            let raw = self.droop_pending(b, h).await?;
            let f = Flight::new(raw, enabled, counting);
            let bits = f.batch.latched;
            if bits == 0 {
                return Ok(f.batch);
            }
            self.droop = Some(f);
            self.c.write_reg8(b, h, INT, bits).await.map_err(bus)?;
        }
        let f = self.droop.as_mut().ok_or(Invalid::State)?;
        for cause in [Cause::Oilo1, Cause::Oilo2, Cause::Uvlo1, Cause::Uvlo2] {
            if f.unread & cause.counter() != 0 {
                f.unread &= !cause.counter();
                let count = &mut f.batch.counts[cause as usize];
                *count = Count::Uncertain;
                let n = self
                    .c
                    .read_reg8(b, h, COUNT + cause as u8)
                    .await
                    .map_err(bus)?;
                *count = Count::Value(n);
            }
        }
        f.batch.pending = self.c.read_reg8(b, h, INT).await.map_err(bus)? & f.enabled;
        let batch = f.batch;
        self.droop = None;
        Ok(batch)
    }
}

#[cfg(kani)]
mod proofs {
    use super::*;
    #[kani::proof]
    fn droop_snapshot() {
        let raw: u8 = kani::any();
        let enabled: u8 = kani::any();
        let counting: bool = kani::any();
        let f = Flight::new(raw, enabled, counting);
        let cause = match kani::any::<u8>() & 3 {
            0 => Cause::Uvlo1,
            1 => Cause::Uvlo2,
            2 => Cause::Oilo1,
            _ => Cause::Oilo2,
        };
        let event = raw & enabled & cause.bit() != 0;
        let counter = raw & enabled & cause.counter() != 0;
        assert_eq!(f.batch.latched, raw & enabled);
        assert_eq!(f.batch.comparators() & cause.bit() != 0, event || counter);
        assert_eq!(
            f.unread & cause.counter() != 0,
            counting && event || counter
        );
        assert_eq!(f.batch.count(cause), Count::Idle);
    }
}
