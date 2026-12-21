//! CNHS cycle retention for a single qualified battery.
//! linux: max77779_fg_{restore_battery_cycle,save_battery_cycle,update_cycle_count}.
use super::storage;
use crate::{
    Fault, Gauge, Invalid, Result,
    gauge::{CYCLES, VLOCK, cycle_count},
};
use hw::{Diag, Sleep};
use i2c::I2c;
use nvmem::{Reader, Writer};

/// Monotonic cycle count shared by one pack EEPROM and its gauge.
/// Serialize access to both. The two-byte CNHS cell has no checksum
/// or pack identity. Validate the binding and the storage before loading.
/// Discard the binding on pack replacement.
pub struct Cycles {
    offset: u32,
    quarters: u16,
    dirty: bool,
}

impl Cycles {
    /// Read a little-endian CNHS cell. An erased word supplies no floor.
    pub async fn load<B: ?Sized, H: Sleep + Diag + ?Sized, N: Reader<B> + ?Sized>(
        n: &mut N,
        b: &mut B,
        h: &H,
        offset: u32,
    ) -> Result<Self> {
        if offset == u32::MAX {
            return Err(Invalid::Range.into());
        }
        let mut bytes = [0; 2];
        n.read_at(b, h, offset, &mut bytes).await.map_err(storage)?;
        let raw = u16::from_le_bytes(bytes);
        Ok(Self {
            offset,
            quarters: if raw == u16::MAX { 0 } else { raw },
            dirty: false,
        })
    }
    /// Most recent accepted raw count, in quarter cycles.
    pub const fn quarters(&self) -> u16 {
        self.quarters
    }
    /// Whole cycles using the same rounding as the live gauge.
    pub const fn count(&self) -> u16 {
        cycle_count(self.quarters)
    }
    /// A larger count has yet to be verified in storage.
    pub const fn dirty(&self) -> bool {
        self.dirty
    }

    /// Reconcile a ready gauge with the verified count or a newer
    /// measurement pending storage. Restore a smaller register after
    /// model load. A newly advanced count requires [`Self::flush`].
    /// On interruption recover the bus, call [`Gauge::secure`] and
    /// repeat with the same pack. Never use across a pack change.
    pub async fn refresh<B: I2c + ?Sized, H: Sleep + Diag + ?Sized>(
        &mut self,
        gauge: &mut Gauge,
        b: &mut B,
        h: &H,
    ) -> Result<u16> {
        gauge.ready(b, h).await?;
        gauge.valid(b, h).await?;
        let mut raw = gauge.read(b, h, CYCLES).await?;
        if raw < self.quarters {
            let result = async {
                gauge.locks(b, h, VLOCK, false).await?;
                gauge.valid(b, h).await?;
                // Recheck the live value immediately before a restore.
                raw = gauge.read(b, h, CYCLES).await?;
                if raw < self.quarters {
                    gauge.write(b, h, CYCLES, self.quarters).await?;
                    raw = gauge.read(b, h, CYCLES).await?;
                    if raw != self.quarters {
                        return Err(Fault::Mismatch(CYCLES).into());
                    }
                }
                Ok(())
            }
            .await;
            gauge.finish(b, h, VLOCK, result).await?;
        }
        gauge.valid(b, h).await?;
        if raw == u16::MAX {
            return Err(Fault::Counter.into());
        }
        if raw > self.quarters {
            self.quarters = raw;
            self.dirty = true;
        }
        Ok(self.count())
    }

    /// Write and verify an advanced count. The provider may use a
    /// separate bus. Retry with this object after an interrupted write,
    /// even if a partial word is now readable. A power loss needs
    /// independent validation of the two-byte record.
    pub async fn flush<B: ?Sized, H: Sleep + Diag + ?Sized, N: Writer<B> + ?Sized>(
        &mut self,
        n: &mut N,
        b: &mut B,
        h: &H,
    ) -> Result<()> {
        if self.dirty {
            super::store(n, b, h, self.offset, self.quarters.to_le_bytes()).await?;
            self.dirty = false;
        }
        Ok(())
    }
}
