//! Capture a complete delivery before consuming any comparator interrupt.
//! linux: adc_tm5_handler, adc_tm7_handler.
use super::{Irq, Monitor};
use crate::{Error, Fault, Generation, Invalid, Result, error::bus};
use hw::{Diag, Sleep};
use spmi::Spmi;
const STATUS_LOW: u8 = 0x0a;
const STATUS_HIGH5: u8 = 0x0b;
const STATUS_HIGH7: u8 = 0x0c;
const HOLD: u8 = 0x48;
const DATA: u8 = 0xa0;

/// In-flight snapshot across adapter errors and dropped futures. TM5
/// remembers progress in the per-slot enable bits. TM7 has two W1C ports.
pub(super) struct Delivery {
    held: bool,
    events: Irq,
    // TM7 may have latched an edge before its direction was masked.
    // Keep the W1C masks separate from events eligible for delivery.
    uncleared: [u8; 2],
}
impl Delivery {
    pub(super) const EMPTY: Self = Self {
        held: false,
        events: Irq {
            low: 0,
            high: 0,
            codes: [None; 8],
        },
        uncleared: [0; 2],
    };
    fn active(&self) -> u8 {
        self.events.low | self.events.high | self.uncleared[0] | self.uncleared[1]
    }
    pub(super) fn forget(&mut self, slot: u8) {
        self.events.codes[usize::from(slot)] = None;
        self.events.low &= !(1 << slot);
        self.events.high &= !(1 << slot);
        for mask in &mut self.uncleared {
            *mask &= !(1 << slot);
        }
    }
}
impl Monitor {
    /// Finish an interrupted read with [Self::take_irq] before reprogramming
    /// comparators, or explicitly discard the affected channels with
    /// [Self::disable] or [Self::stop].
    pub fn pending(&self) -> bool {
        self.delivery.held || self.delivery.active() != 0
    }

    /// Release the TM7 data hold after cancellation or adapter recovery.
    /// A saved delivery remains available on the next call to [Self::take_irq].
    pub async fn release<B: Spmi + ?Sized, H: Sleep + Diag + ?Sized>(
        &mut self,
        b: &mut B,
        h: &H,
    ) -> Result<()> {
        if self.cfg.generation == Generation::Adc7 {
            if !self
                .cfg
                .page
                .update_checked(b, h, HOLD, 1, 0)
                .await
                .map_err(bus)?
            {
                return Err(Fault::Settings(HOLD).into());
            }
            self.delivery.held = false;
        }
        Ok(())
    }

    pub(super) async fn unhold<B: Spmi + ?Sized, H: Sleep + Diag + ?Sized>(
        &mut self,
        b: &mut B,
        h: &H,
    ) -> Result<()> {
        if self.delivery.held {
            self.release(b, h).await?;
        }
        Ok(())
    }

    pub(super) async fn retire<B: Spmi + ?Sized, H: Sleep + Diag + ?Sized>(
        &mut self,
        b: &mut B,
        h: &H,
        slot: u8,
    ) -> Result<()> {
        // A disabled TM7 comparator can leave its last interrupt latched.
        if self.cfg.generation == Generation::Adc7 {
            for status in [STATUS_LOW, STATUS_HIGH7] {
                self.cfg
                    .page
                    .write(b, h, status, &[1 << slot])
                    .await
                    .map_err(bus)?;
            }
        }
        self.delivery.forget(slot);
        Ok(())
    }

    /// Read fired slots only. TM5 masks the fired edges, TM7 clears
    /// only the owned status bits, including pending directions masked
    /// by a replacement window. Retry on the same bank after adapter
    /// recovery, even if the parent interrupt has deasserted.
    pub async fn take_irq<B: Spmi + ?Sized, H: Sleep + Diag + ?Sized>(
        &mut self,
        b: &mut B,
        h: &H,
    ) -> Result<Irq> {
        if self.count == 0 {
            return Err(Invalid::State.into());
        }
        self.unhold(b, h).await?;
        let tm7 = self.cfg.generation == Generation::Adc7;
        if self.delivery.active() == 0 {
            let page = self.cfg.page;
            let low = page.byte(b, h, STATUS_LOW).await.map_err(bus)?;
            let high = page
                .byte(b, h, if tm7 { STATUS_HIGH7 } else { STATUS_HIGH5 })
                .await
                .map_err(bus)?;
            let mut irq = Irq::default();
            let mut owned = 0;
            for (i, entry) in self.armed.iter().enumerate() {
                if let Some(arm) = entry {
                    owned |= 1 << i;
                    if arm.thresholds[4] & 1 != 0 {
                        irq.low |= low & (1 << i);
                    }
                    if arm.thresholds[4] & 2 != 0 {
                        irq.high |= high & (1 << i);
                    }
                }
            }
            if (low | high) & owned == 0 {
                return Ok(irq);
            }
            if tm7 && irq.low | irq.high != 0 {
                self.delivery.held = true;
                if !page.update_checked(b, h, HOLD, 1, 1).await.map_err(bus)? {
                    return Err(Fault::Settings(HOLD).into());
                }
            }
            let result = self.samples(b, h, &mut irq).await;
            if result.is_ok() {
                self.delivery.events = irq;
                if tm7 {
                    self.delivery.uncleared = [low & owned, high & owned];
                }
            }
            if result != Err(Error::Gone) {
                self.unhold(b, h).await?;
            }
            result?;
        }
        if tm7 {
            self.clear_status(b, h).await?;
        } else {
            self.mask_edges(b, h).await?;
        }
        Ok(core::mem::take(&mut self.delivery.events))
    }

    async fn samples<B: Spmi + ?Sized, H: Sleep + Diag + ?Sized>(
        &self,
        b: &mut B,
        h: &H,
        irq: &mut Irq,
    ) -> Result<()> {
        for slot in 0..self.count {
            if (irq.low | irq.high) & (1 << slot) != 0 {
                let mut data = [0; 2];
                self.cfg
                    .page
                    .read(b, h, DATA + 2 * slot, &mut data)
                    .await
                    .map_err(bus)?;
                irq.codes[usize::from(slot)] = Some(u16::from_le_bytes(data));
            }
        }
        Ok(())
    }

    async fn clear_status<B: Spmi + ?Sized, H: Sleep + Diag + ?Sized>(
        &mut self,
        b: &mut B,
        h: &H,
    ) -> Result<()> {
        for (status, mask) in [STATUS_LOW, STATUS_HIGH7]
            .into_iter()
            .zip(&mut self.delivery.uncleared)
        {
            if *mask != 0 {
                self.cfg
                    .page
                    .write(b, h, status, &[*mask])
                    .await
                    .map_err(bus)?;
                *mask = 0;
            }
        }
        Ok(())
    }

    async fn mask_edges<B: Spmi + ?Sized, H: Sleep + Diag + ?Sized>(
        &mut self,
        b: &mut B,
        h: &H,
    ) -> Result<()> {
        let irq = &self.delivery.events;
        for slot in 0..self.count {
            if let Some(arm) = &mut self.armed[usize::from(slot)] {
                let bit = 1 << slot;
                let mask = (u8::from(irq.low & bit != 0) | (u8::from(irq.high & bit != 0) << 1))
                    & arm.thresholds[4];
                if mask == 0 {
                    continue;
                }
                if !self
                    .cfg
                    .page
                    .update_checked(b, h, 0x67 + 8 * slot, mask, 0)
                    .await
                    .map_err(bus)?
                {
                    return Err(Fault::Comparator(slot).into());
                }
                arm.thresholds[4] &= !mask;
            }
        }
        Ok(())
    }
}
