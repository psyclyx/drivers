//! One-shot trips, stale threshold events and watchdog reporting.
use crate::{
    Controller, Quality, Result, Sample,
    regs::{
        TSENS_TM_CRITICAL_CYCLE_MONITOR, TSENS_TM_CRITICAL_INT_CLEAR, TSENS_TM_CRITICAL_INT_MASK,
        TSENS_TM_CRITICAL_INT_STATUS, TSENS_TM_CRITICAL_WD_BARK, TSENS_TM_INT_EN,
        TSENS_TM_SN_STATUS, TSENS_TM_SN_UPPER_LOWER_THRESHOLD, TSENS_TM_UPPER_LOWER_INT_CLEAR,
        TSENS_TM_UPPER_LOWER_INT_MASK, TSENS_TM_UPPER_LOWER_INT_STATUS, TSENS_TM_WATCHDOG_LOG,
    },
    regs::{bitmap, checked, pulse, read},
    wire::{decode, pair},
};
use hw::Mmio;
/// Independent upward, downward, critical and maintenance events.
#[derive(Debug, Clone, Copy, Default, PartialEq, Eq)]
pub struct Events {
    /// Crossed rising trips.
    pub upper: u16,
    /// Crossed falling trips.
    pub lower: u16,
    /// Crossed firmware critical trips.
    pub critical: u16,
    /// Latched triggers which returned inside the window.
    pub rearmed: u32,
    /// End-of-cycle event.
    pub cycle: bool,
    /// Watchdog count at bark.
    pub watchdog: Option<u32>,
    /// Watchdog threshold reached.
    pub escalate: bool,
}

/// Captured interrupt. Apply to its controller before changing trips.
#[derive(Debug, PartialEq, Eq)]
#[must_use]
pub struct Irq {
    events: Events,
    generation: u64,
}
impl Irq {
    fn consume(self, generation: u64) -> Result<Events> {
        if self.generation != generation {
            return Err(crate::Invalid::Stale.into());
        }
        Ok(self.events)
    }
    /// Captured observations, including watchdog status. Acknowledge
    /// the delivery with Controller::on_irq before changing trips.
    pub const fn events(&self) -> Events {
        self.events
    }
}
/// Independent register view for both interrupt groups.
#[derive(Clone)]
pub struct IrqHandle<M> {
    tm: M,
    sensors: u16,
    limit: u32,
    generation: u64,
}
impl<M: Mmio> IrqHandle<M> {
    // linux: tsens_tm_irq_thread. Recheck the actual signed reading to
    // separate a latched edge from a currently crossed threshold.
    fn stale(&self, bits: u32) -> Result<u32> {
        let mut stale = 0;
        let mut ids = (bits | bits >> 16) as u16;
        while ids != 0 {
            let i = ids.trailing_zeros() as usize;
            ids &= ids - 1;
            let sample = Sample::read(|| read(&self.tm, TSENS_TM_SN_STATUS.at(i, 4)))?;
            if sample.quality == Quality::Unstable {
                continue;
            }
            let threshold = read(&self.tm, TSENS_TM_SN_UPPER_LOWER_THRESHOLD.at(i, 4))?;
            if sample.milli > decode(threshold) {
                stale |= 1 << i;
            }
            if sample.milli < decode(threshold >> 12) {
                stale |= 1 << (16 + i);
            }
        }
        Ok(stale & bits)
    }
    /// Drain both level groups. Mask each latched sensor before pulsing
    /// its clear bit. Preserve other interrupt sources.
    #[inline]
    pub fn take_irq(&self) -> Result<Irq> {
        let mask = bitmap(&self.tm, TSENS_TM_UPPER_LOWER_INT_MASK)?;
        let cm = bitmap(&self.tm, TSENS_TM_CRITICAL_INT_MASK)?;
        let bits = bitmap(&self.tm, TSENS_TM_UPPER_LOWER_INT_STATUS)? & !mask & pair(self.sensors);
        let special = TSENS_TM_CRITICAL_WD_BARK | TSENS_TM_CRITICAL_CYCLE_MONITOR;
        let crit = bitmap(&self.tm, TSENS_TM_CRITICAL_INT_STATUS)?
            & !cm
            & (u32::from(self.sensors) | special);
        let watchdog = if crit & TSENS_TM_CRITICAL_WD_BARK == 0 {
            None
        } else {
            Some(read(&self.tm, TSENS_TM_WATCHDOG_LOG)?)
        };
        let rearmed = self.stale(bits)?;
        if bits != 0 {
            checked(&self.tm, TSENS_TM_UPPER_LOWER_INT_MASK, mask | bits, bits)?;
        }
        let channels = crit & 0xffff;
        if channels != 0
            && let Err(e) = checked(
                &self.tm,
                TSENS_TM_CRITICAL_INT_MASK,
                cm | channels,
                channels,
            )
        {
            // Neither status bank has been acknowledged yet. Undo a
            // successful first mask so the level-triggered IRQ can retry.
            if bits != 0 && e != crate::Error::Gone {
                checked(&self.tm, TSENS_TM_UPPER_LOWER_INT_MASK, mask, bits)?;
            }
            return Err(e);
        }
        pulse(&self.tm, TSENS_TM_UPPER_LOWER_INT_CLEAR, bits);
        pulse(&self.tm, TSENS_TM_CRITICAL_INT_CLEAR, crit);
        if (bits | crit) != 0 {
            read(&self.tm, TSENS_TM_INT_EN)?;
        }
        let hit = bits & !rearmed;
        Ok(Irq {
            generation: self.generation,
            events: Events {
                upper: (hit >> 16) as u16,
                lower: hit as u16,
                critical: crit as u16,
                rearmed,
                watchdog,
                cycle: crit & TSENS_TM_CRITICAL_CYCLE_MONITOR != 0,
                escalate: watchdog.is_some_and(|n| n >= self.limit),
            },
        })
    }
}
impl<M: Mmio> Controller<M> {
    /// Bind an IRQ handle after startup.
    pub fn irq_handle(&self) -> Result<IrqHandle<M>>
    where
        M: Clone,
    {
        self.active()?;
        Ok(IrqHandle {
            tm: self.tm.clone(),
            sensors: self.sensors,
            limit: self.cfg.watchdog_limit,
            generation: self.generation,
        })
    }
    /// Rearm stale edges and track the remaining one-shot masks.
    pub fn on_irq(&mut self, irq: Irq) -> Result<Events> {
        self.active()?;
        let e = irq.consume(self.generation)?;
        self.handled(
            u32::from(e.lower) | (u32::from(e.upper) << 16),
            e.critical,
            e.rearmed,
        )?;
        Ok(e)
    }
}
