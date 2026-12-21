//! Worker-side rearming for a persistent level source.
//!
//! Keep the parent interrupt masked and synchronize any independent
//! read/ack handler while using these operations. A new level transition
//! can occur at any point. A source must hold its level until serviced
//! or allow the worker to resample it. Use the bank's edge handler for
//! pulses that must be counted.

use crate::{Interrupt, Line, Trigger};

/// Outcome of programming and sampling a level interrupt.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
#[must_use]
pub enum Level {
    /// Delivery enabled. A later assertion can set a new pending bit.
    Armed,
    /// The requested level was already present. The GPIO is masked.
    /// Service or resample the device before rearming.
    Pending,
}

impl<P: Copy> Line<P> {
    /// Configure a physical level corresponding to `target`, enable
    /// delivery, then sample. If already asserted, mask and acknowledge
    /// the latch again before returning [`Level::Pending`].
    ///
    /// On error keep the parent masked and recover with
    /// [`Self::mask_level`] before changing the pin or its owner.
    pub fn arm_level<G: Interrupt<Pin = P> + ?Sized>(
        self,
        g: &mut G,
        target: bool,
    ) -> Result<Level, G::Error> {
        let sense = if target { Trigger::High } else { Trigger::Low };
        g.interrupt(self.pin, self.trigger(sense))?;
        if self.read(g)? != target {
            return Ok(Level::Armed);
        }
        self.mask_ack(g)?;
        Ok(Level::Pending)
    }

    /// Mask the pin, acknowledge its latch and return the current
    /// logical level. This can differ from the triggering level.
    /// A persistent source may set the latch again while masked.
    pub fn mask_level<G: Interrupt<Pin = P> + ?Sized>(self, g: &mut G) -> Result<bool, G::Error> {
        self.mask_ack(g)?;
        self.read(g)
    }

    fn mask_ack<G: Interrupt<Pin = P> + ?Sized>(self, g: &mut G) -> Result<(), G::Error> {
        g.mask(self.pin)?;
        g.take_irq(self.pin)?;
        Ok(())
    }
}
