//! Data and PIDLE interrupt handling.
//!
//! The host masks and acknowledges each IRQ on the GPIO controller.
//! [`IrqHandle::take_irq`] samples one line without I²C access. Deliver
//! captured events through [`Controller::on_irq`] on the device worker.
//! Resample after each received packet, before unmasking and on resume.
//!
//! linux: st21nfc_dev_irq_handler, st21nfc_poll, st21nfc_resume,
//! st21nfc_power_stats_idle_signal.
use crate::{Controller, Invalid, Result, State, error::gpio};
use gpio::{Direction, Gpio, Interrupt, Level, Line, Trigger};
use hw::{Diag, error::BusError, lifecycle::enter};

/// Data-ready indication. Both variants require the peripheral to
/// hold the line until the host reads its pending data.
/// linux: st21nfc_loc_set_polaritymode.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum Mode {
    /// Request the active level.
    Level,
    /// Request the edge into the active level.
    Rising,
}
/// IRQ line selected by the parent.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum Source {
    /// Active interrupt or retained wake level.
    Data,
    /// Both edges of the optional power indicator.
    Idle,
}
/// One captured level or edge.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum Event {
    /// High-level IRQ or asserted rising edge.
    Ready,
    /// Logical PIDLE state, true while clocked.
    Active(bool),
}
/// Non-owning GPIO selectors. Configure logical active polarity for
/// each line. Distinct GPIO banks can use [`gpio::output::Pair`].
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct IrqHandle<P> {
    /// Data-ready line.
    pub data: Line<P>,
    /// Optional PIDLE active level.
    pub pidle: Option<Line<P>>,
}
impl<P: Copy + Eq> IrqHandle<P> {
    fn check(self) -> Result<()> {
        if self.pidle.is_some_and(|p| p.pin == self.data.pin) {
            return Err(Invalid::Pins.into());
        }
        Ok(())
    }
    /// Mask and acknowledge both sources before changing pin ownership.
    /// Keep the parent masked, synchronize independent GPIO handlers
    /// and discard queued work before detaching or recovering the link.
    pub fn mask<G: Interrupt<Pin = P, Error: BusError> + ?Sized>(&self, g: &mut G) -> Result<()> {
        self.check()?;
        for p in [Some(self.data), self.pidle].into_iter().flatten() {
            g.mask(p.pin).map_err(gpio)?;
            g.take_irq(p.pin).map_err(gpio)?;
        }
        Ok(())
    }
}
impl<P: Copy> IrqHandle<P> {
    /// Mask, acknowledge and sample just the data line. PIDLE can still
    /// change while the worker drains pending packets.
    pub fn mask_data<G: Interrupt<Pin = P, Error: BusError> + ?Sized>(
        &self,
        g: &mut G,
    ) -> Result<Option<Event>> {
        Ok(self
            .data
            .mask_level(g)
            .map_err(gpio)?
            .then_some(Event::Ready))
    }
    /// Read only the triggering input. An unasserted data line is spurious.
    pub fn take_irq<G: Gpio<Pin = P, Error: BusError> + ?Sized>(
        &self,
        g: &G,
        source: Source,
    ) -> Result<Option<Event>> {
        self.sample(source, |pin| g.get(pin))
    }
    /// Sample an interrupt-side GPIO read handle while the worker
    /// owns the GPIO bank. Return the raw physical level in `level`.
    pub fn sample<E: BusError>(
        &self,
        source: Source,
        level: impl FnOnce(P) -> core::result::Result<bool, E>,
    ) -> Result<Option<Event>> {
        let line = match source {
            Source::Data => self.data,
            Source::Idle => self.pidle.ok_or(Invalid::Pins)?,
        };
        let active = line.invert_if_needed(level(line.pin).map_err(gpio)?);
        Ok(match source {
            Source::Data => active.then_some(Event::Ready),
            Source::Idle => Some(Event::Active(active)),
        })
    }
}
impl Controller {
    /// Prepare pre-muxed GPIO pins with the parent interrupt masked.
    /// The worker owns the reset pin and must be permitted to deassert it.
    /// The pin controller supplies bias and drive settings.
    pub fn configure<G: Direction<Pin: Eq, Error: BusError> + Interrupt + ?Sized>(
        &self,
        g: &mut G,
        lines: IrqHandle<G::Pin>,
        reset: Line<G::Pin>,
    ) -> Result<()> {
        if !matches!(self.state, State::Attached | State::Stopped) {
            return Err(Invalid::State.into());
        }
        if self.irq_driven
            || lines.data.pin == reset.pin
            || lines.pidle.is_some_and(|p| p.pin == reset.pin)
        {
            return Err(Invalid::Pins.into());
        }
        lines.mask(g)?;
        lines.data.set_direction(g, None).map_err(gpio)?;
        if let Some(idle) = lines.pidle {
            idle.set_direction(g, None).map_err(gpio)?;
        }
        reset.set_direction(g, Some(false)).map_err(gpio)
    }
    /// Enable both PIDLE edges when present. Sample the live state
    /// immediately. Call after startup, before binding a session.
    pub fn arm_pidle<G: Interrupt<Pin: Eq, Error: BusError> + ?Sized>(
        &mut self,
        g: &mut G,
        lines: IrqHandle<G::Pin>,
    ) -> Result<()> {
        self.check()?;
        lines.check()?;
        if let Some(p) = lines.pidle {
            g.interrupt(p.pin, Trigger::Both).map_err(gpio)?;
            self.pidle(p.read(g).map_err(gpio)?);
        }
        Ok(())
    }
    /// Re-enable data interrupts with the parent masked and independent
    /// read/ack handlers synchronized. [`Level::Pending`] means the
    /// GPIO is masked again. Drain and repeat before enabling the parent.
    /// On error, keep the parent masked and retry [`IrqHandle::mask`].
    pub fn arm_data<G: Interrupt<Pin: Eq, Error: BusError> + ?Sized>(
        &mut self,
        g: &mut G,
        lines: IrqHandle<G::Pin>,
        mode: Mode,
    ) -> Result<Level> {
        self.check()?;
        lines.check()?;
        let p = lines.data;
        let result = match mode {
            Mode::Level => p.arm_level(g, true).map_err(gpio)?,
            Mode::Rising => {
                g.interrupt(p.pin, p.trigger(Trigger::Rising))
                    .map_err(gpio)?;
                if p.read(g).map_err(gpio)? {
                    g.mask(p.pin).map_err(gpio)?;
                    g.take_irq(p.pin).map_err(gpio)?;
                    Level::Pending
                } else {
                    Level::Armed
                }
            }
        };
        self.pending = result == Level::Pending;
        Ok(result)
    }
    /// Record an IRQ on the serialized worker. Keep a wake event latched
    /// until the line has been sampled again after resume.
    pub fn on_irq(&mut self, event: Event) -> Result<()> {
        if !matches!(self.state, State::Running | State::Suspended) || self.must_reset() {
            return Err(Invalid::State.into());
        }
        match event {
            Event::Ready => self.pending = true,
            Event::Active(active) => self.pidle(active),
        }
        Ok(())
    }
    /// Last sampled data level or latched interrupt.
    pub const fn pending(&self) -> bool {
        self.pending
    }
    fn levels<G: Gpio<Error: BusError> + ?Sized>(
        &mut self,
        g: &G,
        lines: IrqHandle<G::Pin>,
    ) -> Result<bool> {
        if let Some(line) = lines.pidle {
            self.pidle(line.read(g).map_err(gpio)?);
        }
        self.pending = lines.data.read(g).map_err(gpio)?;
        Ok(self.pending)
    }
    /// Sample the live level after servicing one packet. If true,
    /// keep the IRQ masked and schedule another receive.
    pub fn resample<G: Gpio<Error: BusError> + ?Sized>(
        &mut self,
        g: &G,
        lines: IrqHandle<G::Pin>,
    ) -> Result<bool> {
        self.check()?;
        self.levels(g, lines)
    }
    /// Enter wake-only mode without powering the controller down.
    /// Arm the wake source before this call. Drain pending data first.
    pub fn suspend<G: Gpio<Error: BusError> + ?Sized>(
        &mut self,
        g: &G,
        h: &(impl Diag + ?Sized),
        lines: IrqHandle<G::Pin>,
    ) -> Result<()> {
        if self.resample(g, lines)? {
            return Err(Invalid::Pending.into());
        }
        enter(h, &mut self.state, State::Suspended);
        Ok(())
    }
    /// Restore a suspended worker and report pending receive work.
    pub fn resume<G: Gpio<Error: BusError> + ?Sized>(
        &mut self,
        g: &G,
        h: &(impl Diag + ?Sized),
        lines: IrqHandle<G::Pin>,
    ) -> Result<bool> {
        if self.state != State::Suspended || self.must_reset() {
            return Err(Invalid::State.into());
        }
        let ready = self.levels(g, lines)?;
        enter(h, &mut self.state, State::Running);
        Ok(ready)
    }
}
