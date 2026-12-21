//! Work normally dispatched on two delayed work queues per decimator.
//! linux: tx_macro_tx_hpf_corner_freq_callback, tx_macro_mute_update_callback
//! and their VA counterparts.
use super::{Capture, Corner, Input, Paths};
use crate::{Controller, Error, Invalid, Result, Timeouts, Windows};
use hw::{Clock, Instant, Mmio, time::us};
/// Pending work across all capture routes.
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq)]
pub struct Progress {
    /// Earliest time to run [`Controller::advance`] again.
    pub deadline: Option<Instant>,
    /// Bit n requests release of the ADC feeding SoundWire source n.
    pub release_holds: u16,
}

impl Progress {
    fn schedule(&mut self, t: Instant) {
        self.deadline = Some(self.deadline.map_or(t, |prev| prev.min(t)));
    }
    /// True once all startup operations have completed.
    pub const fn settled(self) -> bool {
        self.deadline.is_none() && self.release_holds == 0
    }
}
#[derive(Clone, Copy, PartialEq, Eq)]
pub(super) enum Phase {
    Corner(Instant),
    Hold,
    Gate(Instant),
    Ready,
}
#[derive(Clone, Copy)]
pub(super) struct Active {
    pub(super) settings: Capture,
    pub(super) phase: Phase,
    unmute: Option<Instant>,
}
impl Active {
    pub(super) fn new(t: Timeouts, settings: Capture, now: Instant) -> Self {
        let phase = if settings.corner != Corner::Hz150 || settings.hold {
            Phase::Corner(now + t.corner)
        } else {
            Phase::Ready
        };
        let mute = if settings.input.wire() {
            t.analog
        } else {
            t.dmic
        };
        Self {
            settings,
            phase,
            unmute: Some(now + mute),
        }
    }
    fn channel(self) -> u16 {
        match self.settings.input {
            Input::SoundWire(n) => 1 << n,
            Input::Dmic(_) => 0,
        }
    }
    fn toggle<M: Mmio, H: Clock + ?Sized>(
        &mut self,
        io: &Windows<M>,
        t: Timeouts,
        h: &H,
    ) -> Result<()> {
        let c = self.settings;
        let r = c.path.regs();
        io.set(r.cfg, 0x60, (c.corner as u8) << 5)?;
        let pulse = if c.input.wire() {
            io.set(r.gate, 3, 2)?;
            // linux: tx_macro_tx_hpf_corner_freq_callback. Rate codes
            // outside the 8 through 192 kHz table use 125 microseconds.
            us(if c.rate > 192_000 {
                125
            } else {
                1_000_000 / u64::from(c.rate)
            })
        } else {
            io.bits(r.gate, 2, true)?;
            t.gate
        };
        self.phase = Phase::Gate(h.now() + pulse);
        Ok(())
    }
    fn advance<M: Mmio, H: Clock + ?Sized>(
        &mut self,
        io: &Windows<M>,
        t: Timeouts,
        h: &H,
    ) -> Result<()> {
        let now = h.now();
        let r = self.settings.path.regs();
        if self.unmute.is_some_and(|at| at <= now) {
            io.bits(r.control, 0x10, false)?;
            self.unmute = None;
        }
        match self.phase {
            Phase::Corner(at) if at <= now => {
                if self.settings.hold {
                    self.phase = Phase::Hold;
                } else {
                    self.toggle(io, t, h)?;
                }
            }
            Phase::Gate(at) if at <= now => {
                io.set(r.gate, 3, 1)?;
                self.phase = Phase::Ready;
            }
            _ => {}
        }
        Ok(())
    }
}
impl Paths {
    pub(super) fn progress(&self) -> Progress {
        let mut p = Progress::default();
        for a in self.slots.iter().flatten() {
            if let Some(t) = a.unmute {
                p.schedule(t);
            }
            match a.phase {
                Phase::Corner(t) | Phase::Gate(t) => p.schedule(t),
                Phase::Hold => p.release_holds |= a.channel(),
                Phase::Ready => {}
            }
        }
        p
    }
}
impl<M: Mmio> Controller<M> {
    /// Inspect outstanding work without touching the codec.
    pub fn progress(&self) -> Progress {
        self.capture.progress()
    }
    /// Perform due mute and high-pass transitions. No waits. Service
    /// pending ADC holds before acknowledging them on this controller.
    pub fn advance<H: Clock + ?Sized>(&mut self, h: &H) -> Result<Progress> {
        self.running()?;
        for a in self.capture.slots.iter_mut().flatten() {
            a.advance(&self.io, self.cfg.timeouts, h)?;
        }
        Ok(self.progress())
    }
    /// Commit hold releases for a nonempty subset of the pending
    /// zero-based SoundWire input mask. Start each high-pass gate pulse
    /// only after the upstream codec has cleared the hold.
    pub fn acknowledge_hold<H: Clock + ?Sized>(
        &mut self,
        h: &H,
        channels: u16,
    ) -> Result<Progress> {
        self.running()?;
        if channels == 0 || channels & !self.progress().release_holds != 0 {
            return Err(Error::Invalid(Invalid::Hold));
        }
        for a in self.capture.slots.iter_mut().flatten() {
            if a.phase == Phase::Hold && channels & a.channel() != 0 {
                a.toggle(&self.io, self.cfg.timeouts, h)?;
            }
        }
        Ok(self.progress())
    }
}
