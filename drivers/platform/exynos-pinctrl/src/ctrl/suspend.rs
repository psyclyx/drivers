//! Group retention for system sleep. The parent interrupt controller must
//! be quiescent until the caller has sampled wake reasons and resumed the
//! bank. No step clears a pending edge.

use super::{
    Controller, Group, Invalid, Pin, Result, Unsupported, eint, pad, read, shared, update,
};
use crate::regs::{CON, CON_PDN, DAT, DRV, ECON, EFLTCON, EMASK, EPEND, PUD, PUD_PDN};
use hw::{Barrier, Diag, Fence, Mmio, Reg, lifecycle::enter};

/// Controller lifecycle.
#[derive(Debug, Copy, Clone, PartialEq, Eq)]
pub enum State {
    /// No saved image in use.
    Running,
    /// Image complete, wake filters changing.
    Arming,
    /// Ready to remove switchable power.
    Suspended,
    /// Resume in progress with the original image intact.
    Restoring,
}
hw::staged! {
    State {
        Running => Running,
        Arming => Handoff,
        Suspended => Stopped,
        Restoring => Handoff,
    }
}

/// Scratch for a single hardware bank. Provision [Group::bank_count] entries.
#[derive(Default, Clone, Copy)]
pub struct Image {
    pads: [u32; 6],
    sense: u32,
    filters: [u32; 2],
    mask: u32,
}

// Restore the output latch and pad controls before selecting the function.
const PADS: [Reg<u32>; 6] = [DAT, PUD, DRV, PUD_PDN, CON_PDN, CON];

fn filters(p: Pin) -> impl Iterator<Item = (Reg<u32>, u32)> {
    let (word, _) = p.filter();
    let width = p.bank_width();
    (0..width.div_ceil(4)).map(move |n| {
        let lanes = (width - 4 * n).min(4);
        (EFLTCON.at(word + usize::from(n), 4), lane_mask(lanes))
    })
}

pub(crate) const fn lane_mask(lanes: u8) -> u32 {
    u32::MAX >> (8 * (4 - lanes))
}

// One-bit interrupt masks, two-bit sleep functions and four-bit
// configuration fields. All banks expose between one and eight pins.
pub(crate) const fn bank_masks(width: u8) -> (u32, u32, u32) {
    (
        (1 << width) - 1,
        (1 << (2 * width)) - 1,
        u32::MAX >> (32 - 4 * width),
    )
}

impl Image {
    fn capture(&mut self, m: &impl Mmio, p: Pin) -> Result<()> {
        for (v, (r, _)) in self.filters.iter_mut().zip(filters(p)) {
            *v = shared(m, r, p)?;
        }
        if !p.wake_bank() {
            self.sense = shared(m, eint(ECON, p), p)?;
            self.mask = read(m, eint(EMASK, p))?;
            if p.group().has_sleep() {
                for (v, r) in self.pads.iter_mut().zip(PADS) {
                    *v = shared(m, pad(r, p), p)?;
                }
            }
        }
        Ok(())
    }

    fn restore(
        &self,
        m: &impl Mmio,
        h: &(impl Barrier + ?Sized),
        p: Pin,
        check: &[Pin],
    ) -> Result<()> {
        let (pins, sleep, nibbles) = bank_masks(p.bank_width());
        if !p.wake_bank() {
            update(m, eint(EMASK, p), p, pins, pins)?;
            update(m, eint(ECON, p), p, nibbles, self.sense)?;
            if p.group().has_sleep() {
                for (r, v) in PADS.into_iter().zip(self.pads) {
                    if r.offset == DAT.offset {
                        // DAT is a latch preload while CON still selects input.
                        m.write(pad(r, p), v);
                    } else {
                        let mask = if r.offset == CON_PDN.offset {
                            sleep
                        } else {
                            nibbles
                        };
                        update(m, pad(r, p), p, mask, v)?;
                    }
                }
            }
        }
        let outputs = check
            .iter()
            .filter(|q| q.bank() == p.bank())
            .fold(0u32, |mask, q| mask | (1 << q.bit()));
        if outputs != 0 {
            let [data, ..] = self.pads;
            super::verify(m, pad(DAT, p), p, outputs, data)?;
        }
        for (v, (r, lanes)) in self.filters.into_iter().zip(filters(p)) {
            update(m, r, p, lanes, v)?;
        }
        if !p.wake_bank() {
            h.fence(Fence::Full);
            update(m, eint(EMASK, p), p, pins, self.mask)?;
        }
        Ok(())
    }
}

/// Exclusive use of one register window across a system sleep transition.
/// Keep the session and scratch alive if an operation must be retried.
#[must_use]
pub struct Retention<'a, M> {
    ctrl: &'a mut Controller<M>,
    banks: &'a mut [Image],
    state: State,
}

impl<'a, M: Mmio> Retention<'a, M> {
    /// Reserve caller storage without touching the controller. GSA groups
    /// have no AP suspend callback.
    pub fn new(ctrl: &'a mut Controller<M>, storage: &'a mut [Image]) -> Result<Self> {
        let group = ctrl.group();
        if matches!(
            group,
            Group::Gsacore0 | Group::Gsacore1 | Group::Gsacore2 | Group::Gsacore3 | Group::Gsactrl
        ) {
            return Err(Unsupported::Sleep.into());
        }
        let banks = storage
            .get_mut(..usize::from(group.bank_count()))
            .ok_or(Invalid::Storage)?;
        Ok(Self {
            ctrl,
            banks,
            state: State::Running,
        })
    }

    /// Whether the original image must still be restored.
    pub const fn state(&self) -> State {
        self.state
    }

    fn finish(&mut self, h: &(impl Barrier + Diag + ?Sized), to: State) -> Result<()> {
        h.fence(Fence::Full);
        read(&self.ctrl.regs, DAT)?;
        enter(h, &mut self.state, to);
        Ok(())
    }

    /// Capture all switchable banks and select analog filtering on wake
    /// EINTs. On failure in [State::Arming], call [Self::resume] to undo.
    pub fn suspend(&mut self, h: &(impl Barrier + Diag + ?Sized)) -> Result<()> {
        if self.state != State::Running {
            return Err(Invalid::State.into());
        }
        let group = self.ctrl.group;
        let m = &self.ctrl.regs;
        for (bank, image) in self.banks.iter_mut().enumerate() {
            image.capture(m, group.pin(bank as u8, 0)?)?;
        }
        enter(h, &mut self.state, State::Arming);
        for bank in 0..group.bank_count() {
            let p = group.pin(bank, 0)?;
            if p.wake_bank() {
                for (r, lanes) in filters(p) {
                    update(m, r, p, lanes, 0x8080_8080)?;
                }
            }
        }
        self.finish(h, State::Suspended)
    }

    /// Sample unmasked wake sources before normal IRQ dispatch. Pass
    /// the active-high mask read back from the PMU. Custom lines have
    /// no representation in these 96 bits.
    pub fn pending(&self, masked: [u32; 3]) -> Result<[u32; 3]> {
        if self.state != State::Suspended {
            return Err(Invalid::State.into());
        }
        let mut wake = [0; 3];
        let group = self.ctrl.group;
        for bank in 0..group.bank_count() {
            let p = group.pin(bank, 0)?;
            if let Some(first @ 0..96) = p.wake() {
                let bits = read(&self.ctrl.regs, eint(EPEND, p))?;
                merge(&mut wake, first, p.bank_width(), bits);
            }
        }
        for (bits, mask) in wake.iter_mut().zip(masked) {
            *bits &= !mask;
        }
        Ok(wake)
    }

    /// Restore after power and clocks are stable. Also undoes a failed
    /// handoff. Can be retried after an interrupted restore.
    pub fn resume(&mut self, h: &(impl Barrier + Diag + ?Sized)) -> Result<()> {
        self.resume_checked(h, &[])
    }
    /// Resume and verify selected push-pull outputs after selecting their
    /// function, before restoring that bank's interrupt mask. Each pin
    /// must have been an output in the saved image and support immediate
    /// readback. Omit open-drain or slow-settling pins. Retry with the
    /// same list on readback error while the parent remains quiesced.
    pub fn resume_checked(
        &mut self,
        h: &(impl Barrier + Diag + ?Sized),
        check: &[Pin],
    ) -> Result<()> {
        if self.state == State::Running {
            return Err(Invalid::State.into());
        }
        for &pin in check {
            pin.check(self.ctrl.group)?;
            if pin.wake_bank() || !pin.group().has_sleep() {
                return Err(Unsupported::Sleep.into());
            }
            let [.., mux] = self.banks[usize::from(pin.bank())].pads;
            if (mux >> (4 * pin.bit())) & 15 != 1 {
                return Err(Invalid::State.into());
            }
        }
        if self.state != State::Restoring {
            enter(h, &mut self.state, State::Restoring);
        }
        let group = self.ctrl.group;
        for (bank, image) in self.banks.iter().enumerate() {
            image.restore(&self.ctrl.regs, h, group.pin(bank as u8, 0)?, check)?;
        }
        self.finish(h, State::Running)
    }
}

// gpa7 contains EINT26 through EINT33.
pub(crate) fn merge(wake: &mut [u32; 3], first: u8, width: u8, bits: u32) {
    for bit in 0..width {
        let n = first + bit;
        if n < 96 && bits & (1 << bit) != 0 {
            wake[usize::from(n / 32)] |= 1 << (n % 32);
        }
    }
}
