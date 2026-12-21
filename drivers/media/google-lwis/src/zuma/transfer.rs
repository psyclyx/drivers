//! Common LWIS transaction ownership for capture and processing.
//!
//! linux: lwis_transaction.c, lwis_io_entry.c, lwis_interrupt.c.
//! The caller drains hard handlers before rearming any frame.
use crate::{
    Controller, Entry, Error, Invalid, Progress, Register, Response, Result, State as Bus, Width,
    irq,
};
use hw::{Barrier, Clock, Diag, Hal, Mmio, lifecycle::enter};

#[cfg(kani)]
mod proofs;

#[cfg(test)]
mod tests {
    use super::{Family, Frame};
    use proptest::prelude::*;

    proptest! {
        #[test]
        fn frame_generations_never_repeat(
            serial in prop_oneof![any::<u64>(),Just(u64::MAX)],
            owner in any::<u16>(),
            channels in any::<u32>()
        ) {
            let old = Frame(serial, owner, Family::Capture(channels));
            let expected = u64::try_from(u128::from(serial) + 1).ok();
            prop_assert_eq!(old.next().ok(),expected.map(|n| Frame(n,owner,old.2)));
        }
    }
}

#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub(super) enum Family {
    Capture(u32),
    Bayer(u8),
    Phase(u8),
    Gse,
    Align,
    Merge,
}

/// A completed frame. Scope the serial to the originating owner.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct Frame(u64, u16, Family);
impl Frame {
    /// Monotonic submission serial. Aborted operations consume a serial.
    #[must_use]
    pub const fn serial(self) -> u64 {
        self.0
    }

    pub(super) fn next(self) -> Result<Self> {
        Ok(Self(
            self.0.checked_add(1).ok_or(Invalid::Lease)?,
            self.1,
            self.2,
        ))
    }
}
/// Acknowledged terminal condition for all enrolled channels.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum Completion {
    /// Frame data is available for reading or exchange.
    Frame(Frame),
    /// An abort retired DMA. The payload is invalid.
    Aborted,
}
/// Core ownership and DMA transaction state.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum State {
    /// Bindings checked, no register access.
    Attached,
    /// Interrupts configured. No pending transfer.
    Ready,
    /// Waiting for both frame and DMA completion.
    Active,
    /// Waiting for all abort acknowledgements.
    Aborting,
    /// Interrupt tree disabled.
    Stopped,
    /// Retain all pending mappings until externally quiesced.
    Failed,
}
hw::staged! {State{
    Attached=>Attached,Ready=>Configured,Active=>Running,Aborting=>Running,
    Stopped=>Stopped,Failed=>Failed,
}}

pub(super) struct Session<'a, M, const N: usize> {
    pub(super) io: Controller<'a, M, N>,
    pub(super) state: State,
    pub(super) frame: Frame,
    pub(super) completed: Option<Frame>,
}

impl<'a, M: Mmio, const N: usize> Session<'a, M, N> {
    pub(super) fn new(io: Controller<'a, M, N>, family: Family) -> Result<Self> {
        if io.state() != Bus::Attached {
            return Err(Invalid::State.into());
        }
        let owner = io.config().owner;
        Ok(Self {
            io,
            state: State::Attached,
            frame: Frame(0, owner, family),
            completed: None,
        })
    }
    pub(super) fn expect(&self, state: State) -> Result<()> {
        if self.io.state() == Bus::Gone {
            return Err(Error::Gone);
        }
        if self.state != state {
            return Err(Invalid::State.into());
        }
        self.io.live()
    }
    pub(super) fn fail(&mut self, h: &(impl Diag + ?Sized), e: Error) -> Error {
        enter(h, &mut self.state, State::Failed);
        self.io.fault(h, e)
    }
    /// Clear stale status and enable the selected leaves and summary
    /// bits. Keep external producers stopped through configuration.
    pub(super) fn start(&mut self, h: &(impl Diag + ?Sized)) -> Result<()> {
        if !matches!(self.state, State::Attached | State::Stopped) {
            return Err(Invalid::State.into());
        }
        self.io
            .start(h)
            .and_then(|()| self.io.exclusive(h, true))
            .map_err(|e| self.fail(h, e))?;
        enter(h, &mut self.state, State::Ready);
        Ok(())
    }
    /// Execute an authorized setup program while no buffer is published.
    /// The program must leave the paths quiescent. Put all DMA triggers
    /// in the submitted trigger. On cancellation, reconcile with [Self::cancel_setup].
    pub(super) async fn configure(
        &mut self,
        h: &(impl Hal + ?Sized),
        entries: &[Entry<'_>],
        out: &mut Response<'_>,
    ) -> Result<Progress> {
        self.expect(State::Ready)?;
        let result = self.io.execute(h, entries, out).await;
        if self.io.state() != Bus::Running {
            enter(h, &mut self.state, State::Failed);
        }
        result
    }
    /// Abandon the software continuation after cancelling [Self::configure].
    /// Check the returned prefix before reconfiguring any partially
    /// programmed hardware.
    pub(super) fn cancel_setup(&mut self, h: &(impl Diag + Barrier + ?Sized)) -> Result<Progress> {
        if self.state != State::Ready {
            return Err(Invalid::State.into());
        }
        self.io.abort(h)
    }

    fn trigger(&self, entries: &[Entry<'_>], protected: impl Fn(Register) -> bool) -> Result<()> {
        let mut writes = false;
        for &entry in entries {
            let reg = match entry {
                Entry::Write(reg, _) => reg,
                Entry::Modify(c) if c.mask != 0 => c.reg,
                Entry::Assert(_) | Entry::Ignore => continue,
                _ => return Err(Invalid::Trigger.into()),
            };
            if crate::regs::block(&self.io.blocks, reg.block)?.width() != Width::W32
                || reg.width != Width::W32
                || !reg.offset.is_multiple_of(4)
                || protected(reg)
            {
                return Err(Invalid::Trigger.into());
            }
            writes = true;
        }
        if !writes {
            return Err(Invalid::Trigger.into());
        }
        Ok(())
    }

    pub(super) fn begin(
        &mut self,
        h: &(impl Diag + ?Sized),
        state: State,
        program: &[Entry<'_>],
        prefix: usize,
        protected: impl Fn(Register) -> bool,
    ) -> Result<()> {
        self.io.live()?;
        let next = self.frame.next()?;
        self.trigger(program.get(prefix..).ok_or(Invalid::Storage)?, protected)?;
        self.io.preflight(program, &Response::empty(), &(), true)?;
        irq::drain(&self.io.blocks, self.io.cfg.banks).map_err(|e| self.fail(h, e))?;
        self.completed = None;
        self.frame = next;
        enter(h, &mut self.state, state);
        Ok(())
    }

    pub(super) fn launch(
        &mut self,
        h: &(impl Clock + Barrier + Diag + ?Sized),
        program: &[Entry<'_>],
    ) -> Result<()> {
        self.io
            .execute_now(h, program, &mut Response::empty())
            .map_err(|e| self.fail(h, e))?;
        Ok(())
    }

    pub(super) fn receiving(&self) -> Result<()> {
        self.io.live()?;
        if !matches!(self.state, State::Active | State::Aborting) {
            return Err(Invalid::State.into());
        }
        Ok(())
    }

    pub(super) fn retire(&mut self, h: &(impl Diag + ?Sized)) -> Completion {
        let result = if self.state == State::Aborting {
            Completion::Aborted
        } else {
            self.completed = Some(self.frame);
            Completion::Frame(self.frame)
        };
        enter(h, &mut self.state, State::Ready);
        result
    }
    /// Disable delivery and release interrupt ownership. Drain the hard
    /// handler and stop the producer before calling.
    pub(super) fn stop(&mut self, h: &(impl Diag + ?Sized)) -> Result<()> {
        self.expect(State::Ready)?;
        self.completed = None;
        self.io
            .exclusive(h, false)
            .and_then(|()| self.io.stop(h))
            .map_err(|e| self.fail(h, e))?;
        enter(h, &mut self.state, State::Stopped);
        Ok(())
    }
    /// Discard all frame data **after external reset or isolation has
    /// synchronously stopped all bus masters**. The physical reset is
    /// the caller's responsibility. No completion inference is made
    /// from a timeout, failed command, or loss of the register window.
    pub(super) fn after_reset(&mut self, h: &(impl Diag + Barrier + ?Sized)) -> Result<()> {
        self.completed = None;
        enter(h, &mut self.state, State::Failed);
        match self.io.state() {
            Bus::Gone => return Err(Error::Gone),
            Bus::Executing => {
                self.io.abort(h)?;
            }
            Bus::Failed => self.io.recover(h)?,
            Bus::Enabling => return Err(Invalid::State.into()),
            Bus::Running | Bus::Attached | Bus::Stopped => {}
        }
        if self.io.state() == Bus::Running {
            self.io.exclusive(h, false)?;
        }
        self.io.stop(h)?;
        enter(h, &mut self.state, State::Stopped);
        Ok(())
    }
}
