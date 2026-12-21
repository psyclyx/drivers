//! Exclusive TGU activation and rising-edge reports.
use crate::{
    Fault, Invalid, Program, Result, Unsupported,
    error::access,
    regs::{COUNTER0_STATUS, ENABLE, TGU_CONTROL, TGU_STATUS, TIMER0_STATUS},
};
use coresight::{Component, checked, read, verify_claim};
use hw::{AmbaId, Barrier, Diag, Mmio, lifecycle::enter};

/// Controller lifecycle.
#[derive(Debug, Copy, Clone, PartialEq, Eq)]
pub enum State {
    /// Ready for identification.
    Attached,
    /// Checking ownership and transferring configuration.
    Starting,
    /// Enabled with an installed image.
    Running,
    /// Image retained with hardware released.
    Suspended,
    /// Synchronize handlers and retry stop.
    Failed,
    /// Trace output disabled and ownership released.
    Stopped,
}
hw::staged! {
    State {
        Attached => Attached,
        Starting => Handoff,
        Running => Running,
        Suspended => Configured,
        Failed => Failed,
        Stopped => Stopped,
    }
}
/// Live status words sampled in order, without freezing the timer.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Status {
    /// Trigger sequencer state.
    pub trigger: u32,
    /// Timer zero.
    pub timer: u32,
    /// Counter zero.
    pub counter: u32,
}

fn snapshot(m: &impl Mmio) -> Result<Status> {
    verify_claim(m).map_err(access)?;
    if read(m, TGU_CONTROL).map_err(access)? & ENABLE == 0 {
        return Err(Fault::Inactive.into());
    }
    let s = Status {
        trigger: m.read(TGU_STATUS),
        timer: m.read(TIMER0_STATUS),
        counter: m.read(COUNTER0_STATUS),
    };
    verify_claim(m).map_err(access)?;
    Ok(s)
}
/// Captured edge for delivery to the controller.
#[derive(Debug, Eq, PartialEq)]
pub struct Irq {
    generation: u64,
    line: u8,
    status: Status,
}
impl Irq {
    fn consume(self) -> (u64, u8, Status) {
        (self.generation, self.line, self.status)
    }
}
/// Cloneable view of one rising-edge input.
#[derive(Clone)]
pub struct IrqHandle<M> {
    m: M,
    line: u8,
    generation: u64,
}
impl<M: Mmio> IrqHandle<M> {
    /// Called after an edge on the bound line. linux: tgu_irq_handler.
    /// Acknowledge at the interrupt controller. There is no TGU clear.
    pub fn take_irq(&self) -> Result<Irq> {
        Ok(Irq {
            line: self.line,
            generation: self.generation,
            status: snapshot(&self.m)?,
        })
    }
}
/// A single AMBA trigger sequencer and its caller-owned program.
pub struct Controller<'a, M> {
    block: Component<M>,
    identity: Option<AmbaId>,
    state: State,
    program: &'a Program,
    owned: bool,
    generation: u64,
}
impl<'a, M: Mmio> Controller<'a, M> {
    /// Attach with automatic AMBA ID discovery.
    pub fn new(m: M, program: &'a Program) -> Self {
        Self::with_identity(m, program, None)
    }
    /// Attach using an optional firmware-provided PrimeCell peripheral ID.
    pub fn with_identity(m: M, program: &'a Program, identity: Option<AmbaId>) -> Self {
        Self {
            block: Component::new(m),
            identity,
            state: State::Attached,
            program,
            owned: false,
            generation: 0,
        }
    }
    /// Controller stage.
    pub const fn state(&self) -> State {
        self.state
    }
    /// Check the AMBA part number. linux: tgu_ids.
    pub fn identify(&self) -> Result<AmbaId> {
        let id = match self.identity {
            Some(id) => id,
            None => AmbaId::identify(self.block.regs())?,
        };
        if !id.matches(0x0003_b999, 0x0003_ffff) {
            return Err(Unsupported::Identity.into());
        }
        Ok(id)
    }
    /// Replace the caller-owned program while stopped.
    pub fn configure(&mut self, program: &'a Program) -> Result<()> {
        if !matches!(self.state, State::Attached | State::Stopped) {
            return Err(Invalid::State.into());
        }
        self.program = program;
        Ok(())
    }
    /// Claim an idle instance and enable the complete program.
    pub fn start(&mut self, h: &(impl Barrier + Diag + ?Sized)) -> Result<()> {
        if !matches!(self.state, State::Attached | State::Stopped) {
            return Err(Invalid::State.into());
        }
        self.activate(h)
    }
    /// Restore the same image after power loss.
    pub fn resume(&mut self, h: &(impl Barrier + Diag + ?Sized)) -> Result<()> {
        if self.state != State::Suspended {
            return Err(Invalid::State.into());
        }
        self.activate(h)
    }
    fn activate(&mut self, h: &(impl Barrier + Diag + ?Sized)) -> Result<()> {
        enter(h, &mut self.state, State::Starting);
        let r = (|| {
            self.identify()?;
            self.block.claim(h).map_err(access)?;
            let g = self.block.access(h).map_err(access)?;
            let m = g.regs();
            if read(m, TGU_CONTROL).map_err(access)? & ENABLE != 0 {
                return Err(Fault::Busy.into());
            }
            checked(m, TGU_CONTROL, 0, ENABLE).map_err(access)?;
            self.program.visit(|reg, v| {
                m.write(reg, v);
                if m.read(reg) != v {
                    g.verify().map_err(access)?;
                    return Err(crate::Error::from(Fault::Write(reg.offset)));
                }
                Ok(())
            })?;
            g.verify().map_err(access)?;
            self.owned = true;
            checked(m, TGU_CONTROL, ENABLE, ENABLE).map_err(access)?;
            g.verify().map_err(access)?;
            self.generation = self.generation.wrapping_add(1);
            Ok(())
        })();
        enter(
            h,
            &mut self.state,
            if r.is_ok() {
                State::Running
            } else {
                State::Failed
            },
        );
        r
    }
    fn active(&self) -> Result<()> {
        if self.state != State::Running {
            return Err(Invalid::State.into());
        }
        Ok(())
    }
    /// Return the live status independently of interrupt wiring.
    pub fn status(&self) -> Result<Status> {
        self.active()?;
        snapshot(self.block.regs())
    }
    /// Bind one interrupt handler to this activation.
    pub fn irq_handle(&self, line: u8) -> Result<IrqHandle<M>>
    where
        M: Clone,
    {
        self.active()?;
        if line >= self.program.limits().lines {
            return Err(Invalid::Line(line).into());
        }
        Ok(IrqHandle {
            m: self.block.regs().clone(),
            line,
            generation: self.generation,
        })
    }
    /// Consume an edge once. Reject events collected before a restart.
    pub fn on_irq(&mut self, irq: Irq) -> Result<(u8, Status)> {
        self.active()?;
        let (generation, line, status) = irq.consume();
        if generation != self.generation || line >= self.program.limits().lines {
            return Err(Invalid::Stale.into());
        }
        Ok((line, status))
    }
    /// Release hardware while retaining the image for resume.
    pub fn suspend(&mut self, h: &(impl Barrier + Diag + ?Sized)) -> Result<()> {
        self.active()?;
        self.close(h, State::Suspended)
    }
    /// Disable and release the unit. Retry if the claim could not be cleared.
    pub fn stop(&mut self, h: &(impl Barrier + Diag + ?Sized)) -> Result<()> {
        self.close(h, State::Stopped)
    }
    fn close(&mut self, h: &(impl Barrier + Diag + ?Sized), next: State) -> Result<()> {
        let r = (|| {
            if self.owned {
                let g = self.block.access(h).map_err(access)?;
                checked(g.regs(), TGU_CONTROL, 0, ENABLE).map_err(access)?;
                g.verify().map_err(access)?;
                self.owned = false;
            }
            self.block.release(h).map_err(access)
        })();
        enter(
            h,
            &mut self.state,
            if r.is_ok() { next } else { State::Failed },
        );
        r
    }
}
