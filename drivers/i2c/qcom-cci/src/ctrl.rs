//! Controller-wide state and per-master clock and reset sequencing.
//! Linux `cci_reset`, `cci_init`, `cci_halt` and `cam_cci_flush_queue`.

use crate::queue::Transfer;
use crate::{Error, Fault, Invalid, Master, Result, Revision, Status, Timing, Wait, regs as r};
use hw::{
    Bound, Diag, Field, Mmio, Reg, Sleep, ignore, lifecycle,
    time::{ms, us},
    wait,
};

/// Hardware acknowledgement deadlines.
#[derive(Debug, Clone, Copy)]
pub struct Timeouts {
    /// Reset acknowledgement.
    pub reset: Bound,
    /// HALT acknowledgement.
    pub halt: Bound,
    /// Time to a report, read completion or next FIFO watermark.
    pub transfer: Bound,
}

impl Timeouts {
    /// Mainline CCI_TIMEOUT for reset/halt and camera CCI_TIMEOUT for
    /// queues. Polling replaces completion objects.
    pub const LINUX: Self = Self {
        reset: Bound::new(ms(100), us(10)),
        halt: Bound::new(ms(100), us(10)),
        transfer: Bound::new(ms(1500), us(10)),
    };
}

/// Hardware retry limit in SET_PARAM.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct Retries {
    /// Retries on target NACK, 0..3.
    pub nack: u8,
}
impl Retries {
    /// Camera CCI_I2C_READ_MAX_RETRIES.
    pub const LINUX: Self = Self { nack: 3 };
}

/// CCI source and the timings of the wired masters.
#[derive(Debug, Clone, Copy)]
pub struct Config {
    /// Input clock, used for the device's WAIT commands.
    pub source_hz: u32,
    /// Enabled masters in hardware order.
    pub masters: [Option<Timing>; 2],
    /// Hardware retry budget.
    pub retries: Retries,
    /// Polling bounds.
    pub timeouts: Timeouts,
}

impl Config {
    /// Use caller-supplied timings with the Linux wait and retry defaults.
    #[must_use]
    pub const fn new(source_hz: u32, masters: [Option<Timing>; 2]) -> Self {
        Self {
            source_hz,
            masters,
            retries: Retries::LINUX,
            timeouts: Timeouts::LINUX,
        }
    }

    fn validate(&self) -> Result<()> {
        if self.masters == [None, None] {
            return Err(Invalid::NoMasters.into());
        }
        if self.source_hz == 0 {
            return Err(Invalid::Timing.into());
        }
        if self.retries.nack > 3 {
            return Err(Invalid::Retries(self.retries.nack).into());
        }
        for t in self.masters.iter().flatten() {
            t.words()?;
        }
        Ok(())
    }
}

/// Controller lifecycle. The two master states live in [`Status`].
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum State {
    /// Constructed without I/O.
    Attached,
    /// Waiting for the reset acknowledgement.
    Reset,
    /// Active, master-specific status governs submissions.
    Running,
    /// Both masters and the IRQ are quiescent.
    Stopped,
    /// Controller-wide setup or teardown failed.
    Failed,
    /// Removed.
    Gone,
}

hw::staged! {
    State{
        Attached=>Attached,
        Reset=>Reset,
        Running=>Running,
        Stopped=>Stopped,
        Failed=>Failed,
        Gone=>Failed,
    }
}

/// One CCI controller. The owner serializes all register updates.
pub struct Controller<M> {
    pub(crate) regs: M,
    pub(crate) cfg: Config,
    pub(crate) transfers: [Transfer; 2],
    pub(crate) revision: Option<Revision>,
    pub(crate) state: State,
}

pub(crate) fn read<M: Mmio>(m: &M, reg: Reg<u32>) -> Result<u32> {
    match m.read(reg) {
        u32::MAX => Err(Error::Gone),
        v => Ok(v),
    }
}

impl<M: Mmio> Controller<M> {
    /// Validate the settings without reading or writing the mapping.
    pub fn new(regs: M, cfg: Config) -> Result<Self> {
        cfg.validate()?;
        Ok(Self {
            regs,
            cfg,
            transfers: [Transfer::IDLE; 2],
            revision: None,
            state: State::Attached,
        })
    }
    /// Current controller state.
    #[must_use]
    pub const fn state(&self) -> State {
        self.state
    }
    /// Active timing and timeouts.
    #[must_use]
    pub const fn config(&self) -> &Config {
        &self.cfg
    }
    /// Hardware revision observed during initialisation.
    #[must_use]
    pub const fn revision(&self) -> Option<Revision> {
        self.revision
    }
    /// Return the mapping after shutdown.
    pub fn into_inner(self) -> M {
        self.regs
    }
    /// Master state.
    #[must_use]
    pub const fn status(&self, m: Master) -> Status {
        self.transfers[m as usize].status
    }

    pub(crate) fn running(&self, m: Master) -> Result<Revision> {
        match (self.state, self.revision) {
            (State::Gone, _) => Err(Error::Gone),
            (State::Running, Some(v)) if self.cfg.masters[m as usize].is_some() => Ok(v),
            (State::Running, _) => Err(Invalid::Disabled(m as u8).into()),
            _ => Err(Invalid::State.into()),
        }
    }

    pub(crate) fn finish<T>(&mut self, m: Master, result: Result<T>) -> Result<T> {
        if result.is_err() {
            self.transfers[m as usize].status = Status::Failed;
            if matches!(result, Err(Error::Gone)) {
                self.state = State::Gone;
            }
        }
        result
    }

    pub(crate) fn ack(&self, lo: u32, hi: u32) {
        self.regs.write(r::IRQ_CLEAR_0, lo);
        self.regs.write(r::IRQ_CLEAR_1, hi);
        self.regs.write(r::IRQ_GLOBAL_CLEAR_CMD, 1);
    }

    fn masks(&self, active: bool) {
        let mut lo = 0;
        let mut hi = 0;
        if active {
            lo = r::RESET_DONE;
            for m in Master::ALL {
                if self.cfg.masters[m as usize].is_some() {
                    lo |= m.events() | m.halt_ack();
                    if self.revision.is_some_and(Revision::burst) {
                        hi |= m.threshold();
                    }
                }
            }
        }
        self.regs.write(r::IRQ_MASK_0, lo);
        self.regs.write(r::IRQ_MASK_1, hi);
    }

    fn program(&self, m: Master, t: Timing) -> Result<()> {
        let ports = [
            r::I2C_M0_SCL_CTL,
            r::I2C_M0_SDA_CTL_0,
            r::I2C_M0_SDA_CTL_1,
            r::I2C_M0_SDA_CTL_2,
            r::I2C_M0_MISC_CTL,
        ];
        let words = t.words()?;
        for (reg, value) in ports.into_iter().zip(words) {
            self.regs.write(r::master(reg, m), value);
        }
        if self.revision.is_some_and(Revision::burst) {
            self.regs
                .write(r::master(r::I2C_M0_RD_THRESHOLD, m), r::RD_THRESHOLD);
        }
        if read(&self.regs, r::master(r::I2C_M0_MISC_CTL, m))? & 0x1ff != words[4] {
            return Err(Fault::Timing(m as u8).into());
        }
        Ok(())
    }

    /// Change the bus speed of an idle master. Other masters are unaffected.
    pub fn set_timing(&mut self, m: Master, t: Timing) -> Result<()> {
        self.running(m)?;
        if self.status(m) != Status::Idle {
            return Err(Invalid::Busy(m as u8).into());
        }
        t.words()?;
        let result = self.program(m, t);
        self.finish(m, result)?;
        self.cfg.masters[m as usize] = Some(t);
        Ok(())
    }

    async fn reset<H: Sleep + Diag + ?Sized>(&self, h: &H, m: Option<Master>) -> Result<()> {
        self.ack(r::RESET_DONE, 0);
        self.regs
            .write(r::RESET_CMD, m.map_or(r::RESET_ALL, Master::reset));
        if m.is_none() {
            // cam_cci_init_master launches the global reset after masking.
            self.regs.write(r::RESET_CMD, 1);
        }
        wait::bit(
            h,
            Wait::Reset,
            &self.regs,
            r::IRQ_STATUS_0,
            Field::bit(24),
            true,
            self.cfg.timeouts.reset,
        )
        .await?;
        self.ack(r::RESET_DONE, 0);
        Ok(())
    }

    /// Read HW_VERSION, reset both masters, program the timing registers
    /// and enable interrupts for the configured buses.
    pub async fn start<H: Sleep + Diag + ?Sized>(&mut self, h: &H) -> Result<()> {
        if self.state == State::Gone {
            return Err(Error::Gone);
        }
        if self.state == State::Running {
            return Err(Invalid::State.into());
        }
        lifecycle::enter(h, &mut self.state, State::Reset);
        self.revision = None;
        let result = self.prepare(h).await;
        let state = match result {
            Ok(()) => State::Running,
            Err(Error::Gone) => State::Gone,
            Err(_) => {
                if self.revision.is_some() {
                    self.masks(false);
                }
                State::Failed
            }
        };
        lifecycle::enter(h, &mut self.state, state);
        result
    }

    async fn prepare<H: Sleep + Diag + ?Sized>(&mut self, h: &H) -> Result<()> {
        self.revision = Some(Revision::decode(read(&self.regs, r::HW_VERSION)?)?);
        self.masks(false);
        self.ack(r::MASK_0, r::MASK_1);
        self.regs.write(r::IRQ_MASK_0, r::RESET_DONE);
        self.reset(h, None).await?;
        self.transfers = [Transfer::IDLE; 2];
        for m in Master::ALL {
            if let Some(t) = self.cfg.masters[m as usize] {
                self.program(m, t)?;
            }
        }
        self.ack(r::MASK_0, r::MASK_1);
        self.masks(true);
        read(&self.regs, r::IRQ_MASK_0)?;
        Ok(())
    }

    async fn halt<H: Sleep + Diag + ?Sized>(&self, h: &H, m: Master) -> Result<()> {
        self.ack(m.halt_ack(), 0);
        self.regs.write(r::HALT_REQ, 1 << m as u8);
        wait::bit(
            h,
            Wait::Halt(m as u8),
            &self.regs,
            r::IRQ_STATUS_0,
            Field::bit(25 + m as u32),
            true,
            self.cfg.timeouts.halt,
        )
        .await?;
        self.ack(m.halt_ack(), 0);
        Ok(())
    }

    async fn flush<H: Sleep + Diag + ?Sized>(&mut self, h: &H, m: Master) -> Result<()> {
        let result = self.halt(h, m).await;
        if result == Err(Error::Gone) {
            return result;
        }
        // cam_cci_flush_queue issues a local reset even if HALT timed out.
        ignore(h, Wait::Halt(m as u8), result);
        self.reset(h, Some(m)).await?;
        self.ack(m.events() | m.halt_ack(), m.threshold());
        if let Some(t) = self.cfg.masters[m as usize] {
            self.program(m, t)?;
        }
        self.rearm(m)?;
        self.transfers[m as usize] = Transfer::IDLE;
        Ok(())
    }

    /// Cancel a transfer or restore the affected master after a fault.
    /// The other master's queue and pending status are preserved.
    pub async fn recover<H: Sleep + Diag + ?Sized>(&mut self, h: &H, m: Master) -> Result<()> {
        self.running(m)?;
        self.transfers[m as usize].status = Status::Failed;
        let result = self.flush(h, m).await;
        self.finish(m, result)
    }

    /// Quiesce configured masters and mask the interrupt. Cancels pending
    /// transfers. A departed device receives no further register access.
    pub async fn stop<H: Sleep + Diag + ?Sized>(&mut self, h: &H) -> Result<()> {
        if self.revision.is_none()
            || matches!(self.state, State::Gone | State::Stopped | State::Attached)
        {
            return Ok(());
        }
        for m in Master::ALL {
            if self.cfg.masters[m as usize].is_some() {
                self.transfers[m as usize].status = Status::Failed;
                if let Err(e) = self.flush(h, m).await {
                    let state = if e == Error::Gone {
                        State::Gone
                    } else {
                        State::Failed
                    };
                    lifecycle::enter(h, &mut self.state, state);
                    return Err(e);
                }
            }
        }
        self.masks(false);
        self.ack(r::MASK_0, r::MASK_1);
        if read(&self.regs, r::IRQ_MASK_0).is_err() {
            lifecycle::enter(h, &mut self.state, State::Gone);
            return Err(Error::Gone);
        }
        lifecycle::enter(h, &mut self.state, State::Stopped);
        Ok(())
    }
}
