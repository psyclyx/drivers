//! Shared power-up, control reset and fault isolation. Linux
//! `cam_csid_ppi_enable_hw`, `cam_csid_ppi_reset` and `cam_csid_ppi_disable_hw`.
use crate::{Error, Fault, Invalid, Irq, Result, Unsupported, Wait, regs as r, wire};
use csi2::Lanes;
use hw::{Bound, Diag, Field, Mmio, Reg, Sleep, lifecycle::enter, time::ms, wait};

/// Control reset watchdog.
#[derive(Debug, Clone, Copy)]
pub struct Timeouts {
    /// Maximum reset time and interval between probes.
    pub reset: Bound,
}
impl Timeouts {
    /// Linux `readl_poll_timeout` parameters.
    pub const LINUX: Self = Self {
        reset: Bound::new(ms(500), ms(1)),
    };
}

/// One source shared by all consumers of a bridge.
#[derive(Debug, Clone, Copy)]
pub struct Config {
    /// Physical order and signaling.
    pub lanes: Lanes,
    /// Optional exact version match.
    pub expected: Option<u32>,
    /// Reset watchdog.
    pub timeouts: Timeouts,
}
impl Config {
    /// Use Linux timing and identify the live version at first start.
    #[must_use]
    pub const fn new(lanes: Lanes) -> Self {
        Self {
            lanes,
            expected: None,
            timeouts: Timeouts::LINUX,
        }
    }
}

/// Bridge lifecycle.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum State {
    /// No device access.
    Attached,
    /// Reset handshake pending.
    Resetting,
    /// Forwarding enabled.
    Running,
    /// Forwarding disabled and reset.
    Stopped,
    /// Faulted or interrupted reset.
    Failed,
    /// Removed.
    Gone,
}
hw::staged! {
    State{Attached=>Attached,Resetting=>Reset,Running=>Running,Stopped=>Stopped,Failed=>Failed,Gone=>Failed,}
}

/// One bridge with owner-serialized reference counting.
pub struct Controller<M> {
    regs: M,
    cfg: Config,
    state: State,
    users: u16,
    version: Option<u32>,
    overflow: u8,
}

/// Dedicated interrupt mapping.
#[derive(Debug, Clone)]
pub struct IrqHandle<M>(M);
impl<M: Mmio> IrqHandle<M> {
    /// Read and acknowledge all latched status.
    #[inline]
    pub fn take_irq(&self) -> Result<Irq> {
        take(&self.0)
    }
}

#[inline]
fn read<M: Mmio>(m: &M, r: Reg<u32>) -> Result<u32> {
    match m.read(r) {
        u32::MAX => Err(Error::Gone),
        v => Ok(v),
    }
}
#[inline]
fn ack<M: Mmio>(m: &M, bits: Irq) {
    m.write(r::IRQ_CLEAR, bits.0);
    m.write(r::IRQ_CMD, r::CLEAR);
}
#[inline]
fn take<M: Mmio>(m: &M) -> Result<Irq> {
    let irq = Irq(read(m, r::IRQ_STATUS)?);
    if !irq.is_empty() {
        ack(m, irq);
    }
    Ok(irq)
}

impl<M: Mmio> Controller<M> {
    /// Validate timing and attach without MMIO.
    pub fn new(regs: M, cfg: Config) -> Result<Self> {
        let b = cfg.timeouts.reset;
        if b.poll.is_zero() && !b.limit.is_zero() {
            return Err(Invalid::Interval.into());
        }
        Ok(Self {
            regs,
            cfg,
            state: State::Attached,
            users: 0,
            version: None,
            overflow: 0,
        })
    }
    /// Current lifecycle stage.
    #[must_use]
    pub const fn state(&self) -> State {
        self.state
    }
    /// Source and watchdog.
    #[must_use]
    pub const fn config(&self) -> &Config {
        &self.cfg
    }
    /// Last verified revision.
    #[must_use]
    pub const fn version(&self) -> Option<u32> {
        self.version
    }
    /// Number of owners requiring the bridge to remain enabled.
    #[must_use]
    pub const fn users(&self) -> u16 {
        self.users
    }
    /// Accumulated FIFO faults, including those before recovery.
    #[must_use]
    pub fn take_overflows(&mut self) -> u8 {
        core::mem::take(&mut self.overflow)
    }
    /// Return the mapping after the last consumer releases it.
    pub fn into_inner(self) -> M {
        self.regs
    }
    /// Clone the mapping for interrupt context.
    #[must_use]
    pub fn irq_handle(&self) -> IrqHandle<M>
    where
        M: Clone,
    {
        IrqHandle(self.regs.clone())
    }

    fn disable(&self) {
        self.regs.write(r::IRQ_MASK, 0);
        self.regs.write(r::MODULE_CFG, 0);
    }
    fn fail<H: Diag + ?Sized>(&mut self, h: &H, e: Error) -> Error {
        if e == Error::Gone {
            enter(h, &mut self.state, State::Gone);
        } else {
            if self.version.is_some() {
                self.disable();
            }
            enter(h, &mut self.state, State::Failed);
        }
        e
    }

    async fn reset<H: Sleep + Diag + ?Sized>(&mut self, h: &H, enable: bool) -> Result<()> {
        let version = read(&self.regs, r::HW_VERSION)?;
        if self.cfg.expected.is_some_and(|v| v != version) {
            self.version = None;
            return Err(Unsupported::Version(version).into());
        }
        self.version = Some(version);
        enter(h, &mut self.state, State::Resetting);
        self.disable();
        ack(&self.regs, Irq::ERRORS | Irq::RESET);
        self.regs.write(r::IRQ_SET, Irq::RESET.0);
        self.regs.write(r::RST_CMD, 1);
        self.regs.write(r::IRQ_CMD, r::SET);
        wait::bit(
            h,
            Wait::Reset,
            &self.regs,
            r::IRQ_STATUS,
            Field::bit(0),
            true,
            self.cfg.timeouts.reset,
        )
        .await?;
        ack(&self.regs, Irq::RESET);
        let word = if enable {
            self.regs.write(r::IRQ_MASK, Irq::ERRORS.0);
            wire::module(self.cfg.lanes)
        } else {
            0
        };
        self.regs.write(r::MODULE_CFG, word);
        let observed = read(&self.regs, r::MODULE_CFG)?;
        if observed & 0x73 != word {
            return Err(Fault::Config(observed).into());
        }
        Ok(())
    }

    /// Power up for the first consumer. Use [`Self::acquire`] for sharing.
    pub async fn start<H: Sleep + Diag + ?Sized>(&mut self, h: &H) -> Result<()> {
        if self.state == State::Gone {
            return Err(Error::Gone);
        }
        if self.users != 0 {
            return Err(Invalid::Busy(self.users).into());
        }
        self.reset(h, true).await.map_err(|e| self.fail(h, e))?;
        self.users = 1;
        enter(h, &mut self.state, State::Running);
        Ok(())
    }
    /// Claim one additional use of the same source. Only the first
    /// consumer starts the hardware.
    pub async fn acquire<H: Sleep + Diag + ?Sized>(&mut self, h: &H) -> Result<()> {
        if self.users == 0 {
            return self.start(h).await;
        }
        if self.state == State::Gone {
            return Err(Error::Gone);
        }
        if self.state != State::Running {
            return Err(Invalid::State.into());
        }
        self.users = self.users.checked_add(1).ok_or(Invalid::Limit)?;
        Ok(())
    }
    /// Drop one claim. Reset on the last release. A failed or cancelled
    /// reset keeps the final claim so the caller can retry.
    pub async fn release<H: Sleep + Diag + ?Sized>(&mut self, h: &H) -> Result<()> {
        if self.state == State::Gone {
            return Err(Error::Gone);
        }
        match self.users {
            0 => Err(Invalid::State.into()),
            1 => self.stop(h).await,
            _ => {
                self.users -= 1;
                Ok(())
            }
        }
    }
    /// Reinitialize a faulted bridge with outstanding users after all
    /// data sources are quiescent. Preserve their reference counts.
    pub async fn recover<H: Sleep + Diag + ?Sized>(&mut self, h: &H) -> Result<()> {
        if self.state == State::Gone {
            return Err(Error::Gone);
        }
        if self.users == 0 {
            return Err(Invalid::State.into());
        }
        self.reset(h, true).await.map_err(|e| self.fail(h, e))?;
        enter(h, &mut self.state, State::Running);
        Ok(())
    }
    /// Disable and reset the last user, or recover an interrupted first start.
    pub async fn stop<H: Sleep + Diag + ?Sized>(&mut self, h: &H) -> Result<()> {
        if self.state == State::Gone {
            return Err(Error::Gone);
        }
        if self.users > 1 {
            return Err(Invalid::Busy(self.users).into());
        }
        self.reset(h, false).await.map_err(|e| self.fail(h, e))?;
        self.users = 0;
        enter(h, &mut self.state, State::Stopped);
        Ok(())
    }

    /// Disable all links on any FIFO overflow, even if reset completion
    /// was also present. Notify all owners before [`Self::recover`].
    #[inline]
    pub fn on_irq<H: Diag + ?Sized>(&mut self, h: &H, snapshot: Result<Irq>) -> Result<Irq> {
        if self.state == State::Gone {
            return Err(Error::Gone);
        }
        let irq = snapshot.map_err(|e| self.fail(h, e))?;
        if self.state != State::Running {
            return Err(Invalid::State.into());
        }
        let bits = irq.overflows();
        if bits != 0 {
            self.overflow |= bits;
            return Err(self.fail(h, Fault::Overflow(bits).into()));
        }
        Ok(irq)
    }
    /// Poll and process pending status on a serialized owner.
    #[inline]
    pub fn poll<H: Diag + ?Sized>(&mut self, h: &H) -> Result<Irq> {
        if self.state == State::Gone {
            return Err(Error::Gone);
        }
        if self.state != State::Running {
            return Err(Invalid::State.into());
        }
        self.on_irq(h, take(&self.regs))
    }
}
