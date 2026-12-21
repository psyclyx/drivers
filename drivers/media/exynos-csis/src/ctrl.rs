//! Link setup, shadow commit, status and quiescence. Linux
//! `csi_hw_reset`, `csi_hw_s_irq_msk`, `csi_hw_enable`,
//! `csi_hw_disable` and `csi_hw_g_fcount`.
use crate::{
    Config, Error, Fault, Invalid, Irq, Metrics, Options, PhyStatus, Plan, Result, Revision,
    Unsupported, Wait, Words, irq, regs as r,
};
use hw::{
    Diag, Field, Mmio, Reg, Sleep,
    lifecycle::enter,
    wait::{self, Paced},
};

/// Lifecycle of one CSIS receiver.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum State {
    /// Mapped, no changes.
    Attached,
    /// Reset pending or interrupted.
    Resetting,
    /// All streams configured, forwarding disabled.
    Prepared,
    /// Link enabled.
    Running,
    /// Forwarding off and IRQs masked.
    Stopped,
    /// A link or setup failure occurred.
    Failed,
    /// A register access saw a missing mapping.
    Gone,
}
hw::staged! {State{
    Attached=>Attached,Resetting=>Reset,Prepared=>Configured,Running=>Running,
    Stopped=>Stopped,Failed=>Failed,Gone=>Failed,
}}

/// Register owner and all receiver state.
pub struct Controller<M> {
    pub(crate) regs: M,
    pub(crate) cfg: Config,
    plan: Plan,
    version: Option<u32>,
    state: State,
    pub(crate) last_fault: Option<Irq>,
    pub(crate) metrics: Metrics,
}

#[inline]
pub(crate) fn read(m: &impl Mmio, reg: Reg<u32>) -> Result<u32> {
    match m.read(reg) {
        u32::MAX => Err(Error::Gone),
        v => Ok(v),
    }
}
/// All 32 outputs may be pending on 8.0. Counters wrap and resolution
/// can fill a complete register too. Check a register with reserved bits
/// on ambiguous reads, including in the four-bank IRQ view.
#[inline]
pub(crate) fn full(m: &impl Mmio, reg: Reg<u32>) -> Result<u32> {
    let v = m.read(reg);
    if v == u32::MAX {
        read(m, r::SOURCE0)?;
    }
    Ok(v)
}
#[inline]
fn verify(m: &impl Mmio, reg: Reg<u32>, mask: u32, want: u32) -> Result<()> {
    let observed = full(m, reg)?;
    if observed & mask != want & mask {
        return Err(Fault::Readback {
            offset: reg.offset,
            observed,
        }
        .into());
    }
    Ok(())
}
#[inline]
fn update(m: &impl Mmio, reg: Reg<u32>, mask: u32, value: u32) -> Result<()> {
    let v = read(m, reg)?;
    m.write(reg, (v & !mask) | (value & mask));
    Ok(())
}

impl<M: Mmio> Controller<M> {
    /// Validate the entire program with no hardware effects.
    pub fn new(regs: M, cfg: Config) -> Result<Self> {
        let plan = cfg.plan()?;
        Ok(Self {
            regs,
            cfg,
            plan,
            version: None,
            state: State::Attached,
            last_fault: None,
            metrics: Metrics::default(),
        })
    }
    /// Link configuration.
    #[must_use]
    pub const fn config(&self) -> &Config {
        &self.cfg
    }
    /// Derived masks.
    #[must_use]
    pub const fn plan(&self) -> Plan {
        self.plan
    }
    /// Current lifecycle.
    #[must_use]
    pub const fn state(&self) -> State {
        self.state
    }
    /// Last observed version, including rejected revisions.
    #[must_use]
    pub const fn version(&self) -> Option<u32> {
        self.version
    }
    /// Last complete error report, retained across recovery.
    #[must_use]
    pub const fn last_fault(&self) -> Option<Irq> {
        self.last_fault
    }
    /// Accumulated channel and error observations.
    #[must_use]
    pub const fn metrics(&self) -> Metrics {
        self.metrics
    }
    /// Return the mapping after stopping the receiver.
    pub fn into_inner(self) -> M {
        self.regs
    }

    #[inline]
    pub(crate) fn live(&self) -> Result<()> {
        match self.state {
            State::Running => Ok(()),
            State::Gone => Err(Error::Gone),
            _ => Err(Invalid::State.into()),
        }
    }
    #[inline]
    pub(crate) fn output(&self, id: u8) -> Result<usize> {
        let i = usize::from(id);
        if i >= r::CHANNELS || self.plan.active & (1 << i) == 0 {
            return Err(Invalid::Channel(id).into());
        }
        Ok(i)
    }

    fn masks(&self, enable: bool) {
        let m = &self.regs;
        let rev = self.cfg.revision;
        let active = if enable { self.plan.active } else { 0 };
        let frames = if self.cfg.options.contains(Options::ERRORS_ONLY) {
            0
        } else {
            active
        };
        let lines = self.plan.line & frames;
        let events = 0x78 | if frames != 0 { 6 } else { 0 } | u32::from(lines != 0);
        m.write(r::START_MASK, frames);
        m.write(r::END_MASK, frames);
        m.write(r::LINE_END_MASK, lines);
        for mask in [
            r::LOST_START_MASK,
            r::LOST_END_MASK,
            r::BAD_WIDTH_MASK,
            r::BAD_HEIGHT_MASK,
        ] {
            m.write(mask, active);
        }
        if rev == Revision::V80 {
            m.write(r::DEBUG_MASK, if enable { 0xff00 } else { 0 });
        }
        m.write(r::MASK0, if enable { rev.errors() } else { 0 });
        m.write(r::MASK1, if enable { events } else { 0 });
    }

    fn disable(&self) -> Result<()> {
        let m = &self.regs;
        if read(m, r::COMMON)? & r::RESET != 0 {
            return Ok(());
        }
        self.masks(false);
        update(m, r::PHY, r::LANES, 0)?;
        update(m, r::COMMON, r::ENABLE | r::QCHANNEL, self.gating())?;
        verify(m, r::PHY, r::LANES, 0)?;
        verify(m, r::COMMON, r::ENABLE, 0)
    }

    pub(crate) fn fail<H: Diag + ?Sized>(&mut self, h: &H, error: Error) -> Error {
        let mut e = error;
        if e != Error::Gone
            && let Err(stop) = self.disable()
        {
            e = stop;
        }
        enter(
            h,
            &mut self.state,
            if e == Error::Gone {
                State::Gone
            } else {
                State::Failed
            },
        );
        e
    }
    fn gating(&self) -> u32 {
        if self.cfg.options.contains(Options::QCHANNEL) {
            r::QCHANNEL
        } else {
            0
        }
    }

    async fn reset_done<H: Sleep + Diag + ?Sized>(&self, h: &H) -> Result<()> {
        wait::bit(
            h,
            Wait::Reset,
            &self.regs,
            r::COMMON,
            Field::bit(1),
            false,
            self.cfg.timeouts.reset,
        )
        .await?;
        Ok(())
    }

    // csi_hw_s_config, csi_hw_s_control and csi_hw_s_fcount.
    fn program(&self) -> Result<()> {
        let m = &self.regs;
        let rev = self.cfg.revision;
        // Channel-level frame masks reset to all ones.
        self.masks(false);
        // Preserve revision-specific deskew and reserved bits.
        update(
            m,
            r::COMMON,
            r::QCHANNEL | r::TRIOS | 0x0f08,
            self.plan.control | self.gating(),
        )?;
        update(m, r::PHY, r::LANES, self.plan.data << 1)?;
        update(
            m,
            r::OPTIONS,
            1 << 23,
            u32::from(self.cfg.options.contains(Options::ALIGN)) << 23,
        )?;
        update(
            m,
            r::LRTE,
            1 << 31,
            u32::from(self.cfg.options.contains(Options::LRTE)) << 31,
        )?;
        for (i, stream) in self.cfg.streams.iter().enumerate() {
            let Some(s) = stream else {
                continue;
            };
            let words = s.words(rev)?;
            let format = r::FORMAT.at(i, 0x10);
            let size = r::SIZE.at(i, 0x10);
            update(m, format, r::FILTER, words.format)?;
            m.write(size, words.size);
            update(m, r::SYNC.at(i, 0x10), r::HSYNC, words.sync)?;
            m.write(r::COUNT.at(i, 4), s.count);
            m.write(r::LINE.at(i, 4), u32::from(s.line.unwrap_or_default()));
            verify(m, format, r::FILTER, words.format)?;
            verify(m, size, u32::MAX, words.size)?;
        }
        irq::take(m, rev, true)?;
        Ok(())
    }

    async fn reset<H: Sleep + Diag + ?Sized>(&mut self, h: &H) -> Result<()> {
        enter(h, &mut self.state, State::Resetting);
        self.masks(false);
        update(&self.regs, r::COMMON, r::RESET | r::ENABLE, r::RESET)?;
        self.reset_done(h).await?;
        self.program()?;
        enter(h, &mut self.state, State::Prepared);
        Ok(())
    }
    /// Check the version and reject active hardware. Reset and program
    /// with IRQs and forwarding disabled. On cancellation use [`Self::stop`]
    /// or [`Self::recover`] once the upstream source is quiet.
    pub async fn prepare<H: Sleep + Diag + ?Sized>(&mut self, h: &H) -> Result<()> {
        match self.state {
            State::Attached | State::Stopped => {}
            State::Gone => return Err(Error::Gone),
            _ => return Err(Invalid::State.into()),
        }
        let version = read(&self.regs, r::VERSION).map_err(|e| self.fail(h, e))?;
        self.version = Some(version);
        if version & 0xffff_0000 != self.cfg.revision.version() {
            return Err(Unsupported::Revision(version).into());
        }
        if read(&self.regs, r::COMMON).map_err(|e| self.fail(h, e))? & (r::RESET | r::ENABLE) != 0 {
            return Err(Invalid::Busy.into());
        }
        self.reset(h).await.map_err(|e| self.fail(h, e))
    }

    fn commit(&self) -> Result<()> {
        let m = &self.regs;
        self.masks(true);
        m.write(r::SHADOW, self.cfg.revision.mask());
        update(m, r::PHY, 1, 1)?;
        update(m, r::COMMON, r::QCHANNEL | r::ENABLE, r::ENABLE)?;
        verify(m, r::PHY, r::LANES, (self.plan.data << 1) | 1)?;
        verify(
            m,
            r::COMMON,
            r::TRIOS | 0x0f09,
            self.plan.control | r::ENABLE,
        )
    }

    /// Arm IRQs, commit all shadow banks, and enable forwarding.
    pub fn enable<H: Diag + ?Sized>(&mut self, h: &H) -> Result<()> {
        if self.state == State::Gone {
            return Err(Error::Gone);
        }
        if self.state != State::Prepared {
            return Err(Invalid::State.into());
        }
        self.commit().map_err(|e| self.fail(h, e))?;
        enter(h, &mut self.state, State::Running);
        Ok(())
    }

    /// Prepare and enable after downstream resources are ready.
    pub async fn start<H: Sleep + Diag + ?Sized>(&mut self, h: &H) -> Result<()> {
        self.prepare(h).await?;
        self.enable(h)
    }
    /// Reset and restart a failed link or interrupted setup. Stop the
    /// sensor and drain the IRQ handler first.
    pub async fn recover<H: Sleep + Diag + ?Sized>(&mut self, h: &H) -> Result<()> {
        match self.state {
            State::Failed | State::Resetting => {}
            State::Gone => return Err(Error::Gone),
            _ => return Err(Invalid::State.into()),
        }
        self.reset_done(h).await.map_err(|e| self.fail(h, e))?;
        self.reset(h).await.map_err(|e| self.fail(h, e))?;
        self.enable(h)
    }
    /// Mask IRQs, stop data and clock and clear any remaining reports.
    /// Retry after a cancelled reset or fix the reset source externally
    /// if it remains stuck.
    pub async fn stop<H: Sleep + Diag + ?Sized>(&mut self, h: &H) -> Result<()> {
        match self.state {
            State::Attached | State::Stopped => return Ok(()),
            State::Gone => return Err(Error::Gone),
            State::Failed | State::Resetting => {
                self.reset_done(h).await.map_err(|e| self.fail(h, e))?;
            }
            _ => {}
        }
        self.disable().map_err(|e| self.fail(h, e))?;
        irq::take(&self.regs, self.cfg.revision, true).map_err(|e| self.fail(h, e))?;
        enter(h, &mut self.state, State::Stopped);
        Ok(())
    }

    /// Inspect a live output's wrapping frame count.
    #[inline]
    pub fn frame_count<H: Diag + ?Sized>(&mut self, h: &H, id: u8) -> Result<u32> {
        self.live()?;
        let i = self.output(id)?;
        full(&self.regs, r::COUNT.at(i, 4)).map_err(|e| self.fail(h, e))
    }
    /// Read back the active shadow bank of one local output.
    pub fn active<H: Diag + ?Sized>(&mut self, h: &H, id: u8) -> Result<Words> {
        self.live()?;
        let i = self.output(id)?;
        let mut field =
            |reg: Reg<u32>| full(&self.regs, reg.at(i, 0x10)).map_err(|e| self.fail(h, e));
        Ok(Words {
            format: field(r::ACTIVE_FORMAT)? & r::FILTER,
            size: field(r::ACTIVE_SIZE)?,
            sync: field(r::ACTIVE_SYNC)? & r::HSYNC,
        })
    }
    /// Sample lane stop and ultra-low-power status.
    pub fn phy_status<H: Diag + ?Sized>(&mut self, h: &H) -> Result<PhyStatus> {
        self.live()?;
        read(&self.regs, r::PHY_STATUS)
            .map(PhyStatus)
            .map_err(|e| self.fail(h, e))
    }
    /// After stopping a sensor, wait for all enabled data lanes to be
    /// idle. A timeout leaves the link running.
    pub async fn wait_idle<H: Sleep + Diag + ?Sized>(&mut self, h: &H) -> Result<PhyStatus> {
        self.live()?;
        let mut wait = Paced::start(h, Wait::Idle, self.cfg.timeouts.idle);
        loop {
            let status = self.phy_status(h)?;
            if status.idle(self.plan.data) {
                return wait.ready(Ok(status));
            }
            wait.not_yet(status.0).await?;
        }
    }
}
