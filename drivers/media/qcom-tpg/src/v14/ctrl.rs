//! Reset, start and a run-time update of the 1.0.4 generator.
//! `tpg_hw_v_1_4_reset()`, `tpg_hw_apply_settings_to_hw_locked()` and
//! `configure_global_configs()`.

use super::regs as r;
use super::wire::{Config, Plan};
use crate::{Error, Invalid, Result, State, Wait};
use hw::{Diag, Mmio, Sleep, lifecycle::enter, wait};

/// Acknowledged status.
#[derive(Debug, Default, Clone, Copy, PartialEq, Eq)]
pub struct Irq {
    /// `TOP_IRQ_STATUS` as read.
    pub status: u32,
}
impl Irq {
    /// The last requested frame is out.
    #[must_use]
    pub const fn done(self) -> bool {
        self.status & r::TPG_DONE != 0
    }
    /// The generator took over the written registers.
    #[must_use]
    pub const fn updated(self) -> bool {
        self.status & r::RUP_DONE != 0
    }
}

#[inline]
fn take<M: Mmio>(m: &M) -> Result<Irq> {
    let status = m.read(r::TOP_IRQ_STATUS);
    if status == u32::MAX {
        return Err(Error::Gone);
    }
    if status != 0 {
        m.write(r::TOP_IRQ_CLEAR, status);
        m.write(r::IRQ_CMD, 1);
    }
    Ok(Irq { status })
}

/// The mapping for the interrupt context.
#[derive(Debug, Clone)]
pub struct IrqHandle<M>(M);
impl<M: Mmio> IrqHandle<M> {
    /// Read and acknowledge.
    // linux: tpg_hw_v_1_4_handle_irq()
    #[inline]
    pub fn take_irq(&self) -> Result<Irq> {
        take(&self.0)
    }
}

/// One generator. The decoder picks it by its PHY number, so there is no
/// shared mux as in 1.0.1.
pub struct Controller<M> {
    regs: M,
    cfg: Config,
    plan: Plan,
    version: Option<u32>,
    updating: bool,
    done: bool,
    state: State,
}

impl<M: Mmio> Controller<M> {
    /// Validate the program without touching the device.
    pub fn new(regs: M, cfg: Config) -> Result<Self> {
        let plan = cfg.plan()?;
        Ok(Self {
            regs,
            cfg,
            plan,
            version: None,
            updating: false,
            done: false,
            state: State::Attached,
        })
    }
    /// Lifecycle.
    #[must_use]
    pub const fn state(&self) -> State {
        self.state
    }
    /// Revision seen by the last reset.
    #[must_use]
    pub const fn version(&self) -> Option<u32> {
        self.version
    }
    /// The requested frames are out.
    #[must_use]
    pub const fn done(&self) -> bool {
        self.done
    }
    /// An update waits for the generator.
    #[must_use]
    pub const fn updating(&self) -> bool {
        self.updating
    }
    /// Return the mapping. Stop first.
    pub fn into_inner(self) -> M {
        self.regs
    }
    /// The mapping for the interrupt context.
    #[must_use]
    pub fn irq_handle(&self) -> IrqHandle<M>
    where
        M: Clone,
    {
        IrqHandle(self.regs.clone())
    }

    fn gone<H: Diag + ?Sized>(&mut self, h: &H) -> Error {
        enter(h, &mut self.state, State::Gone);
        Error::Gone
    }

    // linux: tpg_hw_v_1_4_reset()
    fn reset<H: Diag + ?Sized>(&mut self, h: &H) -> Result<()> {
        self.regs.write(r::CTRL, 0);
        self.regs.write(r::TOP_IRQ_MASK, 0);
        self.regs.write(r::TOP_IRQ_CLEAR, 1);
        self.regs.write(r::IRQ_CMD, 1);
        self.regs.write(r::CTRL_CMD, r::HW_RESET);
        self.updating = false;
        match self.regs.read(r::HW_VERSION) {
            u32::MAX => Err(self.gone(h)),
            v => {
                self.version = Some(v);
                Ok(())
            }
        }
    }

    fn program(&self) {
        for (vc, w) in self.plan.channels.iter().enumerate().take(self.plan.count) {
            let at = |reg: hw::Reg<u32>| reg.at(vc, 0x60);
            self.regs.write(at(r::VC_COLOR_BARS_CFG), w.bars);
            self.regs.write(at(r::VC_HBI_CFG), w.timing[0]);
            self.regs.write(at(r::VC_VBI_CFG), w.timing[1]);
            self.regs.write(at(r::VC_THROTTLE), w.timing[2]);
            self.regs.write(at(r::VC_LFSR_SEED), self.cfg.seed);
            self.regs.write(at(r::VC_CFG0), w.cfg);
            if let (Some([gain, lines]), Some(n)) = (w.shdr, vc.checked_sub(1)) {
                self.regs.write(r::VC_GAIN_CFG.at(n, 0x60), gain);
                self.regs.write(r::VC_SHDR_CFG.at(n, 0x60), lines);
            }
            for (dt, words) in w.dt.iter().enumerate().take(w.streams) {
                for (field, v) in words.iter().enumerate() {
                    self.regs.write(r::dt(vc, dt, field), *v);
                }
            }
        }
        self.regs.write(r::TOP_IRQ_MASK, r::RUP_DONE | r::TPG_DONE);
        self.regs.write(r::CTRL, self.plan.ctrl);
        self.regs.write(r::CTRL_CMD, r::TEST_EN);
    }

    /// Reset, program all channels and start sending. The receiver must
    /// already listen.
    pub fn start<H: Diag + ?Sized>(&mut self, h: &H) -> Result<()> {
        match self.state {
            State::Gone => return Err(Error::Gone),
            State::Running => return Err(Invalid::State.into()),
            _ => {}
        }
        self.reset(h)?;
        enter(h, &mut self.state, State::Configured);
        self.done = false;
        self.program();
        enter(h, &mut self.state, State::Running);
        Ok(())
    }

    /// Write another program while running. The generator pauses until it
    /// reports the takeover; [`Self::on_irq`] or [`Self::wait_update`]
    /// resumes it.
    pub fn update(&mut self, cfg: Config) -> Result<()> {
        if self.state != State::Running || self.updating {
            return Err(Invalid::State.into());
        }
        self.plan = cfg.plan()?;
        self.cfg = cfg;
        self.done = false;
        self.program();
        self.regs.write(r::CTRL_CMD, 0);
        self.updating = true;
        Ok(())
    }

    /// Consume one acknowledged status.
    #[inline]
    pub fn on_irq(&mut self, irq: Result<Irq>) -> Result<Irq> {
        if self.state == State::Gone {
            return Err(Error::Gone);
        }
        let irq = irq.inspect_err(|_| self.state = State::Gone)?;
        self.done |= irq.done();
        if self.updating && irq.updated() {
            self.updating = false;
            self.regs.write(r::CTRL_CMD, r::TEST_EN);
        }
        Ok(irq)
    }

    /// Read, acknowledge and apply the status without an interrupt.
    #[inline]
    pub fn poll(&mut self) -> Result<Irq> {
        self.on_irq(take(&self.regs))
    }

    /// Poll until the generator took over an update. For callers that do
    /// not route the interrupt.
    pub async fn wait_update<H: Sleep + Diag + ?Sized>(&mut self, h: &H) -> Result<()> {
        if !self.updating {
            return Ok(());
        }
        let mut w = wait::Paced::start(h, Wait::Update, self.cfg.timeouts.update);
        loop {
            let irq = self.poll()?;
            if !self.updating {
                w.ready(irq.status);
                return Ok(());
            }
            w.not_yet(u64::from(irq.status)).await?;
        }
    }

    /// Stop with a reset. Safe in every state.
    // linux: tpg_hw_v_1_4_stop()
    pub fn stop<H: Diag + ?Sized>(&mut self, h: &H) -> Result<()> {
        if self.state == State::Gone {
            return Err(Error::Gone);
        }
        self.reset(h)?;
        enter(h, &mut self.state, State::Stopped);
        Ok(())
    }
}
