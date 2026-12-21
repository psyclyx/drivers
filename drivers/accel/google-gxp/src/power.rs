//! Local power sequencer, reset and performance monitor.
//! linux: gxp-lpm.c, callisto-platform.c, callisto-mcu.c, gxp-bpm.c.
use crate::{
    CORES, Config, Error, Fault, Result, Silicon, Timeouts, Wait, quirks, regs as r,
    wire::{self, Level, MCU, STRIDE, TOP},
};
use hw::{Bound, Diag, Fence, Hal, Mmio, Reg, Sleep, wait};

/// Revisions read after the power-good indication.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct Detected {
    /// Aurora revision.
    pub processor: u32,
    /// Local power manager version.
    pub lpm: u32,
}
/// Live diagnostic sample.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct Snapshot {
    /// Firmware's boot progress.
    pub boot: u32,
    /// Raw top PSM status.
    pub top: u32,
    /// Raw MCU PSM status.
    pub mcu: u32,
    /// Status of each DSP power manager.
    pub cores: [u32; CORES],
    /// Watchdog control and current count.
    pub watchdog: [u32; 2],
}
pub(crate) struct Local<M> {
    pub(crate) regs: M,
    share: M,
    original: Option<[u32; 2]>,
    top: bool,
    forced: Option<Reg<u32>>,
    monitoring: bool,
    reset: Option<u32>,
}
pub(crate) fn read(m: &impl Mmio, reg: Reg<u32>) -> Result<u32> {
    match m.read(reg) {
        u32::MAX => Err(Error::Gone),
        value => Ok(value),
    }
}
fn assign(m: &impl Mmio, reg: Reg<u32>, value: u32) -> Result<()> {
    m.write(reg, value);
    if read(m, reg)? != value {
        return Err(Fault::Readback(reg.offset).into());
    }
    Ok(())
}
fn mcu(reg: Reg<u32>) -> Reg<u32> {
    reg.at(MCU, STRIDE)
}
impl<M: Mmio> Local<M> {
    pub(crate) const fn new(regs: M, share: M) -> Self {
        Self {
            regs,
            share,
            original: None,
            top: false,
            forced: None,
            monitoring: false,
            reset: None,
        }
    }
    fn status(&self, i: usize) -> Result<u32> {
        read(&self.regs, r::PSM_STATUS.at(i, STRIDE))
    }
    pub(crate) fn snapshot(&self) -> Result<Snapshot> {
        let snapshot = Snapshot {
            boot: read(&self.regs, r::MCU_BOOT_STAGE)?,
            top: self.status(TOP)?,
            mcu: self.status(MCU)?,
            cores: [self.status(0)?, self.status(1)?, self.status(2)?],
            watchdog: [
                read(&self.regs, r::WDOG_CONTROL)?,
                self.regs.read(r::WDOG_VALUE),
            ],
        };
        // The countdown may legitimately read as all ones. Confirm presence
        // via a field that cannot represent that value.
        read(&self.regs, r::AURORA_REVISION)?;
        Ok(snapshot)
    }
    pub(crate) fn powered(&self) -> Result<bool> {
        Ok(matches!(
            Level::decode(self.status(MCU)?),
            Some(Level::Active | Level::ClockGated)
        ))
    }
    fn gate(&self, psm: usize) {
        for reg in [
            r::PSM_ENABLE_STATE1,
            r::PSM_ENABLE_STATE2,
            r::PSM_ENABLE_STATE3,
        ] {
            self.regs.write(reg.at(psm, STRIDE), 0);
        }
        self.regs.write(r::PSM_ENABLE_STATE3.at(psm, STRIDE), 1);
    }
    pub(crate) fn allow_sleep(&self) {
        self.gate(MCU);
    }
    async fn poll<H: Sleep + Diag + ?Sized>(
        &self,
        h: &H,
        psm: usize,
        what: Wait,
        bound: Bound,
        ready: impl Fn(u32) -> bool,
    ) -> Result<()> {
        wait::until(h, what, bound, || match self.status(psm) {
            Ok(v) => ready(v).then_some(Ok(())),
            Err(e) => Some(Err(e)),
        })
        .await?
    }
    async fn transition<H: Sleep + Diag + ?Sized>(
        &mut self,
        h: &H,
        psm: usize,
        target: Option<Level>,
        bound: Bound,
    ) -> Result<()> {
        let cfg = r::PSM_CFG.at(psm, STRIDE);
        if let Some(level) = target {
            self.forced = Some(cfg);
            self.regs.write(cfg, level.command());
        }
        self.regs.write(r::PSM_START.at(psm, STRIDE), 1);
        let result = self
            .poll(h, psm, Wait::Power, bound, |v| {
                v & wire::DONE != 0 && target.is_none_or(|s| Level::decode(v) == Some(s))
            })
            .await;
        if result != Err(Error::Gone) {
            self.regs.write(cfg, 0);
            self.forced = None;
        }
        result
    }
    async fn initialize<H: Sleep + Diag + ?Sized>(
        &mut self,
        h: &H,
        psm: usize,
        bound: Bound,
    ) -> Result<()> {
        let status = self.status(psm)?;
        if status & wire::VALID == 0 {
            return self.transition(h, psm, None, bound).await;
        }
        let current = Level::decode(status);
        if psm != TOP && current != Some(Level::Off) {
            self.gate(psm);
            if current != Some(Level::Active) {
                self.transition(h, psm, Some(Level::Active), bound).await?;
            }
            self.transition(h, psm, Some(Level::Off), bound).await?;
        }
        Ok(())
    }
    pub(crate) async fn start<H: Sleep + Diag + ?Sized>(
        &mut self,
        h: &H,
        cfg: &Config,
    ) -> Result<Detected> {
        let detected = Detected {
            processor: read(&self.regs, r::AURORA_REVISION)?,
            lpm: read(&self.regs, r::LPM_VERSION)?,
        };
        self.original = Some([
            read(&self.share, r::SHAREABILITY)?,
            read(&self.share, r::SHAREABILITY.at(1, 4))?,
        ]);
        for i in 0..2 {
            assign(&self.share, r::SHAREABILITY.at(i, 4), wire::INNER)?;
        }
        if cfg.silicon == Silicon::SlowNoc {
            for (index, word) in quirks::SLOW_NOC {
                self.regs.write(r::LPM_OPS.at(index, 4), word);
            }
            for core in 0..CORES {
                self.regs
                    .write(r::PSM_DMEM_0.at(core, STRIDE), quirks::DELAY[0]);
                self.regs
                    .write(r::PSM_DMEM_1.at(core, STRIDE), quirks::DELAY[1]);
            }
        }
        self.initialize(h, TOP, cfg.timeouts.power).await?;
        self.top = true;
        Ok(detected)
    }
    pub(crate) async fn boot<H: Sleep + Diag + ?Sized>(
        &mut self,
        h: &H,
        t: Timeouts,
    ) -> Result<()> {
        self.regs.write(r::DOORBELL_CLEAR.at(MCU, STRIDE), 1);
        self.initialize(h, MCU, t.power).await?;
        self.monitoring = true;
        self.regs.write(r::BPM_CNTR_CONFIG, (3 << 2) | 1);
        self.regs.write(r::BPM_CONFIG, 1);
        self.regs.write(r::MCU_PROFILING_CONDITION, 1 << 10);
        assign(&self.regs, r::MCU_BOOT_STAGE, 0)
    }
    pub(crate) fn stop_monitor(&mut self) -> Result<Option<u32>> {
        if !self.monitoring {
            return Ok(None);
        }
        self.regs.write(r::MCU_PROFILING_CONDITION, 1 << 11);
        self.regs.write(r::BPM_CONFIG, 0);
        let count = self.regs.read(r::BPM_SNAPSHOT);
        read(&self.regs, r::AURORA_REVISION)?;
        self.monitoring = false;
        Ok(Some(count))
    }
    pub(crate) async fn wait_off<H: Sleep + Diag + ?Sized>(
        &self,
        h: &H,
        t: Timeouts,
    ) -> Result<()> {
        self.poll(h, MCU, Wait::Shutdown, t.shutdown, |v| {
            Level::decode(v) == Some(Level::Off)
        })
        .await
    }
    fn output<H: Hal + ?Sized>(&self, h: &H, value: u32) {
        h.fence(Fence::DmaWrite);
        self.regs.write(mcu(r::PSM_GPOUT_LO_WRT), value);
    }
    pub(crate) async fn assert_reset<H: Hal + ?Sized>(&mut self, h: &H, t: Timeouts) -> Result<()> {
        let prior = match self.reset {
            Some(v) => v,
            None => read(&self.regs, mcu(r::PSM_GPOUT_LO_RD))?,
        };
        self.reset = Some(prior);
        self.regs.write(mcu(r::PSM_DEBUG_CFG), 3);
        self.output(h, prior & !wire::RESET);
        wait::delay(h, t.pulse).await;
        read(&self.regs, mcu(r::PSM_GPOUT_LO_RD))?;
        Ok(())
    }
    fn automatic<H: Hal + ?Sized>(&mut self, h: &H) {
        if let Some(orig) = self.reset.take() {
            self.output(h, orig);
            self.regs.write(mcu(r::PSM_DEBUG_CFG), 0);
        }
    }
    pub(crate) async fn release_reset<H: Hal + ?Sized>(
        &mut self,
        h: &H,
        t: Timeouts,
    ) -> Result<()> {
        let v = self.reset.ok_or(crate::Invalid::State)?;
        let request = (v | wire::REQUEST) & !(wire::LEVEL | wire::RESET);
        self.output(h, request);
        self.output(h, request | wire::RESET);
        let result = wait::until(h, Wait::Reset, t.reset, || {
            match read(&self.regs, mcu(r::PSM_GPIN_LO_RD)) {
                Err(e) => Some(Err(e)),
                Ok(value) if value & wire::DENY != 0 => Some(Err(Fault::Denied.into())),
                Ok(value) if value & wire::ACCEPT != 0 => Some(Ok(())),
                Ok(_) => None,
            }
        })
        .await;
        if !matches!(result, Ok(Err(Error::Gone))) {
            self.automatic(h);
        }
        result?
    }
    pub(crate) async fn stop<H: Hal + ?Sized>(&mut self, h: &H, t: Timeouts) -> Result<()> {
        self.automatic(h);
        // A cancelled transition can leave a manual power request active.
        if let Some(cfg) = self.forced {
            assign(&self.regs, cfg, 0)?;
            self.forced = None;
        }
        if self.monitoring {
            self.stop_monitor()?;
        }
        if self.top {
            self.regs.write(r::PSM_ENABLE_STATE1.at(TOP, STRIDE), 0);
            self.regs.write(r::PSM_ENABLE_STATE2.at(TOP, STRIDE), 0);
            self.poll(h, TOP, Wait::Shutdown, t.shutdown, |v| {
                Level::decode(v) == Some(Level::Active)
            })
            .await?;
            self.top = false;
        }
        if let Some(saved) = self.original {
            for (i, v) in saved.into_iter().enumerate().rev() {
                assign(&self.share, r::SHAREABILITY.at(i, 4), v)?;
            }
            self.original = None;
        }
        Ok(())
    }
}
