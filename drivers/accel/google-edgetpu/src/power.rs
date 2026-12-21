//! Local power sequence from mobile-soc-gsx01.c
//! edgetpu_soc_pm_lpm_up/down and gsx01_mmu_set_shareability.
use crate::{Config, Error, Fault, Result, Silicon, Wait, quirks, regs as r, wire};
use hw::{Bound, Diag, Mmio, Reg, Sleep, wait};

/// State observed as the local sequencer started.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct Detected {
    /// Control value before enabling automatic operation.
    pub control: u32,
    /// State machines that needed initialization.
    pub initialized: u8,
    /// An already gated block was resumed.
    pub resumed: bool,
}
/// Live, nonsecure processor status.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct Snapshot {
    /// Free-running 64-bit timestamp.
    pub timestamp: u64,
    /// Firmware R52 boot stage.
    pub boot: u32,
    /// Controller gating status.
    pub control: u32,
    /// Local power bank states.
    pub states: [u32; wire::PSMS],
}

fn read(regs: &impl Mmio, r: Reg<u32>) -> Result<u32> {
    match regs.read(r) {
        u32::MAX => Err(Error::Gone),
        v => Ok(v),
    }
}
fn assign(regs: &impl Mmio, r: Reg<u32>, value: u32) -> Result<()> {
    regs.write(r, value);
    if read(regs, r)? != value {
        return Err(Fault::Readback(r.offset).into());
    }
    Ok(())
}
pub(crate) struct Local<M> {
    regs: M,
    share: M,
    old: Option<[u32; 2]>,
}

impl<M: Mmio> Local<M> {
    pub(crate) const fn new(regs: M, share: M) -> Self {
        Self {
            regs,
            share,
            old: None,
        }
    }
    fn status(&self, index: usize) -> Result<u32> {
        read(&self.regs, r::PSM0_STATUS.at(index, r::PSM_STRIDE))
    }
    pub(crate) fn snapshot(&self, boot: u32) -> Result<Snapshot> {
        let timestamp = self.regs.read(r::CPUNS_TIMESTAMP);
        let control = read(&self.regs, r::LPM_CONTROL)?;
        let states = [
            self.status(0)?,
            self.status(1)?,
            self.status(2)?,
            self.status(3)?,
        ];
        Ok(Snapshot {
            timestamp,
            boot,
            control,
            states,
        })
    }
    pub(crate) async fn start<H: Sleep + Diag + ?Sized>(
        &mut self,
        h: &H,
        cfg: &Config,
    ) -> Result<Detected> {
        let control = read(&self.regs, r::LPM_CONTROL)?;
        self.old = Some([
            read(&self.share, r::SHAREABILITY)?,
            read(&self.share, r::SHAREABILITY.at(1, 4))?,
        ]);
        if cfg.silicon == Silicon::Rio {
            quirks::apply(&self.regs);
        }
        let policy = read(&self.regs, r::LPM_CORE_CSR)? | wire::CORE_POLICY;
        self.regs.write(r::LPM_CORE_CSR, policy);
        for i in 0..2 {
            self.regs.write(r::LPM_CLUSTER_CSR.at(i, 8), 2);
        }
        let resumed = control & wire::GATED != 0;
        let mut initialized = 0;
        if resumed {
            self.regs.write(r::LPM_CONTROL, control & !(1 << 5));
        } else {
            // Issue all starts first. A state machine may depend on another
            // bank reaching its initial state before it reports completion.
            for i in 0..wire::PSMS {
                if self.status(i)? & wire::VALID == 0 {
                    self.regs.write(r::PSM0_START.at(i, r::PSM_STRIDE), 1);
                    initialized |= 1 << i;
                }
            }
            for i in 0..wire::PSMS {
                wait::until(h, Wait::Power, cfg.timeouts.power, || {
                    match self.status(i) {
                        Ok(v) => (v & wire::DONE != 0).then_some(Ok(())),
                        Err(e) => Some(Err(e)),
                    }
                })
                .await??;
            }
            for i in 0..wire::PSMS {
                self.regs.write(r::PSM0_CFG.at(i, r::PSM_STRIDE), 0);
            }
            self.regs.write(r::LPM_CONTROL, 1 << 3);
            self.regs.write(r::TOP_CLOCK_GATE_CONTROL_CSR, 3);
        }
        for i in 0..2 {
            assign(&self.share, r::SHAREABILITY.at(i, 4), wire::INNER)?;
        }
        Ok(Detected {
            control,
            initialized,
            resumed,
        })
    }
    pub(crate) async fn wait_off<H: Sleep + Diag + ?Sized>(&self, h: &H, t: Bound) -> Result<()> {
        let initial = t.poll.min(t.limit);
        wait::delay(h, initial).await;
        wait::until(
            h,
            Wait::Shutdown,
            Bound::new(t.limit.saturating_sub(initial), t.poll),
            || match read(&self.regs, r::LPM_CONTROL) {
                Ok(v) => wire::stopped(v).then_some(Ok(())),
                Err(e) => Some(Err(e)),
            },
        )
        .await?
    }
    pub(crate) fn restore(&mut self) -> Result<()> {
        if let Some(saved) = self.old {
            for (i, v) in saved.into_iter().enumerate().rev() {
                assign(&self.share, r::SHAREABILITY.at(i, 4), v)?;
            }
            self.old = None;
        }
        Ok(())
    }
}
