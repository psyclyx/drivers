//! AP wired interrupts. linux: gsi_isr_chan_ctrl, gsi_isr_evt_ctrl,
//! gsi_isr_glob_ee, gsi_isr_ieob and gsi_isr_general.
use crate::{
    Fault, Result,
    regs::{
        CNTXT_GLOB_IRQ_CLR, CNTXT_GLOB_IRQ_STTS, CNTXT_GSI_IRQ_CLR, CNTXT_GSI_IRQ_STTS,
        CNTXT_SCRATCH_0, CNTXT_SRC_CH_IRQ, CNTXT_SRC_CH_IRQ_CLR, CNTXT_SRC_EV_CH_IRQ,
        CNTXT_SRC_EV_CH_IRQ_CLR, CNTXT_SRC_IEOB_IRQ, CNTXT_SRC_IEOB_IRQ_CLR, CNTXT_TYPE_IRQ,
        ERROR_LOG, ERROR_LOG_CLR,
    },
    regs::{Classes, Log, Scratch, read},
};
use hw::Mmio;
/// An acknowledged interrupt snapshot.
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq)]
pub struct Irq {
    /// Channel control completions.
    pub channels: u32,
    /// Event ring control completions.
    pub events: u32,
    /// Event rings with work.
    pub ready: u32,
    /// GSI engine interrupts.
    pub general: u32,
    /// Firmware interrupts.
    pub global: u32,
    /// Saved error log.
    pub error: Option<Log>,
    /// Generic command result before acknowledgement.
    pub reply: Option<Scratch>,
}

impl Irq {
    /// Check error and fatal engine sources. Control and data bits remain
    /// available to the owner even when a fault was latched at the same time.
    #[inline]
    pub fn check(&self) -> Result<()> {
        if self.general & 0x0e != 0 {
            return Err(Fault::General(self.general).into());
        }
        if let Some(log) = self.error {
            return Err(Fault::Global(log.0).into());
        }
        Ok(())
    }
}
/// Register-only handle for an independent IRQ owner.
#[derive(Clone, Copy, Debug)]
pub struct IrqHandle<M>(pub(crate) M);
impl<M: Mmio> IrqHandle<M> {
    /// Sample and W1C each signaled source once. Events arriving during the
    /// acknowledgement remain visible through the hardware producer pointer.
    #[inline]
    pub fn take_irq(&self) -> Result<Irq> {
        let m = &self.0;
        let classes = Classes(read(m, CNTXT_TYPE_IRQ)?);
        let mut got = Irq::default();
        if classes.is_empty() {
            return Ok(got);
        }
        if classes.contains(Classes::CHANNEL) {
            got.channels = read(m, CNTXT_SRC_CH_IRQ)?;
            m.write(CNTXT_SRC_CH_IRQ_CLR, got.channels);
        }
        if classes.contains(Classes::EVENT) {
            got.events = read(m, CNTXT_SRC_EV_CH_IRQ)?;
            m.write(CNTXT_SRC_EV_CH_IRQ_CLR, got.events);
        }
        if classes.contains(Classes::IEOB) {
            got.ready = read(m, CNTXT_SRC_IEOB_IRQ)?;
            m.write(CNTXT_SRC_IEOB_IRQ_CLR, got.ready);
        }
        if classes.contains(Classes::GLOBAL) {
            got.global = read(m, CNTXT_GLOB_IRQ_STTS)?;
            if got.global & 1 != 0 {
                got.error = Some(Log(read(m, ERROR_LOG)?));
                m.write(ERROR_LOG, 0);
                m.write(ERROR_LOG_CLR, u32::MAX);
            }
            if got.global & 2 != 0 {
                got.reply = Some(Scratch(read(m, CNTXT_SCRATCH_0)?));
            }
            m.write(CNTXT_GLOB_IRQ_CLR, got.global);
        }
        if classes.contains(Classes::GENERAL) {
            got.general = read(m, CNTXT_GSI_IRQ_STTS)?;
            m.write(CNTXT_GSI_IRQ_CLR, got.general);
        }
        read(m, CNTXT_TYPE_IRQ)?;
        Ok(got)
    }
}
