//! AP wired interrupts. linux: gsi_isr_chan_ctrl, gsi_isr_evt_ctrl,
//! gsi_isr_glob_ee, gsi_isr_ieob and gsi_isr_general.
use crate::{
    Fault, Result,
    regs::{Classes, Log, Scratch, read},
    row::Row,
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
pub struct IrqHandle<M> {
    pub(crate) m: M,
    pub(crate) row: &'static Row,
}
impl<M: Mmio> IrqHandle<M> {
    /// Sample and W1C each signaled source once. Events arriving during the
    /// acknowledgement remain visible through the hardware producer pointer.
    #[inline]
    pub fn take_irq(&self) -> Result<Irq> {
        let (m, r) = (&self.m, self.row);
        let classes = Classes(read(m, r.classes)?);
        let mut got = Irq::default();
        if classes.is_empty() {
            return Ok(got);
        }
        if classes.contains(Classes::CHANNEL) {
            got.channels = read(m, r.ch_irq)?;
            m.write(r.ch_clr, got.channels);
        }
        if classes.contains(Classes::EVENT) {
            got.events = read(m, r.ev_irq)?;
            m.write(r.ev_clr, got.events);
        }
        if classes.contains(Classes::IEOB) {
            got.ready = read(m, r.ieob)?;
            m.write(r.ieob_clr, got.ready);
        }
        if classes.contains(Classes::GLOBAL) {
            got.global = read(m, r.glob)?;
            if got.global & 1 != 0 {
                got.error = Some(Log(read(m, r.log)?));
                m.write(r.log, 0);
                m.write(r.log_clr, u32::MAX);
            }
            if got.global & 2 != 0 {
                got.reply = Some(Scratch(read(m, r.scratch)?));
            }
            m.write(r.glob_clr, got.global);
        }
        if classes.contains(Classes::GENERAL) {
            got.general = read(m, r.engine)?;
            m.write(r.engine_clr, got.general);
        }
        read(m, r.classes)?;
        Ok(got)
    }
}
