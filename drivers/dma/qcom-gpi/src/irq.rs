//! Snapshot and acknowledge the five interrupt classes. linux:
//! gpi_handle_irq, gpi_process_ch_ctrl_irq, gpi_process_glob_err_irq.
use crate::{
    Fault, Result,
    regs::read,
    regs::{
        CNTXT_GLOB_IRQ_CLR, CNTXT_GLOB_IRQ_STTS, CNTXT_GPII_IRQ_CLR, CNTXT_GPII_IRQ_STTS,
        CNTXT_SRC_CH_IRQ_CLR, CNTXT_SRC_EV_CH_IRQ, CNTXT_SRC_EV_CH_IRQ_CLR, CNTXT_SRC_GPII_CH_IRQ,
        CNTXT_SRC_IEOB_IRQ, CNTXT_SRC_IEOB_IRQ_CLR, CNTXT_TYPE_IRQ, ERROR_LOG, ERROR_LOG_CLR,
    },
};
use hw::Mmio;
/// Acknowledged interrupts. Obtain with [`IrqHandle::take_irq`] for
/// delivery to the owning controller within the current run.
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq)]
pub struct Irq {
    /// Transfer control completion mask.
    pub channels: u8,
    /// Event control completion.
    pub event: bool,
    /// Event ring work.
    pub available: bool,
    /// Instance faults.
    pub general: u32,
    /// Global interrupt sources.
    pub global: u32,
    /// Decoded by the GPI firmware error format.
    pub log: u32,
    pub(crate) generation: u64,
}

impl Irq {
    /// Check controller-wide errors.
    #[inline]
    pub fn check(&self) -> Result<()> {
        if self.global != 0 {
            return Err(Fault::Global(self.log).into());
        }
        if self.general != 0 {
            return Err(Fault::General(self.general).into());
        }
        Ok(())
    }
    /// Firmware error number.
    pub const fn code(&self) -> u8 {
        ((self.log >> 12) & 15) as u8
    }
    /// Source channel number.
    pub const fn channel(&self) -> u8 {
        ((self.log >> 19) & 31) as u8
    }
    /// Source routine.
    pub const fn routine(&self) -> u8 {
        (self.log & 15) as u8
    }
    /// Firmware error class.
    pub const fn class(&self) -> u8 {
        ((self.log >> 4) & 15) as u8
    }
}
/// Acknowledge the line and return work to the owning controller.
#[derive(Clone, Copy, Debug)]
pub struct IrqHandle<M>(pub(crate) M, pub(crate) u64);
impl<M: Mmio> IrqHandle<M> {
    /// The event ring producer is re-read by the worker, so an event
    /// that arrives during an acknowledgement is still visible.
    #[inline]
    pub fn take_irq(&self) -> Result<Irq> {
        let m = &self.0;
        let status = read(m, CNTXT_TYPE_IRQ)?;
        let mut result = Irq {
            generation: self.1,
            ..Irq::default()
        };
        if status & 0x40 != 0 {
            result.general = read(m, CNTXT_GPII_IRQ_STTS)?;
            m.write(CNTXT_GPII_IRQ_CLR, result.general);
        }
        if status & 4 != 0 {
            result.global = read(m, CNTXT_GLOB_IRQ_STTS)?;
            result.log = m.read(ERROR_LOG);
            m.write(CNTXT_GLOB_IRQ_CLR, result.global);
            m.write(ERROR_LOG_CLR, 1);
        }
        if status & 8 != 0 {
            let v = read(m, CNTXT_SRC_IEOB_IRQ)?;
            m.write(CNTXT_SRC_IEOB_IRQ_CLR, v);
            result.available = v & 1 != 0;
        }
        if status & 2 != 0 {
            let v = read(m, CNTXT_SRC_EV_CH_IRQ)?;
            m.write(CNTXT_SRC_EV_CH_IRQ_CLR, v);
            result.event = v & 1 != 0;
        }
        if status & 1 != 0 {
            let v = read(m, CNTXT_SRC_GPII_CH_IRQ)?;
            m.write(CNTXT_SRC_CH_IRQ_CLR, v);
            result.channels = v as u8 & 3;
        }
        if status != 0 {
            read(m, CNTXT_TYPE_IRQ)?;
        }
        Ok(result)
    }
}
