//! Per-line interrupt snapshots and mask control.
//! linux: ath10k_ce_per_engine_service and ath10k_ce_per_engine_handler_adjust.
use super::{r, read};
use crate::{Engine, Result, ctrl::Session};
use hw::{Mmio, Register};

/// Acknowledged interrupt status.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct Irq {
    pub(crate) session: Session,
    /// Line which raised the interrupt.
    pub engine: Engine,
    /// Copy complete and watermark bits.
    pub host: u32,
    /// Transfer and bus errors.
    pub misc: u32,
}

/// Register view for the external interrupt context.
#[derive(Debug, Clone)]
pub struct IrqHandle<M>(
    pub(crate) M,
    pub(crate) Session,
    /// It may sleep once everything is acknowledged.
    pub(crate) bool,
);
impl<M: Mmio> IrqHandle<M> {
    /// Aggregated interrupt request bits, indexed by engine number.
    pub fn pending(&self) -> Result<u16> {
        Ok(read(&self.0, r::CE_WRAP_INTR_SUM)?.get(r::Wrapper::HOST_MSI) as u16)
    }
    /// Service a single snapshot of the shared parent. Acknowledge only
    /// owned engines selected by `enabled` and pass them to `deliver`
    /// immediately. Return the untouched bits, including firmware and
    /// accelerator CEs. Other vectors retain their own pending state.
    ///
    /// The caller masks and synchronizes the parent before teardown.
    /// If an access fails, earlier snapshots may have been delivered.
    /// Do not dispatch another batch after detecting removal.
    pub fn take_owned(&self, enabled: u16, mut deliver: impl FnMut(Irq)) -> Result<u16> {
        let mut remaining = self.pending()?;
        for id in Engine::ALL {
            if remaining & enabled & id.bit() != 0 {
                deliver(self.take_irq(id)?);
                remaining &= !id.bit();
            }
        }
        Ok(remaining)
    }
    /// Snapshot and acknowledge one IRQ. No DMA access occurs here.
    pub fn take_irq(&self, id: Engine) -> Result<Irq> {
        status(&self.0, id, self.1, self.2)
    }
}
fn status(m: &impl Mmio, id: Engine, session: Session, sleeps: bool) -> Result<Irq> {
    let host = r::HOST_IS.at(id as usize, r::STRIDE);
    let misc = r::MISC_IS.at(id as usize, r::STRIDE);
    let host_bits = read(m, host)?.raw() & r::HOST_MASK;
    let misc_bits = read(m, misc)?.raw() & r::ERROR_MASK;
    // The errors do not interrupt, so what does goes last.
    if misc_bits != 0 {
        m.write(misc, r::Misc::from_raw(misc_bits));
    }
    if host_bits != 0 {
        m.write(host, r::Host::from_raw(host_bits));
    }
    if host_bits | misc_bits != 0 && !sleeps {
        // Flush posted W1C writes before the host unmasks the level IRQ.
        // Keep any newly arrived status pending for the next pass.
        read(m, host)?;
    }
    Ok(Irq {
        session,
        engine: id,
        host: host_bits,
        misc: misc_bits,
    })
}
pub(super) fn mask(m: &impl Mmio, id: Engine, enable: bool) -> Result<()> {
    let ie = r::HOST_IE.at(id as usize, r::STRIDE);
    let misc = r::MISC_IE.at(id as usize, r::STRIDE);
    let host_bits = read(m, ie)? & !r::HOST_MASK;
    let misc_bits = read(m, misc)? & !r::ERROR_MASK;
    m.write(ie, host_bits | u32::from(enable));
    // The SNOC WLAN profile polls MISC_IS during CE service.
    m.write(misc, misc_bits);
    // Confirm that the owned bits reached this CE before the host
    // unmasks its parent or tears down the firmware service.
    if read(m, ie)? & r::HOST_MASK != u32::from(enable) || read(m, misc)? & r::ERROR_MASK != 0 {
        return Err(crate::Fault::Mask(id as u8).into());
    }
    Ok(())
}
