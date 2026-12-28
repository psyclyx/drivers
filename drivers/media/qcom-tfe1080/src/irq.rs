//! Violation interrupts. `cam_vfe_bus_ver3_handle_err_irq_top_half()` and
//! `cam_vfe_ver4_err_irq_top_half()`. Frame timing and buffer-done
//! interrupts belong to the decoder.

use crate::regs as r;
use crate::wire::{Layout, Port, Ports, Variant};
use crate::{Error, Result};
use hw::Mmio;

/// Acknowledged status with the violation words sampled beside it.
#[derive(Debug, Default, Clone, Copy, PartialEq, Eq)]
pub struct Irq {
    /// Top status.
    pub top: u32,
    /// First bus status word.
    pub bus: u32,
    /// Overrun write masters by index.
    pub ccif: u32,
    /// Write masters with a size mismatch by index.
    pub size: u32,
}
impl Irq {
    /// This front end did not interrupt.
    #[must_use]
    pub const fn is_empty(&self) -> bool {
        self.top == 0
    }
}

#[inline]
pub(crate) fn read<M: Mmio>(m: &M, reg: hw::Reg<u32>) -> Result<u32> {
    match m.read(reg) {
        u32::MAX => Err(Error::Gone),
        v => Ok(v),
    }
}

#[inline]
pub(crate) fn take<M: Mmio>(m: &M, v: Variant) -> Result<Irq> {
    let [status, _, clear, cmd] = v.top().irq;
    let mut irq = Irq {
        top: read(m, status)?,
        ..Irq::default()
    };
    if irq.top == 0 {
        return Ok(irq);
    }
    m.write(clear, irq.top);
    if irq.top & r::TOP_BUS != 0 {
        irq.bus = read(m, v.at(r::BUS_STATUS))?;
        m.write(v.at(r::BUS_CLEAR), irq.bus);
        m.write(v.at(r::BUS_IRQ_CMD), 1);
        irq.ccif = read(m, v.at(r::CCIF_VIOLATION))?;
        irq.size = read(m, v.at(r::SIZE_VIOLATION))?;
    }
    m.write(cmd, 1);
    Ok(irq)
}

/// The mapping for the interrupt context.
#[derive(Debug, Clone)]
pub struct IrqHandle<M> {
    pub(crate) regs: M,
    pub(crate) variant: Variant,
}
impl<M: Mmio> IrqHandle<M> {
    /// Read and acknowledge.
    #[inline]
    pub fn take_irq(&self) -> Result<Irq> {
        take(&self.regs, self.variant)
    }
}

/// What went wrong. Nothing here stops the front end; the frame of a named
/// output is spoiled.
#[derive(Debug, Default, Clone, Copy, PartialEq, Eq)]
pub struct Violation {
    /// The input overran these outputs.
    pub overrun: Ports,
    /// These outputs got another image size than programmed.
    pub size: Ports,
    /// A write master refuses its setup, see
    /// [`crate::Controller::constraints`].
    pub constraint: bool,
    /// Violation bits of the pixel pipelines.
    pub pipeline: u32,
}
impl Violation {
    /// Sort the status words onto the configured outputs.
    #[must_use]
    pub fn decode(irq: &Irq, v: Variant, layout: &Layout) -> Self {
        let ports = |bit: u32, word: u32| {
            if irq.bus & bit == 0 {
                return Ports::NONE;
            }
            layout
                .planes()
                .filter(|p| word & 1 << p.row.wm != 0)
                .fold(Ports::NONE, |set, p| set.with(p.port))
        };
        Self {
            overrun: ports(r::BUS_CCIF, irq.ccif),
            size: ports(r::BUS_SIZE | r::BUS_CONSTRAINT, irq.size),
            // The kernel reads the constraint words when no size is named.
            constraint: irq.bus & (r::BUS_SIZE | r::BUS_CONSTRAINT) != 0 && irq.size == 0,
            pipeline: irq.top & v.top().errors,
        }
    }
    /// Nothing went wrong.
    #[must_use]
    pub fn is_empty(&self) -> bool {
        *self == Self::default()
    }
    /// An output is named here.
    #[must_use]
    pub const fn hits(&self, p: Port) -> bool {
        self.overrun.has(p) || self.size.has(p)
    }
}
