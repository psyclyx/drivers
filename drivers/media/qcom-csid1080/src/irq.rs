//! Interrupt tree: one summary word leads to the receiver, the paths and the
//! buffer-done word. `cam_irq_controller_handle_irq()` with the register
//! sets of `cam_ife_csid_common_reg_v1.h`.

use crate::regs as r;
use crate::wire::{Path, Paths, Variant};
use crate::{Error, Result};
use hw::Mmio;

/// Acknowledged status words. A word whose summary bit was clear is zero.
#[derive(Debug, Default, Clone, Copy, PartialEq, Eq)]
pub struct Irq {
    /// Summary.
    pub top: u32,
    /// Second summary.
    pub top2: u32,
    /// Receiver.
    pub rx: u32,
    /// Second receiver word.
    pub rx2: u32,
    /// Buffer-done groups of the front end.
    pub done: u32,
    /// Path words by [`Path`] index.
    pub paths: [u32; 9],
}
impl Irq {
    /// The decoder did not interrupt.
    #[must_use]
    pub const fn is_empty(&self) -> bool {
        self.top == 0
    }
}

/// Read a word whose upper half never reads all ones on live hardware.
#[inline]
pub(crate) fn read<M: Mmio>(m: &M, reg: hw::Reg<u32>) -> Result<u32> {
    match m.read(reg) {
        u32::MAX => Err(Error::Gone),
        v => Ok(v),
    }
}

/// Acknowledge a leaf word.
#[inline]
fn leaf<M: Mmio>(m: &M, status: hw::Reg<u32>, clear: hw::Reg<u32>) -> Result<u32> {
    let v = read(m, status)?;
    m.write(clear, v);
    Ok(v)
}

#[inline]
pub(crate) fn take<M: Mmio>(m: &M, variant: Variant, paths: Paths) -> Result<Irq> {
    let mut irq = Irq {
        top: read(m, r::TOP_STATUS)?,
        ..Irq::default()
    };
    if irq.top == 0 {
        return Ok(irq);
    }
    m.write(r::TOP_CLEAR, irq.top);
    if irq.top & r::TOP_TOP2 != 0 {
        irq.top2 = leaf(m, r::TOP2_STATUS, r::TOP2_CLEAR)?;
    }
    if irq.top & r::TOP_RX != 0 {
        irq.rx = leaf(m, r::RX_STATUS, r::RX_CLEAR)?;
        if irq.rx & r::RX_RX2 != 0 {
            irq.rx2 = leaf(m, r::RX2_STATUS, r::RX2_CLEAR)?;
        }
    }
    if irq.top & (r::TOP_DONE | r::TOP_COMPOSITE_DONE) != 0 {
        irq.done = leaf(m, r::DONE_STATUS, r::DONE_CLEAR)?;
    }
    for (p, word) in Path::ALL.into_iter().zip(&mut irq.paths) {
        if let Some(row) = variant.row(p)
            && paths.has(p)
            && irq.top & row.top != 0
        {
            *word = leaf(m, row.irq(0), row.irq(2))?;
        }
    }
    // One command applies every staged acknowledgement.
    m.write(r::IRQ_CMD, 1);
    Ok(irq)
}

/// The mapping for the interrupt context.
#[derive(Debug, Clone)]
pub struct IrqHandle<M> {
    pub(crate) regs: M,
    pub(crate) variant: Variant,
    pub(crate) paths: Paths,
}
impl<M: Mmio> IrqHandle<M> {
    /// Read and acknowledge everything pending.
    #[inline]
    pub fn take_irq(&self) -> Result<Irq> {
        take(&self.regs, self.variant, self.paths)
    }
}

/// What one interrupt meant.
#[derive(Debug, Default, Clone, Copy, PartialEq, Eq)]
pub struct Events {
    /// Frame started.
    pub sof: Paths,
    /// The epoch line passed.
    pub epoch: Paths,
    /// Frame ended.
    pub eof: Paths,
    /// Registers taken over.
    pub updated: Paths,
    /// An update came after the frame started and waits for the next one.
    pub missed: Paths,
    /// Paths with an error that needs a reset.
    pub failed: Paths,
    /// Paths with an error that spoils one frame.
    pub warned: Paths,
    /// Buffer-done groups, for the front end's driver.
    pub buffers: u32,
    /// Receiver errors that did not end the stream.
    pub receiver: u32,
    /// Second summary errors, see [`Variant::top2_errors`].
    pub vote: u32,
    /// The sensor switched while a path was busy.
    pub switched: bool,
}
impl Events {
    /// Sort the path words. Receiver errors need the running count, so the
    /// controller adds them.
    #[must_use]
    pub fn decode(irq: &Irq, variant: Variant) -> Self {
        let mut e = Self {
            buffers: irq.done,
            vote: irq.top2 & variant.top2_errors(),
            switched: irq.top & r::TOP_SWITCH != 0,
            ..Self::default()
        };
        for (p, &w) in Path::ALL.into_iter().zip(&irq.paths) {
            let Some(row) = variant.row(p) else { continue };
            for (bits, set) in [
                (r::SOF, &mut e.sof),
                (r::EPOCH0, &mut e.epoch),
                (r::EOF, &mut e.eof),
                (r::RUP_DONE, &mut e.updated),
                (r::RUP_MISS, &mut e.missed),
                (row.fatal, &mut e.failed),
                (r::PATH_WARN, &mut e.warned),
            ] {
                if w & bits != 0 {
                    *set = set.with(p);
                }
            }
        }
        e
    }
}
