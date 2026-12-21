//! Read and clear an interrupt snapshot. Preserve every receive word
//! before acknowledging the message.
//!
//! linux: drivers/slimbus/slim-msm-ngd.c ngd_slim_interrupt.
use crate::{
    Frame, Result,
    regs::{self, Interrupt, read},
};
use hw::Mmio;

/// NACK, message buffer contention, invalid transmit and device error.
pub const ERRORS: u32 = 0x2e00_0000;
/// All defined NGD interrupt sources.
pub const SOURCES: u32 = 0xff00_0000;

/// Controller status and optional PIO frame.
#[derive(Debug, Clone, Copy, Default, PartialEq, Eq)]
pub struct Irq {
    pub(crate) generation: u64,
    /// Acknowledged flags.
    pub status: Interrupt,
    /// PIO message copied before acknowledgement.
    pub frame: Option<Frame>,
}
/// Movable top half with the selected window.
#[derive(Clone)]
pub struct IrqHandle<M> {
    pub(crate) m: M,
    pub(crate) base: usize,
    pub(crate) generation: u64,
}
impl<M: Mmio> IrqHandle<M> {
    /// Snapshot one interrupt. Never wait or touch DMA buffers.
    pub fn take_irq(&self) -> Result<Irq> {
        take(&self.m.window(self.base), self.generation)
    }
}
pub(crate) fn take(m: &impl Mmio, generation: u64) -> Result<Irq> {
    let status = Interrupt(read(m, regs::INT_STAT)?.0 & SOURCES);
    if status.0 == 0 {
        return Ok(Irq {
            generation,
            ..Irq::default()
        });
    }
    let frame = if status.is_set(Interrupt::RX_MSG_RCVD) {
        let first = m.read(regs::RX_MSG);
        let mut bytes = [0; 32];
        bytes[..4].copy_from_slice(&first.to_le_bytes());
        let words = (first as usize & 31).div_ceil(4);
        for i in 1..words {
            let word = m.read(regs::RX_MSG.at(i, 4));
            bytes[i * 4..i * 4 + 4].copy_from_slice(&word.to_le_bytes());
        }
        // Payload dwords may legitimately contain all ones. Confirm the
        // controller is still present before returning a data byte.
        read(m, regs::STATUS)?;
        Some(Frame::parse(&bytes))
    } else {
        None
    };
    m.write(regs::INT_CLR, status);
    // Complete W1C before the parent EOI. Do not sample another PIO
    // payload until its following interrupt is serviced.
    read(m, regs::STATUS)?;
    Ok(Irq {
        generation,
        status,
        frame: frame.transpose()?,
    })
}
