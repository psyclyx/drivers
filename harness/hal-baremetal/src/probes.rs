//! Non-generic entry points whose machine code shows what the `halos-hw`
//! abstractions cost. Inspect with:
//!
//! ```text
//! cargo asm -p hal-baremetal --lib --simplify probes::doorbell_write
//! ```
//!
//! Each should be a single load or store plus the return, with any constant
//! offset folded into the addressing mode. `scripts/asm-check.sh` asserts
//! this.

#[cfg(target_arch = "x86_64")]
use halos::pure::drivers::hw::PortWindow;
use halos::pure::drivers::hw::{DmaBuffer, Mmio, Reg, Window};

#[cfg(target_arch = "x86_64")]
use crate::X86PortIo;
use crate::{CoherentDma, VolatileMmio};

/// NVMe-style submission-queue doorbell: a `Window` over the BAR, a
/// stride-computed `Reg`, a 32-bit store.
#[inline(never)]
pub fn doorbell_write(bar: &Window<VolatileMmio>, queue: usize, tail: u32) {
    const SQ0TDBL: Reg<u32> = Reg::new(0x1000);
    bar.write(SQ0TDBL.at(queue, 8), tail);
}

/// Completion-entry status word read from shared memory: one 16-bit load.
#[inline(never)]
pub fn cqe_status_read(cq: &CoherentDma, slot: usize) -> u16 {
    cq.read_u16_le(slot * 16 + 14)
}

/// A 64-bit descriptor address write into shared memory: one 64-bit store.
#[inline(never)]
pub fn descriptor_write(ring: &mut CoherentDma, slot: usize, addr: u64) {
    ring.write_u64_le(slot * 16, addr);
}

/// 8250-style byte register write through a `PortWindow`: one `out dx, al`
/// with the port folded into `dx`.
#[cfg(target_arch = "x86_64")]
#[inline(never)]
pub fn port_write(uart: &PortWindow<X86PortIo>, byte: u8) {
    const THR: Reg<u8> = Reg::new(0);
    uart.write(THR, byte);
}
