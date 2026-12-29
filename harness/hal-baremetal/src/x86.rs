//! The x86 I/O port space through `in`/`out`.
//!
//! [`X86PortIo`] is the caller side of [`hw::PortIo`](halos::pure::drivers::hw::PortIo): each method is
//! exactly one `in` or `out` instruction. A driver never sees it; it sees
//! a `PortWindow<X86PortIo>` as an `Mmio` region (`hw::PortWindow`),
//! so an 8250 at `0x3f8` and an 8250 in a PCI BAR run the same code.
//!
//! `in`/`out` are serialising with respect to each other and to memory
//! accesses on x86 (Intel SDM vol. 3A §9.2.3 "I/O instructions ... are
//! executed in program order"), so no fence is needed between a port
//! write and the read that follows it.

use core::arch::asm;

use halos::pure::drivers::hw::PortIo;

/// The I/O port space of the current CPU.
#[derive(Debug, Clone, Copy)]
pub struct X86PortIo(());

impl X86PortIo {
    /// The port space.
    ///
    /// # Safety
    ///
    /// The CPU must be allowed to execute `in`/`out` (ring 0, or an IOPL
    /// / TSS I/O bitmap that grants every port a driver will touch), and
    /// the ports handed to drivers through this value must belong to
    /// devices no other code touches concurrently.
    #[must_use]
    pub const unsafe fn new() -> Self {
        Self(())
    }
}

impl PortIo for X86PortIo {
    #[inline(always)]
    fn inb(&self, port: u16) -> u8 {
        let v: u8;
        // SAFETY: `new`'s contract: port access is permitted and the port is ours.
        unsafe {
            asm!("in al, dx", out("al") v, in("dx") port, options(nomem, nostack, preserves_flags));
        }
        v
    }
    #[inline(always)]
    fn outb(&self, port: u16, value: u8) {
        // SAFETY: as above.
        unsafe {
            asm!("out dx, al", in("dx") port, in("al") value, options(nomem, nostack, preserves_flags));
        }
    }
    #[inline(always)]
    fn inw(&self, port: u16) -> u16 {
        let v: u16;
        // SAFETY: as above.
        unsafe {
            asm!("in ax, dx", out("ax") v, in("dx") port, options(nomem, nostack, preserves_flags));
        }
        v
    }
    #[inline(always)]
    fn outw(&self, port: u16, value: u16) {
        // SAFETY: as above.
        unsafe {
            asm!("out dx, ax", in("dx") port, in("ax") value, options(nomem, nostack, preserves_flags));
        }
    }
    #[inline(always)]
    fn inl(&self, port: u16) -> u32 {
        let v: u32;
        // SAFETY: as above.
        unsafe {
            asm!("in eax, dx", out("eax") v, in("dx") port, options(nomem, nostack, preserves_flags));
        }
        v
    }
    #[inline(always)]
    fn outl(&self, port: u16, value: u32) {
        // SAFETY: as above.
        unsafe {
            asm!("out dx, eax", in("dx") port, in("eax") value, options(nomem, nostack, preserves_flags));
        }
    }
}
