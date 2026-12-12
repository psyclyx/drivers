//! The borrowed context every control-path protocol runs in (the `hal`,
//! the BAR0 and APE register handles, the bounds), and the Tigon3 register
//! idioms over it: `tw32_f()` (a write flushed by reading it back),
//! `tw32_wait_f()` (with a settle delay), and the NIC SRAM window
//! (`tg3_read_mem()`/`tg3_write_mem()`).

use core::time::Duration;

use hw::{Diag, Mmio, Reg, Sleep};

use crate::ctrl::Timeouts;
use crate::error::Error;
use crate::regs::{TG3PCI_MEM_WIN_BASE_ADDR, TG3PCI_MEM_WIN_DATA, TG3PCI_MISC_HOST_CTRL};

/// What a control-path protocol borrows.
pub struct Hw<'a, H: ?Sized, M> {
    /// Waits, logs, events.
    pub hal: &'a H,
    /// BAR0.
    pub regs: &'a M,
    /// BAR2 (the APE), when the bootcode enabled it and the caller gave it.
    pub ape: Option<&'a M>,
    /// The bounds.
    pub t: &'a Timeouts,
    /// Read back every register write (the 5701: "Back to back register
    /// writes can cause problems on these chips", `tg3_write_flush_reg32()`).
    pub flush: bool,
}

impl<H: ?Sized, M> Clone for Hw<'_, H, M> {
    fn clone(&self) -> Self {
        *self
    }
}
impl<H: ?Sized, M> Copy for Hw<'_, H, M> {}

impl<'a, H: Sleep + Diag + ?Sized, M: Mmio> Hw<'a, H, M> {
    /// The context.
    #[inline]
    pub const fn new(
        hal: &'a H,
        regs: &'a M,
        ape: Option<&'a M>,
        t: &'a Timeouts,
        flush: bool,
    ) -> Self {
        Self {
            hal,
            regs,
            ape,
            t,
            flush,
        }
    }

    /// `tr32()`.
    #[inline]
    pub fn r(&self, reg: Reg<u32>) -> u32 {
        self.regs.read(reg)
    }
    /// `tw32()` (read back on a chip that needs it).
    #[inline]
    pub fn w(&self, reg: Reg<u32>, v: u32) {
        self.regs.write(reg, v);
        if self.flush {
            let _ = self.regs.read(reg);
        }
    }
    /// A write that is never read back (the chip reset, which "must avoid
    /// the readl() that normally takes place").
    #[inline]
    pub fn w_raw(&self, reg: Reg<u32>, v: u32) {
        self.regs.write(reg, v);
    }
    /// `tw32_f()`: write, then read back to push the posted write out.
    #[inline]
    pub fn wf(&self, reg: Reg<u32>, v: u32) {
        self.regs.write(reg, v);
        let _ = self.regs.read(reg);
    }
    /// `tw32_wait_f()`: write, wait, read back, wait again ("Wait again
    /// after the read for the posted method to guarantee that the wait
    /// time is met").
    pub async fn wf_wait(&self, reg: Reg<u32>, v: u32, d: Duration) {
        self.regs.write(reg, v);
        self.delay(d).await;
        let _ = self.regs.read(reg);
        self.delay(d).await;
    }
    /// Read-modify-write: `tw32(reg, (tr32(reg) & !clear) | set)`.
    #[inline]
    pub fn rmw(&self, reg: Reg<u32>, clear: u32, set: u32) {
        let v = self.regs.read(reg);
        self.w(reg, (v & !clear) | set);
    }
    /// A fixed delay (`udelay()`/`msleep()`).
    #[inline]
    pub async fn delay(&self, d: Duration) {
        if !d.is_zero() {
            self.hal.sleep(d).await;
        }
    }
    /// Has the function left the bus (`pci_channel_offline()`):
    /// `MISC_HOST_CTRL` reads all ones?
    #[inline]
    pub fn is_gone(&self) -> bool {
        self.regs.read(TG3PCI_MISC_HOST_CTRL) == u32::MAX
    }
    /// `Err(Gone)` if [`is_gone`](Self::is_gone).
    #[inline]
    pub fn present(&self) -> Result<(), Error> {
        if self.is_gone() {
            Err(Error::Gone)
        } else {
            Ok(())
        }
    }

    /// `tg3_read_mem()`: one dword of NIC SRAM through the memory window
    /// (`tw32_f(MEM_WIN_BASE, off)`, `tr32(MEM_WIN_DATA)`, "Always leave
    /// this as zero").
    #[inline]
    pub fn read_mem(&self, off: u32) -> u32 {
        self.wf(TG3PCI_MEM_WIN_BASE_ADDR, off);
        let v = self.regs.read(TG3PCI_MEM_WIN_DATA);
        self.wf(TG3PCI_MEM_WIN_BASE_ADDR, 0);
        v
    }
    /// `tg3_write_mem()`.
    #[inline]
    pub fn write_mem(&self, off: u32, v: u32) {
        self.wf(TG3PCI_MEM_WIN_BASE_ADDR, off);
        self.wf(TG3PCI_MEM_WIN_DATA, v);
        self.wf(TG3PCI_MEM_WIN_BASE_ADDR, 0);
    }
    /// [`read_mem`](Self::read_mem), with an all-ones value from a
    /// vanished function reported as `Gone` (a live SRAM word may be all
    /// ones, so the window register decides).
    #[inline]
    pub fn read_mem_checked(&self, off: u32) -> Result<u32, Error> {
        let v = self.read_mem(off);
        if v == u32::MAX {
            self.present()?;
        }
        Ok(v)
    }
}
