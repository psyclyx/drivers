//! Register access on the PCI-X 5700/5701, whose BAR cannot be trusted for
//! everything (Linux `tg3_get_invariants()`: "Important! -- It is critical
//! that the PCI-X hw workaround situation is decided before the first MMIO
//! register access"):
//!
//! * a 5700 BX in PCI-X mode corrupts memory-mapped register writes
//!   (`TG3_FLAG_PCIX_TARGET_HWBUG`): every write but a mailbox goes through
//!   configuration space, `TG3PCI_REG_BASE_ADDR` then `TG3PCI_REG_DATA`
//!   (`tg3_write_indirect_reg32()`);
//! * a 5700 or 5701 in PCI-X mode reaches NIC SRAM through configuration
//!   space (`TG3_FLAG_SRAM_USE_CONFIG`: `tg3_read_mem()`/`tg3_write_mem()`
//!   write `TG3PCI_MEM_WIN_BASE_ADDR` and access `TG3PCI_MEM_WIN_DATA` with
//!   `pci_*_config_dword()`).
//!
//! The driver is generic over its register handle, so the workaround is a
//! handle: [`needs`] reads configuration space before anything touches
//! the BAR and says which mode the function needs; the caller wraps BAR0 in
//! an [`Indirect`] with it and attaches the controller to that. The
//! configuration-space mirror (`0x00..0x100` of BAR0) then always goes
//! through configuration space, and with [`Mode::regs`] so do non-mailbox
//! register writes. Reads of other registers stay memory-mapped, as in
//! Linux.

use hw::{Mmio, PciConfig};

use crate::chip::{self, Asic, ChipRevId};
use crate::regs::{TG3PCI_REG_BASE_ADDR, TG3PCI_REG_DATA, misc_host_ctrl, pcistate};

/// How a function's registers must be reached.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct Mode {
    /// `TG3_FLAG_PCIX_TARGET_HWBUG`: non-mailbox register writes through
    /// `TG3PCI_REG_BASE_ADDR`/`TG3PCI_REG_DATA`.
    pub regs: bool,
}

/// What `tg3_get_invariants()` decides before its first MMIO access, from
/// configuration space alone: `None` when the BAR serves everything,
/// otherwise the [`Mode`] to wrap it in. Linux's other register-access
/// workarounds (the 5701's read-back after each write, the 5700 BX's
/// doubled send mailbox) the driver applies itself.
pub fn needs<C: PciConfig + ?Sized>(pci: &C) -> Option<Mode> {
    let misc = pci.read32(0x68);
    let st = pci.read32(0x70);
    if misc == u32::MAX || st == u32::MAX {
        return None;
    }
    let rev = ChipRevId(misc >> misc_host_ctrl::CHIPREV_SHIFT);
    let pcix = st & pcistate::CONV_PCI_MODE == 0;
    if !pcix {
        return None;
    }
    let asic = chip::Asic::from_code(rev.asic_rev())?;
    let target_hwbug = rev.chip_rev() == chip::chiprev::CHIPREV_5700_BX;
    if target_hwbug || matches!(asic, Asic::A5700 | Asic::A5701) {
        Some(Mode { regs: target_hwbug })
    } else {
        None
    }
}

/// Mailboxes (`0x200..0x400`) keep their memory-mapped writes
/// (`tp->write32_mbox` stays `tg3_write32`).
const fn is_mailbox(off: usize) -> bool {
    off >= 0x200 && off < 0x400
}

/// A register handle that reaches the configuration-space mirror (and
/// with [`Mode::regs`], register writes) through configuration space.
#[derive(Debug, Clone)]
pub struct Indirect<M, C> {
    regs: M,
    cfg: C,
    mode: Mode,
}

impl<M, C> Indirect<M, C> {
    /// Wrap BAR0 `regs`, reaching configuration space through `cfg`.
    pub const fn new(regs: M, cfg: C, mode: Mode) -> Self {
        Self { regs, cfg, mode }
    }
    /// The mode.
    pub const fn mode(&self) -> Mode {
        self.mode
    }
    /// The handles back.
    pub fn into_parts(self) -> (M, C) {
        (self.regs, self.cfg)
    }
}

impl<M: Mmio, C: PciConfig> Mmio for Indirect<M, C> {
    fn read32(&self, offset: usize) -> u32 {
        match u16::try_from(offset) {
            Ok(o) if o < 0x100 => self.cfg.read32(o),
            _ => self.regs.read32(offset),
        }
    }
    fn write32(&self, offset: usize, value: u32) {
        match u16::try_from(offset) {
            Ok(o) if o < 0x100 => self.cfg.write32(o, value),
            _ if self.mode.regs && !is_mailbox(offset) => {
                // linux: tg3_write_indirect_reg32()
                self.cfg
                    .write32(TG3PCI_REG_BASE_ADDR.offset as u16, offset as u32);
                self.cfg.write32(TG3PCI_REG_DATA.offset as u16, value);
            }
            _ => self.regs.write32(offset, value),
        }
    }
    fn read16(&self, offset: usize) -> u16 {
        match u16::try_from(offset) {
            Ok(o) if o < 0x100 => self.cfg.read16(o),
            _ => self.regs.read16(offset),
        }
    }
    fn write16(&self, offset: usize, value: u16) {
        match u16::try_from(offset) {
            Ok(o) if o < 0x100 => self.cfg.write16(o, value),
            _ => self.regs.write16(offset, value),
        }
    }
    fn read8(&self, offset: usize) -> u8 {
        match u16::try_from(offset) {
            Ok(o) if o < 0x100 => self.cfg.read8(o),
            _ => self.regs.read8(offset),
        }
    }
    fn write8(&self, offset: usize, value: u8) {
        match u16::try_from(offset) {
            Ok(o) if o < 0x100 => self.cfg.write8(o, value),
            _ => self.regs.write8(offset, value),
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use core::cell::RefCell;
    use std::vec::Vec;

    #[derive(Default)]
    struct Log(RefCell<Vec<(&'static str, usize, u32)>>);

    impl Mmio for &Log {
        fn read32(&self, o: usize) -> u32 {
            self.0.borrow_mut().push(("mr", o, 0));
            0
        }
        fn write32(&self, o: usize, v: u32) {
            self.0.borrow_mut().push(("mw", o, v));
        }
        fn read16(&self, _: usize) -> u16 {
            0
        }
        fn write16(&self, _: usize, _: u16) {}
        fn read8(&self, _: usize) -> u8 {
            0
        }
        fn write8(&self, _: usize, _: u8) {}
    }

    struct Cfg<'a>(&'a Log, u32, u32);
    impl PciConfig for Cfg<'_> {
        fn read32(&self, o: u16) -> u32 {
            self.0.0.borrow_mut().push(("cr", usize::from(o), 0));
            match o {
                0x68 => self.1,
                0x70 => self.2,
                _ => 0,
            }
        }
        fn write32(&self, o: u16, v: u32) {
            self.0.0.borrow_mut().push(("cw", usize::from(o), v));
        }
    }

    #[test]
    fn decides_like_linux() {
        let log = Log::default();
        // 5700 B0 (chip rev 0x71) in PCI-X mode: registers and SRAM.
        assert_eq!(
            needs(&Cfg(&log, 0x7100 << 16, 0)),
            Some(Mode { regs: true })
        );
        // ... in conventional PCI mode: nothing.
        assert_eq!(
            needs(&Cfg(&log, 0x7100 << 16, pcistate::CONV_PCI_MODE)),
            None
        );
        // 5701 B5 in PCI-X: the SRAM window only.
        assert_eq!(
            needs(&Cfg(&log, 0x0105 << 16, 0)),
            Some(Mode { regs: false })
        );
        // 5704 in PCI-X: nothing.
        assert_eq!(needs(&Cfg(&log, 0x2100 << 16, 0)), None);
    }

    #[test]
    fn routes_writes() {
        let log = Log::default();
        let io = Indirect::new(&log, Cfg(&log, 0, 0), Mode { regs: true });
        io.write32(0x7c, 0xb50); // the SRAM window base
        io.write32(0x400, 0x1); // MAC_MODE
        io.write32(0x304, 7); // the send mailbox
        let _ = io.read32(0x84);
        let _ = io.read32(0x400);
        assert_eq!(
            *log.0.borrow(),
            [
                ("cw", 0x7c, 0xb50),
                ("cw", 0x78, 0x400),
                ("cw", 0x80, 0x1),
                ("mw", 0x304, 7),
                ("cr", 0x84, 0),
                ("mr", 0x400, 0),
            ]
        );
    }
}
