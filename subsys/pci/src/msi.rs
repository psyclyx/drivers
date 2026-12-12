//! MSI and MSI-X programming (`drivers/pci/msi/msi.c`:
//! `msi_capability_init()`, `pci_write_msg_msi()`, `msix_capability_init()`,
//! `pci_msi_mask()`), as [`Device`] methods.
//!
//! The interrupt controller decides the messages ([`MsiMsg`]: an ITS
//! doorbell, an x86 LAPIC window); this module puts them in the
//! capability or the MSI-X table with Linux's ordering, so the function
//! never signals with a half-written message. The MSI-X table lives in a
//! BAR: the caller maps it and hands it in as a [`MsixTable`].

use hw::{Mmio, MsiMsg, MsixCap, MsixTable, PciConfig};

use crate::device::Device;
use crate::error::{Error, Invalid, Unsupported};
use crate::quirks::Quirks;
use crate::regs::{PCI_MSI_ADDRESS_HI, PCI_MSI_ADDRESS_LO, PCI_MSI_FLAGS, PCI_MSI_FLAGS_ENABLE};
use crate::regs::{PCI_MSI_FLAGS_QSIZE, PCI_MSIX_FLAGS_ENABLE, PCI_MSIX_FLAGS_MASKALL};
use crate::wire::msi::{MsiInfo, multi_mask, multiple_for};

/// `pci_msix_clear_and_set_ctrl()`, except that a control word of all ones
/// (bits 13:11 are reserved, so no function reads it) is the function
/// gone: nothing is written and the caller gets [`Error::Gone`].
fn msix_control<C: PciConfig + ?Sized>(
    cfg: &C,
    cap: &MsixCap,
    clear: u16,
    set: u16,
) -> Result<(), Error> {
    let v = cap.control(cfg);
    if v == u16::MAX {
        return Err(Error::Gone);
    }
    cfg.write16(
        u16::from(cap.offset) + hw::pci::PCI_MSIX_FLAGS,
        (v & !clear) | set,
    );
    Ok(())
}

/// `PCI_MSI_FLAGS`, whose bits 15:11 are reserved: all ones is the function
/// gone ([`Error::Gone`]), and nothing should be written back.
fn msi_flags<C: PciConfig + ?Sized>(cfg: &C, pos: u16) -> Result<u16, Error> {
    let v = cfg.read16(pos + PCI_MSI_FLAGS);
    if v == u16::MAX {
        return Err(Error::Gone);
    }
    Ok(v)
}

impl<C: PciConfig> Device<C> {
    fn msi_pos(&self) -> Result<u16, Error> {
        self.caps()
            .msi
            .map(u16::from)
            .ok_or(Error::Unsupported(Unsupported::Msi))
    }

    /// The MSI capability's message control decoded.
    pub fn msi_info(&self) -> Result<MsiInfo, Error> {
        let pos = self.msi_pos()?;
        Ok(MsiInfo::decode(self.config().read16(pos + PCI_MSI_FLAGS)))
    }

    /// `__pci_enable_msi_range()` → `msi_capability_init()` for `nvec`
    /// vectors (1..=32, at most the capability's count): MSI off, every
    /// vector masked (when maskable), the message written with
    /// `Multiple Message Enable` = ⌈log2 nvec⌉ (`pci_write_msg_msi()`, with
    /// its read-back flush), INTx off (`pci_intx_for_msi()`), MSI on, the
    /// `nvec` vectors unmasked. Vector `i` signals `msg.data | i`.
    /// Returns the number of vectors the function may now use (a power of
    /// two ≥ `nvec`).
    pub fn msi_enable(&self, msg: MsiMsg, nvec: u16) -> Result<u16, Error> {
        if !self.msi_allowed() {
            return Err(Error::Unsupported(Unsupported::MsiQuirk));
        }
        let pos = self.msi_pos()?;
        let cfg = self.config();
        let info = MsiInfo::decode(msi_flags(cfg, pos)?);
        if nvec == 0 || nvec > 32 || nvec > info.vec_count() {
            return Err(Error::Invalid(Invalid::MsiVectors(nvec)));
        }
        if !info.is_64 && msg.address >> 32 != 0 {
            return Err(Error::Invalid(Invalid::MsiVectors(nvec)));
        }
        // pci_msi_set_enable(dev, 0)
        let ctl = cfg.read16(pos + PCI_MSI_FLAGS);
        cfg.write16(pos + PCI_MSI_FLAGS, ctl & !PCI_MSI_FLAGS_ENABLE);
        let multiple = multiple_for(nvec as u8);
        if info.can_mask {
            // msi_setup_msi_desc(): mask everything the capability has.
            cfg.write32(pos + info.mask_pos(), multi_mask(info.multi_cap));
        }
        // pci_write_msg_msi()
        let ctl = cfg.read16(pos + PCI_MSI_FLAGS);
        let ctl = (ctl & !PCI_MSI_FLAGS_QSIZE) | (u16::from(multiple) << 4);
        cfg.write16(pos + PCI_MSI_FLAGS, ctl);
        cfg.write32(pos + PCI_MSI_ADDRESS_LO, msg.address as u32);
        if info.is_64 {
            cfg.write32(pos + PCI_MSI_ADDRESS_HI, (msg.address >> 32) as u32);
        }
        cfg.write16(pos + info.data_pos(), msg.data as u16);
        let _ = cfg.read16(pos + PCI_MSI_FLAGS);
        self.intx_for_msi(false)?;
        cfg.write16(pos + PCI_MSI_FLAGS, ctl | PCI_MSI_FLAGS_ENABLE);
        if info.can_mask {
            // Unmask the vectors in use; the rest stay masked.
            cfg.write32(
                pos + info.mask_pos(),
                multi_mask(info.multi_cap) & !lowest(nvec),
            );
        }
        Ok(1 << multiple)
    }

    /// `pci_msi_shutdown()`: MSI off, INTx back on.
    pub fn msi_disable(&self) -> Result<(), Error> {
        let pos = self.msi_pos()?;
        let cfg = self.config();
        let ctl = msi_flags(cfg, pos)?;
        cfg.write16(pos + PCI_MSI_FLAGS, ctl & !PCI_MSI_FLAGS_ENABLE);
        self.intx_for_msi(true)?;
        Ok(())
    }

    /// `pci_msi_mask()`/`pci_msi_unmask()` of vector `index` through the
    /// per-vector mask bits. `Unsupported` without `PCI_MSI_FLAGS_MASKBIT`.
    pub fn msi_set_masked(&self, index: u16, masked: bool) -> Result<(), Error> {
        let pos = self.msi_pos()?;
        let cfg = self.config();
        let info = MsiInfo::decode(cfg.read16(pos + PCI_MSI_FLAGS));
        if !info.can_mask {
            return Err(Error::Unsupported(Unsupported::Msi));
        }
        if index >= info.vec_count() {
            return Err(Error::Invalid(Invalid::MsiVectors(index)));
        }
        let m = cfg.read32(pos + info.mask_pos());
        let bit = 1u32 << index;
        cfg.write32(
            pos + info.mask_pos(),
            if masked { m | bit } else { m & !bit },
        );
        Ok(())
    }

    /// The MSI-X capability (`pci_msix_vec_count()` is its `table_size`).
    pub fn msix_cap(&self) -> Result<MsixCap, Error> {
        let pos = self
            .caps()
            .msix
            .ok_or(Error::Unsupported(Unsupported::Msix))?;
        Ok(MsixCap::read_from(
            self.config(),
            hw::Capability {
                offset: pos,
                id: hw::pci::PCI_CAP_ID_MSIX,
                next: 0,
            },
        ))
    }

    /// `msix_capability_init()`: with MSI-X disabled, set `ENABLE` and
    /// `MASKALL` together (some functions only expose the table once
    /// enabled), mask every entry, write `msgs[i]` into entry `i`
    /// (`pci_write_msg_msix()`), turn INTx off, unmask the written entries
    /// and finally clear `MASKALL`. `table` is the mapped table
    /// ([`MsixCap::table_bir`]/[`table_offset`](MsixCap)).
    pub fn msix_enable<M: Mmio>(&self, table: &MsixTable<M>, msgs: &[MsiMsg]) -> Result<(), Error> {
        if !self.msi_allowed() {
            return Err(Error::Unsupported(Unsupported::MsiQuirk));
        }
        let cap = self.msix_cap()?;
        if msgs.is_empty() || msgs.len() > usize::from(cap.table_size.min(table.len())) {
            return Err(Error::Invalid(Invalid::MsixEntry(msgs.len() as u16)));
        }
        let cfg = self.config();
        msix_control(cfg, &cap, PCI_MSIX_FLAGS_ENABLE, 0)?;
        msix_control(cfg, &cap, 0, PCI_MSIX_FLAGS_MASKALL | PCI_MSIX_FLAGS_ENABLE)?;
        table.mask_all();
        for (i, m) in msgs.iter().enumerate() {
            table.write_message(i as u16, *m);
        }
        self.intx_for_msi(false)?;
        for i in 0..msgs.len() {
            table.set_masked(i as u16, false);
        }
        // The last read of the sequence: a function that left while the
        // table was written is reported here, not as a working MSI-X.
        msix_control(cfg, &cap, PCI_MSIX_FLAGS_MASKALL, 0)
    }

    /// `pci_msix_shutdown()`: mask every entry, MSI-X off, INTx back on.
    pub fn msix_disable<M: Mmio>(&self, table: &MsixTable<M>) -> Result<(), Error> {
        let cap = self.msix_cap()?;
        table.mask_all();
        cap.set_control(
            self.config(),
            PCI_MSIX_FLAGS_ENABLE | PCI_MSIX_FLAGS_MASKALL,
            0,
        );
        self.intx_for_msi(true)?;
        Ok(())
    }
}

impl<C: PciConfig> Device<C> {
    /// `pci_intx_for_msi()`: INTx off while MSI/MSI-X is on and back on
    /// after, except on a function whose INTx disable also stops its
    /// MSIs ([`Quirks::MSI_INTX_DISABLE_BUG`]).
    fn intx_for_msi(&self, enable: bool) -> Result<(), Error> {
        if self.quirks().contains(Quirks::MSI_INTX_DISABLE_BUG) {
            return Ok(());
        }
        self.intx(enable)
    }
}

/// The low `n` bits set (`n` in 0..=32).
const fn lowest(n: u16) -> u32 {
    if n >= 32 { u32::MAX } else { (1u32 << n) - 1 }
}
