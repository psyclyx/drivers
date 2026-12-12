//! The PCIe PHY and link (Linux `pci.c`: `rtw_dbi_write8()`,
//! `rtw_dbi_read8()`, `rtw_mdio_write()`, `rtw_pci_phy_cfg()`,
//! `rtw_pci_link_cfg()`, `rtw_pci_clkreq_set()`, `rtw_pci_aspm_set()`,
//! `rtw_pci_link_ps()`, `rtw_pci_clkreq_pad_low()`, `rtw_pci_interface_cfg()`).
//!
//! The PHY is reached two ways from BAR2: the MDIO window
//! (`REG_MDIO_V1`/`REG_PCIE_MIX_CFG`, 16-bit PHY registers on Gen1 and Gen2
//! pages) and the DBI window (`REG_DBI_*_V1`, bytes of the function's own
//! configuration space, where Realtek keeps its CLKREQ/ASPM switches).
//! Each access raises a flag and polls for the PHY to drop it; Linux WARNs
//! and carries on when it does not, which here is an ignored result
//! (`Event::Ignored`) unless the device is gone.

#![allow(clippy::wildcard_imports)] // the register bit names are a table

use hw::bits::Field;
use hw::{Diag, Mmio, Sleep, wait};

use crate::error::{Error, Wait};
use crate::power::Env;
use crate::regs::{self, bits::*};

/// `enum rtw_ip_sel`: which window a PHY parameter goes through.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum IpSel {
    /// `RTW_IP_SEL_PHY`: MDIO.
    Phy,
    /// `RTW_IP_SEL_MAC`: DBI.
    Mac,
}

/// `struct rtw_intf_phy_para` (the platform field is always
/// `RTW_INTF_PHY_PLATFORM_ALL` and is dropped).
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct IntfPhyPara {
    /// `offset`: PHY register or DBI address.
    pub offset: u16,
    /// `value`.
    pub value: u16,
    /// `ip_sel`.
    pub ip_sel: IpSel,
    /// `cut_mask`: `RTW_INTF_PHY_CUT_*`, tested against `BIT(cut)`.
    pub cut_mask: u16,
}

impl IntfPhyPara {
    /// A row.
    #[must_use]
    pub const fn new(offset: u16, value: u16, ip_sel: IpSel, cut_mask: u16) -> Self {
        Self {
            offset,
            value,
            ip_sel,
            cut_mask,
        }
    }

    /// `para->cut_mask & (BIT(0) << cut_version)`.
    #[inline]
    #[must_use]
    pub const fn applies(&self, cut: u8) -> bool {
        cut < 16 && self.cut_mask & (1 << cut) != 0
    }
}

/// `RTW_PCI_MDIO_PG_SZ`.
const MDIO_PG_SZ: u8 = 1 << 5;

/// The DBI flag byte (`REG_DBI_FLAG_V1 + 2`).
const DBI_FLAG_BYTE: usize = regs::DBI_FLAG_V1.offset + 2;

/// `PCI_EXP_DEVCTL2_COMP_TMOUT_DIS`.
pub const PCI_EXP_DEVCTL2_COMP_TMOUT_DIS: u16 = 0x0010;

/// The DBI address/write-enable word for a byte write (`rtw_dbi_write8()`).
#[inline]
#[must_use]
pub const fn dbi_write_addr(addr: u16) -> u16 {
    let remainder = addr & !(BITS_DBI_WREN | BITS_DBI_ADDR_MASK) & 0x3;
    (addr & BITS_DBI_ADDR_MASK) | (((1u16 << remainder) << 12) & BITS_DBI_WREN)
}

/// The MDIO page of PHY register `addr` (`rtw_mdio_write()`): 0/1 for
/// Gen1, 2/3 for Gen2, by whether `addr` is past the first 32.
#[inline]
#[must_use]
pub const fn mdio_page(addr: u8, gen1: bool) -> u8 {
    (if addr < MDIO_PG_SZ { 0 } else { 1 }) + if gen1 { 0 } else { 2 }
}

/// Propagate a departed device; anything else is a result Linux ignores.
pub(crate) fn tolerate<H: Diag + ?Sized>(
    hal: &H,
    what: Wait,
    r: Result<(), Error>,
) -> Result<(), Error> {
    match r {
        Err(Error::Gone) => Err(Error::Gone),
        r => {
            hw::ignore(hal, what, r);
            Ok(())
        }
    }
}

impl<H: Sleep + Diag + ?Sized, M: Mmio> Env<'_, H, M> {
    /// `rtw_dbi_write8()`.
    pub(crate) async fn dbi_write8(&self, addr: u16, data: u8) -> Result<(), Error> {
        let r = self.regs;
        let remainder = usize::from(addr & 0x3);
        r.write8(regs::DBI_WDATA_V1.offset + remainder, data);
        r.write16(regs::DBI_FLAG_V1.offset, dbi_write_addr(addr));
        r.write8(DBI_FLAG_BYTE, (BIT_DBI_WFLAG >> 16) as u8);
        self.dbi_wait().await
    }

    /// `rtw_dbi_read8()`.
    pub(crate) async fn dbi_read8(&self, addr: u16) -> Result<u8, Error> {
        let r = self.regs;
        r.write16(regs::DBI_FLAG_V1.offset, addr & BITS_DBI_ADDR_MASK);
        r.write8(DBI_FLAG_BYTE, (BIT_DBI_RFLAG >> 16) as u8);
        self.dbi_wait().await?;
        Ok(r.read8(regs::DBI_RDATA_V1.offset + usize::from(addr & 3)))
    }

    async fn dbi_wait(&self) -> Result<(), Error> {
        wait::field(
            self.hal,
            Wait::Dbi,
            self.regs,
            hw::Reg::<u8>::new(DBI_FLAG_BYTE),
            Field::new(0, 8),
            0,
            self.t.pcie_flag,
        )
        .await?;
        Ok(())
    }

    /// `rtw_mdio_write()`.
    pub(crate) async fn mdio_write(&self, addr: u8, data: u16, gen1: bool) -> Result<(), Error> {
        let r = self.regs;
        let cfg = regs::PCIE_MIX_CFG.offset;
        r.write16(regs::MDIO_V1.offset, data);
        r.write8(cfg, addr & BITS_MDIO_ADDR_MASK);
        r.write8(cfg + 3, mdio_page(addr, gen1));
        r.write32(cfg, r.read32(cfg) | BIT_MDIO_WFLAG_V1);
        wait::field(
            self.hal,
            Wait::Mdio,
            self.regs,
            regs::PCIE_MIX_CFG,
            Field::new(5, 1),
            0,
            self.t.pcie_flag,
        )
        .await?;
        Ok(())
    }

    /// `rtw_pci_phy_cfg()`'s parameter tables: Gen1 then Gen2, each row
    /// for this cut through its window.
    pub(crate) async fn phy_params(&self) -> Result<(), Error> {
        for (table, gen1) in [(self.chip.intf_gen1, true), (self.chip.intf_gen2, false)] {
            for p in table.iter().filter(|p| p.applies(self.cut)) {
                let r = match p.ip_sel {
                    IpSel::Phy => self.mdio_write(p.offset as u8, p.value, gen1).await,
                    IpSel::Mac => self.dbi_write8(p.offset, p.value as u8).await,
                };
                tolerate(
                    self.hal,
                    if p.ip_sel == IpSel::Phy {
                        Wait::Mdio
                    } else {
                        Wait::Dbi
                    },
                    r,
                )?;
            }
        }
        Ok(())
    }

    /// Set or clear `bits` of a DBI byte (`rtw_pci_clkreq_set()`,
    /// `rtw_pci_aspm_set()`, `rtw_pci_clkreq_pad_low()`); a failed read
    /// skips the write, as Linux does.
    pub(crate) async fn dbi_update(&self, addr: u16, bits: u8, set: bool) -> Result<(), Error> {
        let v = match self.dbi_read8(addr).await {
            Ok(v) => v,
            Err(Error::Gone) => return Err(Error::Gone),
            Err(e) => {
                hw::ignore(self.hal, Wait::Dbi, Err::<(), _>(e));
                return Ok(());
            }
        };
        let v = if set { v | bits } else { v & !bits };
        let r = self.dbi_write8(addr, v).await;
        tolerate(self.hal, Wait::Dbi, r)
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use proptest::prelude::*;

    proptest! {
        #[test]
        fn dbi_address_is_linux(addr: u16) {
            let remainder = addr & !(BITS_DBI_WREN | BITS_DBI_ADDR_MASK);
            // Linux: u16_encode_bits(BIT(remainder), BITS_DBI_WREN) with remainder < 4
            // for every DBI address it uses (all below 0x1000).
            prop_assume!(remainder < 4);
            let want = (addr & BITS_DBI_ADDR_MASK) | ((1u16 << remainder) << 12);
            prop_assert_eq!(dbi_write_addr(addr), want);
        }
    }

    #[test]
    fn pages_and_cuts() {
        assert_eq!(mdio_page(0x09, true), 0);
        assert_eq!(mdio_page(0x29, true), 1);
        assert_eq!(mdio_page(0x01, false), 2);
        assert_eq!(mdio_page(0x2a, false), 3);
        assert_eq!(dbi_write_addr(0x0719), 0x0718 | 0x2000);
        let p = IntfPhyPara::new(9, 0x1000, IpSel::Phy, 0xfffc);
        assert!(!p.applies(0) && !p.applies(1) && p.applies(2));
    }
}
