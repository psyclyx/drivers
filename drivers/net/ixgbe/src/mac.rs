//! Receive filters: the station address, the receive address registers,
//! the multicast table and the VLAN filter table (Linux `ixgbe_common.c`
//! `ixgbe_get_mac_addr_generic()`, `ixgbe_set_rar_generic()`,
//! `ixgbe_clear_rar_generic()`, `ixgbe_init_rx_addrs_generic()`,
//! `ixgbe_update_mc_addr_list_generic()`, `ixgbe_clear_vfta_generic()`,
//! `ixgbe_set_vfta_generic()`; `ixgbe_main.c` `ixgbe_write_uc_addr_list()`).
//!
//! The encodings are `intel_eth::filters`' (the `RAL`/`RAH` words, the
//! 12-bit multicast hash and its `MTA` position, the `VFTA` index): ixgbe
//! uses the `e1000` formulas with its own offsets above entry 15.

use hw::{Diag, Mmio, Sleep};
use intel_eth::filters::{mc_hash, mta_position, rar_words, vfta_index};

use crate::ctx::Hw;
use crate::error::{Invalid, Result};
use crate::regs::{MCSTCTRL, Rah, mpsar_hi, mpsar_lo, mta, rah, ral, val, vfta};

/// The station address as the hardware loaded it into `RAR[0]`
/// (`ixgbe_get_mac_addr_generic()`).
pub fn read_rar0<H: Sleep + Diag + ?Sized, M: Mmio>(hw: &Hw<'_, H, M>) -> [u8; 6] {
    intel_eth::nvm::mac_from_rar(hw.read(ral(0)), hw.read(rah(0)).0)
}

/// The filter state the driver keeps: the address it uses, the one the
/// NVM gave, the multicast table shadow.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct Mac {
    /// `mac.addr`: the station address in use.
    pub addr: [u8; 6],
    /// `mac.perm_addr`: what the NVM loaded.
    pub perm_addr: [u8; 6],
    /// `mac.num_rar_entries`.
    pub rar_entries: usize,
    /// `mac.mc_filter_type` (`MCSTCTRL.MO`): 0, bits 47:36.
    pub mc_filter_type: u32,
    /// `mac.mta_shadow`.
    pub mta_shadow: [u32; 128],
    /// `mac.mcft_size`.
    pub mcft_size: usize,
}

impl Mac {
    /// Filters for a MAC with `rar_entries` addresses and `mcft_size`
    /// multicast words.
    #[must_use]
    pub const fn new(rar_entries: usize, mcft_size: usize) -> Self {
        Self {
            addr: [0; 6],
            perm_addr: [0; 6],
            rar_entries,
            mc_filter_type: 0,
            mta_shadow: [0; 128],
            mcft_size,
        }
    }

    /// `ixgbe_set_rar_generic()` (with `ixgbe_set_vmdq_generic()` for
    /// `pool`): the low word, a flush, then the high word with `AV`
    /// keeping the pool bits Linux keeps.
    pub fn set_rar<H: Sleep + Diag + ?Sized, M: Mmio>(
        &self,
        hw: &Hw<'_, H, M>,
        index: usize,
        addr: &[u8; 6],
        pool: Option<u8>,
    ) -> Result<()> {
        if index >= self.rar_entries {
            return Err(Invalid::RarIndex(index).into());
        }
        if let Some(p) = pool {
            set_vmdq(hw, index, p);
        }
        let (lo, hi) = rar_words(addr);
        let keep = hw.read(rah(index)).0 & !(0xFFFF | Rah(0).with(Rah::AV, 1).0);
        hw.write(ral(index), lo);
        hw.flush();
        hw.write(rah(index), Rah(keep | (hi.0 & 0xFFFF)).with(Rah::AV, 1));
        Ok(())
    }

    /// `ixgbe_clear_rar_generic()`: the high word (and `AV`) first, so no
    /// half-written filter is live, then the low word and the pool bits.
    pub fn clear_rar<H: Sleep + Diag + ?Sized, M: Mmio>(
        &self,
        hw: &Hw<'_, H, M>,
        index: usize,
    ) -> Result<()> {
        if index >= self.rar_entries {
            return Err(Invalid::RarIndex(index).into());
        }
        let keep = hw.read(rah(index)).0 & !(0xFFFF | Rah(0).with(Rah::AV, 1).0);
        hw.write(rah(index), Rah(keep));
        hw.flush();
        hw.write(ral(index), 0);
        clear_vmdq(hw, index);
        Ok(())
    }

    /// `ixgbe_init_rx_addrs_generic()`: keep `RAR[0]` (or program the
    /// override in `addr`), clear the other entries, enable no multicast
    /// filter and clear the table.
    pub fn init_rx_addrs<H: Sleep + Diag + ?Sized, M: Mmio>(
        &mut self,
        hw: &Hw<'_, H, M>,
    ) -> Result<()> {
        if eth::MacAddr(self.addr).is_valid() {
            // "Overriding MAC Address in RAR[0]"
            self.set_rar(hw, 0, &self.addr, None)?;
        } else {
            // "Keeping Current RAR0 Addr"
            self.addr = read_rar0(hw);
        }
        clear_vmdq(hw, 0);
        for i in 1..self.rar_entries {
            hw.write(ral(i), 0);
            hw.write(rah(i), Rah(0));
        }
        hw.write(MCSTCTRL, self.mc_filter_type);
        self.mta_shadow = [0; 128];
        for i in 0..self.mcft_size {
            hw.write(mta(i), 0);
        }
        Ok(())
    }

    /// `ixgbe_update_mc_addr_list_generic()`: the table rebuilt from
    /// `addrs`, every word written, the filter enabled when used.
    pub fn update_mc_addr_list<H: Sleep + Diag + ?Sized, M: Mmio>(
        &mut self,
        hw: &Hw<'_, H, M>,
        addrs: &[[u8; 6]],
    ) {
        self.mta_shadow = [0; 128];
        for a in addrs {
            let (reg, bit) = mta_position(mc_hash(a, self.mc_filter_type, 128), 128);
            self.mta_shadow[reg] |= bit;
        }
        for (i, w) in self.mta_shadow.iter().enumerate().take(self.mcft_size) {
            hw.write(mta(i), *w);
        }
        if !addrs.is_empty() {
            hw.write(MCSTCTRL, val::MCSTCTRL_MFE | self.mc_filter_type);
        }
    }

    /// `ixgbe_write_uc_addr_list()` for the PF pool: secondary addresses
    /// from `RAR[1]` up, the rest cleared. `false` if they do not fit
    /// (Linux then turns on unicast promiscuous).
    pub fn write_uc_addr_list<H: Sleep + Diag + ?Sized, M: Mmio>(
        &self,
        hw: &Hw<'_, H, M>,
        addrs: &[[u8; 6]],
    ) -> Result<bool> {
        if addrs.len() > self.rar_entries - 1 {
            return Ok(false);
        }
        for (i, a) in addrs.iter().enumerate() {
            self.set_rar(hw, i + 1, a, Some(0))?;
        }
        for i in addrs.len() + 1..self.rar_entries {
            if hw.read(rah(i)).is_set(Rah::AV) {
                self.clear_rar(hw, i)?;
            }
        }
        Ok(true)
    }
}

/// `ixgbe_set_vmdq_generic()`: route `RAR[rar]` to pool `vmdq`.
pub fn set_vmdq<H: Sleep + Diag + ?Sized, M: Mmio>(hw: &Hw<'_, H, M>, rar: usize, vmdq: u8) {
    if vmdq < 32 {
        hw.modify(mpsar_lo(rar), |v| v | (1 << vmdq));
    } else {
        hw.modify(mpsar_hi(rar), |v| v | (1 << (vmdq - 32)));
    }
}

/// `ixgbe_clear_vmdq_generic(.., IXGBE_CLEAR_VMDQ_ALL)`.
pub fn clear_vmdq<H: Sleep + Diag + ?Sized, M: Mmio>(hw: &Hw<'_, H, M>, rar: usize) {
    let lo = hw.read(mpsar_lo(rar));
    let hi = hw.read(mpsar_hi(rar));
    if lo == 0 && hi == 0 {
        return;
    }
    hw.write(mpsar_lo(rar), 0);
    hw.write(mpsar_hi(rar), 0);
}

/// `ixgbe_clear_vfta_generic()`: every `VFTA` word to zero (the `VLVF`
/// pool filters are SR-IOV's and not touched here).
pub fn clear_vfta<H: Sleep + Diag + ?Sized, M: Mmio>(hw: &Hw<'_, H, M>) {
    for i in 0..hw.mac.vft_size {
        hw.write(vfta(i), 0);
    }
}

/// `ixgbe_set_vfta_generic()`'s `VFTA` half: set or clear `vid`'s bit,
/// writing only when it changes.
pub fn set_vfta<H: Sleep + Diag + ?Sized, M: Mmio>(hw: &Hw<'_, H, M>, vid: u16, on: bool) {
    let (index, bit) = vfta_index(vid);
    let cur = hw.read(vfta(index));
    let next = if on { cur | bit } else { cur & !bit };
    if next != cur {
        hw.write(vfta(index), next);
    }
}

#[cfg(test)]
mod tests {
    use intel_eth::filters::{mc_hash, mta_position};

    /// `ixgbe_mta_vector()` for `mc_filter_type` 0: bits 47:36.
    #[test]
    fn multicast_vector_is_ixgbes() {
        let a = [0x01, 0x00, 0x5E, 0x00, 0x00, 0xFB];
        let v = mc_hash(&a, 0, 128);
        assert_eq!(v, (0xFBu32 << 4) & 0xFFF, "bits 47:36 of 01:00:5e:00:00:fb");
        assert_eq!(
            mta_position(v, 128),
            (((v >> 5) & 0x7F) as usize, 1 << (v & 0x1F))
        );
    }
}
