//! `pl011_ids[]` and `struct vendor_data`: which silicon this is and what
//! differs (`amba-pl011.c`).

use pure_hw::AmbaId;

use crate::regs::{self, Ifls, LcrH};

/// Where the line-control registers live (`vendor_data.reg_offset`): the
/// ARM layout has one `LCRH`, the ST layout splits receive and transmit.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Hash)]
pub enum RegMap {
    /// `pl011_std_offsets`.
    Std,
    /// `pl011_st_offsets`: `LCRH_RX` at `0x1c`, `LCRH_TX` at `0x2c`.
    St,
}

impl RegMap {
    /// `REG_LCRH_RX`.
    #[must_use]
    pub const fn lcrh_rx(self) -> pure_hw::Reg<LcrH> {
        match self {
            RegMap::Std => regs::LCRH,
            RegMap::St => regs::ST_LCRH_RX,
        }
    }
    /// `REG_LCRH_TX`.
    #[must_use]
    pub const fn lcrh_tx(self) -> pure_hw::Reg<LcrH> {
        regs::LCRH
    }
    /// `pl011_split_lcrh`: are the two line-control registers distinct?
    #[must_use]
    pub const fn split_lcrh(self) -> bool {
        matches!(self, RegMap::St)
    }
}

/// `struct vendor_data`.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct Vendor {
    /// Register layout.
    pub regs: RegMap,
    /// `ifls`: the FIFO trigger levels `pl011_startup` programs.
    pub ifls: Ifls,
    /// `fr_busy`: the flag that means "still transmitting".
    pub fr_busy: u32,
    /// `access_32b`: registers are only accessible as 32-bit words.
    pub access_32b: bool,
    /// `oversampling`: `OVSFACT` doubles the maximum baud.
    pub oversampling: bool,
    /// `dma_threshold`: `DMAWM` exists.
    pub dma_threshold: bool,
    /// `cts_event_workaround`: the ST `ICR` dummy writes before W1C.
    pub cts_event_workaround: bool,
    /// `always_enabled`: the UART may not be disabled (SBSA).
    pub always_enabled: bool,
    /// `fixed_options`: line settings cannot be changed (SBSA).
    pub fixed_options: bool,
    /// `skip_ibrd_fbrd`: the divisors are not written (NVIDIA reprograms the clock).
    pub skip_ibrd_fbrd: bool,
    /// `set_uartclk_rate`: the clock follows the baud rate (NVIDIA).
    pub set_uartclk_rate: bool,
    /// FIFO depth (`get_fifosize_*`).
    pub fifosize: FifoDepth,
}

/// How deep the FIFOs are (`vendor_data.get_fifosize`).
#[derive(Debug, Clone, Copy, PartialEq, Eq, Hash)]
pub enum FifoDepth {
    /// `get_fifosize_arm`: 16 entries before revision 3, 32 from it.
    ArmByRevision,
    /// A fixed depth (`get_fifosize_st` 64, `get_fifosize_nvidia` 32; the
    /// SBSA UART has no `PeriphID` and `sbsa_uart_probe` defaults to 32).
    Fixed(u16),
}

impl FifoDepth {
    /// The depth for a part of `revision` (`amba_rev`).
    #[must_use]
    pub const fn depth(self, revision: u32) -> u16 {
        match self {
            FifoDepth::ArmByRevision => {
                if revision < 3 {
                    16
                } else {
                    32
                }
            }
            FifoDepth::Fixed(n) => n,
        }
    }
}

/// `vendor_arm`.
pub const VENDOR_ARM: Vendor = Vendor {
    regs: RegMap::Std,
    ifls: Ifls::HALF_ARM,
    fr_busy: 1 << 3, // UART01x_FR_BUSY
    access_32b: false,
    oversampling: false,
    dma_threshold: false,
    cts_event_workaround: false,
    always_enabled: false,
    fixed_options: false,
    skip_ibrd_fbrd: false,
    set_uartclk_rate: false,
    fifosize: FifoDepth::ArmByRevision,
};

/// `vendor_st`.
pub const VENDOR_ST: Vendor = Vendor {
    regs: RegMap::St,
    ifls: Ifls::HALF_ST,
    fr_busy: 1 << 3, // UART01x_FR_BUSY
    access_32b: false,
    oversampling: true,
    dma_threshold: true,
    cts_event_workaround: true,
    always_enabled: false,
    fixed_options: false,
    skip_ibrd_fbrd: false,
    set_uartclk_rate: false,
    fifosize: FifoDepth::Fixed(64),
};

/// `vendor_nvidia`.
pub const VENDOR_NVIDIA: Vendor = Vendor {
    regs: RegMap::Std,
    ifls: Ifls::HALF_ARM,
    fr_busy: 1 << 3, // UART01x_FR_BUSY
    access_32b: false,
    oversampling: false,
    dma_threshold: false,
    cts_event_workaround: false,
    always_enabled: false,
    fixed_options: false,
    skip_ibrd_fbrd: true,
    set_uartclk_rate: true,
    fifosize: FifoDepth::Fixed(32),
};

/// `vendor_sbsa`: the Server Base System Architecture generic UART, a
/// PL011 subset with no clock, no divisors and no `PeriphID`.
pub const VENDOR_SBSA: Vendor = Vendor {
    regs: RegMap::Std,
    ifls: Ifls(0),
    fr_busy: 1 << 3, // UART01x_FR_BUSY
    access_32b: true,
    oversampling: false,
    dma_threshold: false,
    cts_event_workaround: false,
    always_enabled: true,
    fixed_options: true,
    skip_ibrd_fbrd: false,
    set_uartclk_rate: false,
    fifosize: FifoDepth::Fixed(32),
};

/// One row of an AMBA id table (`struct amba_id`).
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct AmbaMatch {
    /// `id`.
    pub id: u32,
    /// `mask`.
    pub mask: u32,
    /// `data`.
    pub vendor: Vendor,
}

/// `pl011_ids[]`, less the ZTE row: its register layout (`pl011_zte_offsets`)
/// moves every register and is not implemented here.
pub const PL011_IDS: &[AmbaMatch] = &[
    AmbaMatch {
        id: 0x0004_1011,
        mask: 0x000f_ffff,
        vendor: VENDOR_ARM,
    },
    AmbaMatch {
        id: 0x0038_0802,
        mask: 0x00ff_ffff,
        vendor: VENDOR_ST,
    },
    AmbaMatch {
        id: 0x0006_b011,
        mask: 0x000f_ffff,
        vendor: VENDOR_NVIDIA,
    },
];

/// The ZTE row's invented id (`0x0008c011`), reported as unsupported.
pub const ZTE_ID: u32 = 0x0008_c011;
/// The ZTE row's mask.
pub const ZTE_MASK: u32 = 0x000f_ffff;

/// The vendor row for a peripheral id (`amba_lookup`), `None` if
/// `uart-pl011` would not bind it (or it is the ZTE layout).
#[must_use]
pub fn vendor_for(id: AmbaId) -> Option<Vendor> {
    PL011_IDS
        .iter()
        .find(|m| id.matches(m.id, m.mask))
        .map(|m| m.vendor)
}

/// Is this the ZTE UART Linux binds through `pl011_zte_offsets`?
#[must_use]
pub const fn is_zte(id: AmbaId) -> bool {
    id.matches(ZTE_ID, ZTE_MASK)
}

/// `sbsa_uart_probe`'s default baud when ACPI gives none.
pub const SBSA_DEFAULT_BAUD: u32 = 115_200;

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn table() {
        let qemu = AmbaId(0x0014_1011);
        let v = vendor_for(qemu).unwrap();
        assert_eq!(v, VENDOR_ARM);
        assert_eq!(v.fifosize.depth(qemu.revision()), 16);
        assert_eq!(v.fifosize.depth(3), 32);
        assert_eq!(
            vendor_for(AmbaId(0x0038_0802)).map(|v| v.regs),
            Some(RegMap::St)
        );
        assert_eq!(VENDOR_ST.fifosize.depth(0), 64);
        assert_eq!(
            vendor_for(AmbaId(0x0006_b011)).map(|v| v.skip_ibrd_fbrd),
            Some(true)
        );
        assert_eq!(VENDOR_NVIDIA.fifosize.depth(0), 32);
        assert_eq!(VENDOR_SBSA.fifosize.depth(0), 32);
        assert!(
            vendor_for(AmbaId(0x0004_1031)).is_none(),
            "a PL031 is not a UART"
        );
        assert!(vendor_for(AmbaId(ZTE_ID)).is_none() && is_zte(AmbaId(ZTE_ID)));
        assert!(!is_zte(qemu));
        assert_eq!(RegMap::St.lcrh_rx().offset, 0x1c);
        assert_eq!(RegMap::St.lcrh_tx().offset, 0x2c);
        assert_eq!(RegMap::Std.lcrh_rx().offset, 0x2c);
        assert!(RegMap::St.split_lcrh() && !RegMap::Std.split_lcrh());
        const { assert!(VENDOR_SBSA.always_enabled && VENDOR_SBSA.fixed_options) };
        assert_eq!(SBSA_DEFAULT_BAUD, 115_200);
        assert_eq!(PL011_IDS.len(), 3);
    }
}
