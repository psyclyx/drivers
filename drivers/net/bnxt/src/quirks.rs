//! `bnxt_pci_tbl` and `board_info[]` as data, and the chip-generation
//! ladder keyed on the chip number VER_GET reports (Linux `bnxt.c`,
//! `bnxt.h` `CHIP_NUM_*`, `BNXT_CHIP_P4()`, `BNXT_CHIP_P5()`,
//! `BNXT_CHIP_P7()`).
//!
//! The PCI id says what the function is (a partition, a virtual
//! function); the generation, which decides the doorbell format, ring
//! groups versus notification queues and double doorbells, is the
//! firmware's to report and lands in
//! [`Detected`](crate::ctrl::Detected).

use hw::{PciKey, flags};

use crate::wire::db::DbFormat;

/// `PCI_VENDOR_ID_BROADCOM`.
pub const BROADCOM: u16 = 0x14e4;

flags! {
    /// What the id table says about a function.
    pub struct Quirks(u32) {
        /// A virtual function (`NETXTREME_*_VF`): configures itself with
        /// FUNC_VF_CFG and has the VF doorbell offset on P5.
        IS_VF = 0, "BNXT_VF";
        /// An NPAR partition (`*_NPAR`): one of several PFs on a port.
        NPAR = 1, "BCM*_NPAR";
        /// A Hyper-V virtual function (`*_VF_HV`).
        HV = 2, "NETXTREME_*_VF_HV";
    }
}

/// One row of `bnxt_pci_tbl`, with its `board_info[]` name.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct Board {
    /// The device id.
    pub device: u16,
    /// `board_info[].name`.
    pub name: &'static str,
    /// Its flags.
    pub quirks: Quirks,
}

const fn pf(device: u16, name: &'static str) -> Board {
    Board {
        device,
        name,
        quirks: Quirks::NONE,
    }
}

const fn npar(device: u16, name: &'static str) -> Board {
    Board {
        device,
        name,
        quirks: Quirks::NPAR,
    }
}

const fn vf(device: u16, name: &'static str) -> Board {
    Board {
        device,
        name,
        quirks: Quirks::IS_VF,
    }
}

const fn vf_hv(device: u16, name: &'static str) -> Board {
    Board {
        device,
        name,
        quirks: Quirks(Quirks::IS_VF.0 | Quirks::HV.0),
    }
}

const E_VF: &str = "Broadcom NetXtreme-E Ethernet Virtual Function";
const C_VF: &str = "Broadcom NetXtreme-C Ethernet Virtual Function";
const C_VF_HV: &str = "Broadcom NetXtreme-C Virtual Function for Hyper-V";
const E_VF_HV: &str = "Broadcom NetXtreme-E Virtual Function for Hyper-V";
const P5_VF: &str = "Broadcom BCM5750X NetXtreme-E Ethernet Virtual Function";
const P5_VF_HV: &str = "Broadcom BCM5750X NetXtreme-E Virtual Function for Hyper-V";

/// `bnxt_pci_tbl`, in Linux's order (vendor Broadcom throughout; the VF
/// rows are Linux's `CONFIG_BNXT_SRIOV` ones).
pub const BOARDS: [Board; 73] = [
    npar(0x1604, "Broadcom BCM5745x NetXtreme-E Ethernet Partition"),
    npar(0x1605, "Broadcom BCM5745x NetXtreme-E Ethernet Partition"),
    pf(
        0x1614,
        "Broadcom BCM57454 NetXtreme-E 10Gb/25Gb/40Gb/50Gb/100Gb Ethernet",
    ),
    npar(0x16c0, "Broadcom BCM57417 NetXtreme-E Ethernet Partition"),
    pf(0x16c8, "Broadcom BCM57301 NetXtreme-C 10Gb Ethernet"),
    pf(0x16c9, "Broadcom BCM57302 NetXtreme-C 10Gb/25Gb Ethernet"),
    pf(
        0x16ca,
        "Broadcom BCM57304 NetXtreme-C 10Gb/25Gb/40Gb/50Gb Ethernet",
    ),
    npar(0x16cc, "Broadcom BCM57417 NetXtreme-E Ethernet Partition"),
    pf(0x16cd, "Broadcom BCM58700 Nitro 1Gb/2.5Gb/10Gb Ethernet"),
    pf(0x16ce, "Broadcom BCM57311 NetXtreme-C 10Gb Ethernet"),
    pf(0x16cf, "Broadcom BCM57312 NetXtreme-C 10Gb/25Gb Ethernet"),
    pf(0x16d0, "Broadcom BCM57402 NetXtreme-E 10Gb Ethernet"),
    pf(0x16d1, "Broadcom BCM57404 NetXtreme-E 10Gb/25Gb Ethernet"),
    pf(0x16d2, "Broadcom BCM57406 NetXtreme-E 10GBase-T Ethernet"),
    npar(0x16d4, "Broadcom BCM57402 NetXtreme-E Ethernet Partition"),
    pf(0x16d5, "Broadcom BCM57407 NetXtreme-E 10GBase-T Ethernet"),
    pf(0x16d6, "Broadcom BCM57412 NetXtreme-E 10Gb Ethernet"),
    pf(0x16d7, "Broadcom BCM57414 NetXtreme-E 10Gb/25Gb Ethernet"),
    pf(0x16d8, "Broadcom BCM57416 NetXtreme-E 10GBase-T Ethernet"),
    pf(0x16d9, "Broadcom BCM57417 NetXtreme-E 10GBase-T Ethernet"),
    npar(0x16de, "Broadcom BCM57412 NetXtreme-E Ethernet Partition"),
    pf(
        0x16df,
        "Broadcom BCM57314 NetXtreme-C 10Gb/25Gb/40Gb/50Gb Ethernet",
    ),
    pf(0x16e2, "Broadcom BCM57417 NetXtreme-E 10Gb/25Gb Ethernet"),
    pf(0x16e3, "Broadcom BCM57416 NetXtreme-E 10Gb Ethernet"),
    npar(0x16e7, "Broadcom BCM57404 NetXtreme-E Ethernet Partition"),
    npar(0x16e8, "Broadcom BCM57406 NetXtreme-E Ethernet Partition"),
    pf(0x16e9, "Broadcom BCM57407 NetXtreme-E 25Gb Ethernet"),
    npar(0x16ea, "Broadcom BCM57407 NetXtreme-E Ethernet Partition"),
    npar(0x16eb, "Broadcom BCM57412 NetXtreme-E Ethernet Partition"),
    npar(0x16ec, "Broadcom BCM57414 NetXtreme-E Ethernet Partition"),
    npar(0x16ed, "Broadcom BCM57414 NetXtreme-E Ethernet Partition"),
    npar(0x16ee, "Broadcom BCM57416 NetXtreme-E Ethernet Partition"),
    npar(0x16ef, "Broadcom BCM57416 NetXtreme-E Ethernet Partition"),
    pf(
        0x16f0,
        "Broadcom BCM58808 NetXtreme-S 10Gb/25Gb/40Gb/50Gb/100Gb Ethernet",
    ),
    pf(
        0x16f1,
        "Broadcom BCM57452 NetXtreme-E 10Gb/25Gb/40Gb/50Gb Ethernet",
    ),
    pf(
        0x1750,
        "Broadcom BCM57508 NetXtreme-E 10Gb/25Gb/50Gb/100Gb/200Gb Ethernet",
    ),
    pf(
        0x1751,
        "Broadcom BCM57504 NetXtreme-E 10Gb/25Gb/50Gb/100Gb/200Gb Ethernet",
    ),
    pf(
        0x1752,
        "Broadcom BCM57502 NetXtreme-E 10Gb/25Gb/50Gb Ethernet",
    ),
    pf(
        0x1760,
        "Broadcom BCM57608 NetXtreme-E 10Gb/25Gb/50Gb/100Gb/200Gb/400Gb Ethernet",
    ),
    pf(
        0x1761,
        "Broadcom BCM57604 NetXtreme-E 10Gb/25Gb/50Gb/100Gb/200Gb Ethernet",
    ),
    pf(
        0x1762,
        "Broadcom BCM57602 NetXtreme-E 10Gb/25Gb/50Gb/100Gb Ethernet",
    ),
    pf(
        0x1763,
        "Broadcom BCM57601 NetXtreme-E 10Gb/25Gb/50Gb/100Gb/200Gb/400Gb Ethernet",
    ),
    npar(0x1800, "Broadcom BCM57502 NetXtreme-E Ethernet Partition"),
    npar(0x1801, "Broadcom BCM57504 NetXtreme-E Ethernet Partition"),
    npar(0x1802, "Broadcom BCM57508 NetXtreme-E Ethernet Partition"),
    npar(0x1803, "Broadcom BCM57502 NetXtreme-E Ethernet Partition"),
    npar(0x1804, "Broadcom BCM57504 NetXtreme-E Ethernet Partition"),
    npar(0x1805, "Broadcom BCM57508 NetXtreme-E Ethernet Partition"),
    pf(
        0xd802,
        "Broadcom BCM58802 NetXtreme-S 10Gb/25Gb/40Gb/50Gb Ethernet",
    ),
    pf(
        0xd804,
        "Broadcom BCM58804 NetXtreme-S 10Gb/25Gb/40Gb/50Gb/100Gb Ethernet",
    ),
    vf(0x1606, E_VF),
    vf_hv(0x1607, E_VF_HV),
    vf_hv(0x1608, E_VF_HV),
    vf(0x1609, E_VF),
    vf_hv(0x16bd, E_VF_HV),
    vf(0x16c1, E_VF),
    vf_hv(0x16c2, C_VF_HV),
    vf_hv(0x16c3, C_VF_HV),
    vf_hv(0x16c4, E_VF_HV),
    vf_hv(0x16c5, E_VF_HV),
    vf(0x16cb, C_VF),
    vf(0x16d3, E_VF),
    vf(0x16dc, E_VF),
    vf(0x16e1, C_VF),
    vf(0x16e5, C_VF),
    vf_hv(0x16e6, C_VF_HV),
    vf(0x1806, P5_VF),
    vf(0x1807, P5_VF),
    vf_hv(0x1808, P5_VF_HV),
    vf_hv(0x1809, P5_VF_HV),
    vf(0x1819, "Broadcom BCM5760X Virtual Function"),
    vf_hv(0x181b, "Broadcom BCM5760X Virtual Function for Hyper-V"),
    vf(0xd800, "Broadcom NetXtreme-S Ethernet Virtual Function"),
];

/// The row Linux would bind `key` with, if any.
#[must_use]
pub fn board_for(key: PciKey) -> Option<Board> {
    if key.id.vendor != BROADCOM {
        return None;
    }
    BOARDS.iter().copied().find(|b| b.device == key.id.device)
}

/// The flags of `key`'s row (none when Linux would not bind it).
#[must_use]
pub fn quirks_for(key: PciKey) -> Quirks {
    board_for(key).map_or(Quirks::NONE, |b| b.quirks)
}

/// A chip generation, as the doorbells and the ring topology see it.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum Gen {
    /// BCM5730x/5740x and Nitro A0: not `BNXT_CHIP_P4_PLUS`, so every
    /// doorbell is written twice (`BNXT_FLAG_DOUBLE_DB`).
    P3,
    /// BCM5731x/5741x/5745x/588xx/58700 (`BNXT_CHIP_P4()`).
    P4,
    /// BCM5750x, Thor (`BNXT_CHIP_P5()`): 64-bit doorbells, NQs.
    P5,
    /// BCM5760x, Thor 2 (`BNXT_CHIP_P7()`): epochs and toggles too.
    P7,
}

impl Gen {
    /// `BNXT_FLAG_CHIP_P5_PLUS`.
    #[must_use]
    pub const fn is_p5_plus(self) -> bool {
        matches!(self, Self::P5 | Self::P7)
    }
    /// The doorbell format.
    #[must_use]
    pub const fn db_format(self) -> DbFormat {
        match self {
            Self::P3 => DbFormat::Legacy { double: true },
            Self::P4 => DbFormat::Legacy { double: false },
            Self::P5 => DbFormat::P5,
            Self::P7 => DbFormat::P7,
        }
    }
}

/// One row of the chip ladder.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct ChipInfo {
    /// `chip_num`.
    pub chip_num: u16,
    /// `CHIP_NUM_*` name.
    pub name: &'static str,
    /// Generation.
    pub generation: Gen,
}

const fn chip(chip_num: u16, name: &'static str, generation: Gen) -> ChipInfo {
    ChipInfo {
        chip_num,
        name,
        generation,
    }
}

/// `CHIP_NUM_*` with the generation the `BNXT_CHIP_*` macros give it.
pub const CHIPS: [ChipInfo; 29] = [
    chip(0x16c8, "57301", Gen::P3),
    chip(0x16c9, "57302", Gen::P3),
    chip(0x16ca, "57304", Gen::P3),
    chip(0x16d0, "57402", Gen::P3),
    chip(0x16d1, "57404", Gen::P3),
    chip(0x16d2, "57406", Gen::P3),
    chip(0x16d5, "57407", Gen::P3),
    chip(0x16cd, "58700", Gen::P4),
    chip(0x16ce, "57311", Gen::P4),
    chip(0x16cf, "57312", Gen::P4),
    chip(0x16df, "57314", Gen::P4),
    chip(0x16e0, "57317", Gen::P4),
    chip(0x16d6, "57412", Gen::P4),
    chip(0x16d7, "57414", Gen::P4),
    chip(0x16d8, "57416", Gen::P4),
    chip(0x16d9, "57417", Gen::P4),
    chip(0x16da, "57412L", Gen::P4),
    chip(0x16db, "57414L", Gen::P4),
    chip(0xd730, "5745X", Gen::P4),
    chip(0xc452, "57452", Gen::P4),
    chip(0xc454, "57454", Gen::P4),
    chip(0xd802, "58802", Gen::P4),
    chip(0xd804, "58804", Gen::P4),
    chip(0xd808, "58808", Gen::P4),
    chip(0x1750, "57508", Gen::P5),
    chip(0x1751, "57504", Gen::P5),
    chip(0x1752, "57502", Gen::P5),
    chip(0x1760, "57608", Gen::P7),
    chip(0x0000, "unknown", Gen::P3),
];

/// The generation of `chip_num` (`rev`, `metal` from VER_GET): Nitro A0
/// (58700 revision 0, metal 0) is not P4; an unknown chip is treated as
/// Linux treats it, not P4.
#[must_use]
pub fn gen_for(chip_num: u16, rev: u8, metal: u8) -> Gen {
    if chip_num == 0x16cd && rev == 0 && metal == 0 {
        return Gen::P3;
    }
    CHIPS
        .iter()
        .find(|c| c.chip_num == chip_num)
        .map_or(Gen::P3, |c| c.generation)
}

#[cfg(test)]
mod tests {
    use super::*;
    use hw::PciId;
    use std::vec::Vec;

    #[test]
    fn table_rows() {
        let k = |d| PciKey::new(PciId::new(BROADCOM, d));
        assert!(
            board_for(k(0x1750))
                .unwrap()
                .name
                .starts_with("Broadcom BCM57508")
        );
        assert!(quirks_for(k(0x1806)).contains(Quirks::IS_VF));
        assert!(quirks_for(k(0x1808)).contains(Quirks::HV));
        assert!(quirks_for(k(0x1802)).contains(Quirks::NPAR));
        assert!(board_for(k(0x1234)).is_none());
        assert!(board_for(PciKey::new(PciId::new(0x8086, 0x1750))).is_none());
        let mut ids: Vec<u16> = BOARDS.iter().map(|b| b.device).collect();
        ids.sort_unstable();
        ids.dedup();
        assert_eq!(ids.len(), BOARDS.len());
    }

    #[test]
    fn generations() {
        assert_eq!(gen_for(0x1750, 1, 0), Gen::P5);
        assert_eq!(gen_for(0x1760, 0, 0), Gen::P7);
        assert_eq!(gen_for(0x16d7, 1, 0), Gen::P4);
        assert_eq!(gen_for(0x16c8, 1, 0), Gen::P3);
        assert_eq!(gen_for(0x16cd, 0, 0), Gen::P3);
        assert_eq!(gen_for(0x16cd, 1, 0), Gen::P4);
        assert_eq!(gen_for(0xbeef, 0, 0), Gen::P3);
        assert_eq!(Gen::P3.db_format(), DbFormat::Legacy { double: true });
    }
}
