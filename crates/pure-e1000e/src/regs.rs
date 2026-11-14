//! Register map of the e1000e MAC family (Linux `regs.h`, `defines.h`,
//! `82571.h`, `ich8lan.h`; Intel 82574L datasheet §10, 82571EB datasheet
//! §13).
//!
//! Offsets are bytes from the start of BAR0. Names match the Linux
//! `E1000_*` defines with the prefix dropped, so `E1000_CTRL_RST` is
//! [`Ctrl::RST`] and `E1000_TDT(0)` is [`tdt`]`(0)`. Every register the
//! driver touches is here; registers only a model needs (statistics) are
//! listed as plain offsets.

use pure_hw::{Reg, bitfield};

// ---------------------------------------------------------------------------
// General
// ---------------------------------------------------------------------------

/// Device Control (`E1000_CTRL`).
pub const CTRL: Reg<Ctrl> = Reg::new(0x00000);
/// Device Status (`E1000_STATUS`), mostly read-only; `LAN_INIT_DONE` and
/// `PHYRA` are cleared by writing them back as 0 (ICH).
pub const STATUS: Reg<Status> = Reg::new(0x00008);
/// EEPROM/Flash Control (`E1000_EECD`).
pub const EECD: Reg<Eecd> = Reg::new(0x00010);
/// EEPROM Read (`E1000_EERD`).
pub const EERD: Reg<Eerd> = Reg::new(0x00014);
/// Extended Device Control (`E1000_CTRL_EXT`).
pub const CTRL_EXT: Reg<CtrlExt> = Reg::new(0x00018);
/// `PCICFG_DESC_RING_STATUS`: the PCI configuration word
/// `e1000_flush_desc_rings()` reads (SPT+).
pub const PCICFG_DESC_RING_STATUS: u16 = 0xe4;
/// `FLUSH_DESC_REQUIRED` in `PCICFG_DESC_RING_STATUS`: the descriptor rings
/// must be flushed before the reset.
pub const FLUSH_DESC_REQUIRED: u16 = 0x100;
/// Flash Access (`E1000_FLA`).
pub const FLA: Reg<u32> = Reg::new(0x0001C);
/// MDI Control (`E1000_MDIC`).
pub const MDIC: Reg<Mdic> = Reg::new(0x00020);
/// SerDes Control (`E1000_SCTL`).
pub const SCTL: Reg<u32> = Reg::new(0x00024);
/// Flow Control Address Low (`E1000_FCAL`).
pub const FCAL: Reg<u32> = Reg::new(0x00028);
/// Flow Control Address High (`E1000_FCAH`).
pub const FCAH: Reg<u32> = Reg::new(0x0002C);
/// Future Extended (`E1000_FEXT`, aliases FCAH on ICH parts).
pub const FEXT: Reg<u32> = Reg::new(0x0002C);
/// Future Extended NVM (`E1000_FEXTNVM`, aliases FCAL on ICH parts).
pub const FEXTNVM: Reg<u32> = Reg::new(0x00028);
/// Future Extended NVM 3 (`E1000_FEXTNVM3`).
pub const FEXTNVM3: Reg<u32> = Reg::new(0x0003C);
/// Future Extended NVM 4 (`E1000_FEXTNVM4`, aliases SCTL).
pub const FEXTNVM4: Reg<u32> = Reg::new(0x00024);
/// Future Extended NVM 6 (`E1000_FEXTNVM6`, aliases EECD on PCH-LPT).
pub const FEXTNVM6: Reg<u32> = Reg::new(0x00010);
/// Future Extended NVM 7 (`E1000_FEXTNVM7`).
pub const FEXTNVM7: Reg<u32> = Reg::new(0x000E4);
/// Future Extended NVM 9 (`E1000_FEXTNVM9`).
pub const FEXTNVM9: Reg<u32> = Reg::new(0x5BB4);
/// Future Extended NVM 11 (`E1000_FEXTNVM11`).
pub const FEXTNVM11: Reg<u32> = Reg::new(0x5BBC);
/// Future Extended NVM 12 (`E1000_FEXTNVM12`).
pub const FEXTNVM12: Reg<u32> = Reg::new(0x5BC0);
/// PCIe Analog Config (`E1000_PCIEANACFG`).
pub const PCIEANACFG: Reg<u32> = Reg::new(0x00F18);
/// Flow Control Type (`E1000_FCT`).
pub const FCT: Reg<u32> = Reg::new(0x00030);
/// MAC-PHY (Kumeran) interface (`E1000_KMRNCTRLSTA`).
pub const KMRNCTRLSTA: Reg<Kmrn> = Reg::new(0x00034);
/// VLAN Ether Type (`E1000_VET`).
pub const VET: Reg<u32> = Reg::new(0x00038);
/// Interrupt Cause Read (`E1000_ICR`), read-to-clear.
pub const ICR: Reg<Icr> = Reg::new(0x000C0);
/// Interrupt Throttling Rate (`E1000_ITR`).
pub const ITR: Reg<u32> = Reg::new(0x000C4);
/// Interrupt Cause Set (`E1000_ICS`), write-only.
pub const ICS: Reg<Icr> = Reg::new(0x000C8);
/// Interrupt Mask Set/Read (`E1000_IMS`).
pub const IMS: Reg<Icr> = Reg::new(0x000D0);
/// Interrupt Mask Clear (`E1000_IMC`), write-only.
pub const IMC: Reg<Icr> = Reg::new(0x000D8);
/// Extended Interrupt Auto Clear, 82574 (`E1000_EIAC_82574`).
pub const EIAC_82574: Reg<u32> = Reg::new(0x000DC);
/// Interrupt Acknowledge Auto Mask (`E1000_IAM`).
pub const IAM: Reg<u32> = Reg::new(0x000E0);
/// Interrupt Vector Allocation, 82574 (`E1000_IVAR`).
pub const IVAR: Reg<Ivar> = Reg::new(0x000E4);
/// Latency Tolerance Reporting, PCH-LPT (`E1000_LTRV`).
pub const LTRV: Reg<u32> = Reg::new(0x000F8);
/// Receive Control (`E1000_RCTL`).
pub const RCTL: Reg<Rctl> = Reg::new(0x00100);
/// Flow Control Transmit Timer Value (`E1000_FCTTV`).
pub const FCTTV: Reg<u32> = Reg::new(0x00170);
/// Tx Configuration Word (`E1000_TXCW`), fiber/serdes.
pub const TXCW: Reg<Txcw> = Reg::new(0x00178);
/// Rx Configuration Word (`E1000_RXCW`), fiber/serdes, read-only.
pub const RXCW: Reg<Rxcw> = Reg::new(0x00180);
/// Transmit Control (`E1000_TCTL`).
pub const TCTL: Reg<Tctl> = Reg::new(0x00400);
/// Extended Transmit Control (`E1000_TCTL_EXT`).
pub const TCTL_EXT: Reg<u32> = Reg::new(0x00404);
/// Transmit Inter-Packet Gap (`E1000_TIPG`).
pub const TIPG: Reg<Tipg> = Reg::new(0x00410);
/// Adaptive Interframe Spacing Throttle (`E1000_AIT`).
pub const AIT: Reg<u32> = Reg::new(0x00458);
/// LED Control (`E1000_LEDCTL`).
pub const LEDCTL: Reg<u32> = Reg::new(0x00E00);
/// Extended Configuration Control (`E1000_EXTCNF_CTRL`).
pub const EXTCNF_CTRL: Reg<ExtcnfCtrl> = Reg::new(0x00F00);
/// Extended Configuration Size (`E1000_EXTCNF_SIZE`).
pub const EXTCNF_SIZE: Reg<u32> = Reg::new(0x00F08);
/// PHY Control in CSR space (`E1000_PHY_CTRL`, also `E1000_POEMB`).
pub const PHY_CTRL: Reg<PhyCtrl> = Reg::new(0x00F10);
/// IOSF packet control, SPT (`E1000_IOSFPC`).
pub const IOSFPC: Reg<u32> = Reg::new(0x00F28);
/// Packet Buffer Allocation (`E1000_PBA`).
pub const PBA: Reg<Pba> = Reg::new(0x01000);
/// Packet Buffer Size (`E1000_PBS`).
pub const PBS: Reg<u32> = Reg::new(0x01008);
/// Packet Buffer ECC Status (`E1000_PBECCSTS`).
pub const PBECCSTS: Reg<u32> = Reg::new(0x0100C);
/// Manageability EEPROM Control (`E1000_EEMNGCTL`).
pub const EEMNGCTL: Reg<u32> = Reg::new(0x01010);
/// EEPROM Write (`E1000_EEWR`).
pub const EEWR: Reg<Eerd> = Reg::new(0x0102C);
/// Flash Opcode (`E1000_FLOP`).
pub const FLOP: Reg<u32> = Reg::new(0x0103C);
/// PBA ECC (`E1000_PBA_ECC`), 82571.
pub const PBA_ECC: Reg<u32> = Reg::new(0x01100);
/// Early Receive Threshold (`E1000_ERT`).
pub const ERT: Reg<u32> = Reg::new(0x02008);
/// Flow Control Receive Threshold Low (`E1000_FCRTL`).
pub const FCRTL: Reg<u32> = Reg::new(0x02160);
/// Flow Control Receive Threshold High (`E1000_FCRTH`).
pub const FCRTH: Reg<u32> = Reg::new(0x02168);
/// Packet Split Receive Control (`E1000_PSRCTL`).
pub const PSRCTL: Reg<u32> = Reg::new(0x02170);
/// Receive Delay Timer (`E1000_RDTR`).
pub const RDTR: Reg<u32> = Reg::new(0x02820);
/// Receive Interrupt Absolute Delay (`E1000_RADV`).
pub const RADV: Reg<u32> = Reg::new(0x0282C);
/// AFE Band Gap Transmit Ref Data (`E1000_KABGTXD`).
pub const KABGTXD: Reg<u32> = Reg::new(0x03004);
/// Transmit Interrupt Delay Value (`E1000_TIDV`).
pub const TIDV: Reg<u32> = Reg::new(0x03820);
/// Transmit Absolute Interrupt Delay (`E1000_TADV`).
pub const TADV: Reg<u32> = Reg::new(0x0382C);
/// PCS Link Control (`E1000_PCS_LCTL`).
pub const PCS_LCTL: Reg<u32> = Reg::new(0x04208);
/// PCS Link Status (`E1000_PCS_LSTAT`).
pub const PCS_LSTAT: Reg<u32> = Reg::new(0x0420C);
/// PCS Autoneg Advertisement (`E1000_PCS_ANADV`).
pub const PCS_ANADV: Reg<u32> = Reg::new(0x04218);
/// PCS Link Partner Ability (`E1000_PCS_LPAB`).
pub const PCS_LPAB: Reg<u32> = Reg::new(0x0421C);
/// Receive Checksum Control (`E1000_RXCSUM`).
pub const RXCSUM: Reg<Rxcsum> = Reg::new(0x05000);
/// Receive Filter Control (`E1000_RFCTL`).
pub const RFCTL: Reg<Rfctl> = Reg::new(0x05008);
/// Multicast Table Array base (`E1000_MTA`); see [`mta`].
pub const MTA_BASE: usize = 0x05200;
/// Receive Address base (`E1000_RA`); see [`ral`]/[`rah`].
pub const RA_BASE: usize = 0x05400;
/// Shared Receive Address base (`E1000_SHRAL`), 82579+.
pub const SHRA_BASE: usize = 0x05438;
/// Shared Receive Address base, PCH-LPT (`E1000_SHRAL_PCH_LPT`).
pub const SHRA_PCH_LPT_BASE: usize = 0x05408;
/// VLAN Filter Table Array base (`E1000_VFTA`); see [`vfta`].
pub const VFTA_BASE: usize = 0x05600;
/// Wakeup Control (`E1000_WUC`).
pub const WUC: Reg<u32> = Reg::new(0x05800);
/// Wakeup Filter Control (`E1000_WUFC`).
pub const WUFC: Reg<u32> = Reg::new(0x05808);
/// Wakeup Status (`E1000_WUS`).
pub const WUS: Reg<u32> = Reg::new(0x05810);
/// Multiple Receive Queues Command (`E1000_MRQC`).
pub const MRQC: Reg<u32> = Reg::new(0x05818);
/// Management Control (`E1000_MANC`).
pub const MANC: Reg<Manc> = Reg::new(0x05820);
/// Management Control To Host (`E1000_MANC2H`).
pub const MANC2H: Reg<u32> = Reg::new(0x05860);
/// PCIe Control (`E1000_GCR`).
pub const GCR: Reg<u32> = Reg::new(0x05B00);
/// Function Active and Power State to MNG (`E1000_FACTPS`).
pub const FACTPS: Reg<u32> = Reg::new(0x05B30);
/// Software Semaphore (`E1000_SWSM`).
pub const SWSM: Reg<Swsm> = Reg::new(0x05B50);
/// Host to ME, PCH-LPT (`E1000_H2ME`, aliases SWSM).
pub const H2ME: Reg<u32> = Reg::new(0x05B50);
/// Firmware Semaphore (`E1000_FWSM`).
pub const FWSM: Reg<Fwsm> = Reg::new(0x05B54);
/// Extended FW Semaphore / driver-only SW semaphore (`E1000_SWSM2`).
pub const SWSM2: Reg<u32> = Reg::new(0x05B58);
/// SW-FW Synchronisation (`E1000_SW_FW_SYNC`).
pub const SW_FW_SYNC: Reg<u32> = Reg::new(0x05B5C);
/// PCIe Control 2 (`E1000_GCR2`).
pub const GCR2: Reg<u32> = Reg::new(0x05B64);
/// Flow Control Refresh Timer, PCH (`E1000_FCRTV_PCH`).
pub const FCRTV_PCH: Reg<u32> = Reg::new(0x05F40);
/// CRC Offset (`E1000_CRC_OFFSET`).
pub const CRC_OFFSET: Reg<u32> = Reg::new(0x05F50);
/// Flexible Filter Length Table debug (`E1000_FFLT_DBG`).
pub const FFLT_DBG: Reg<u32> = Reg::new(0x05F04);
/// Host Interface Control (`E1000_HICR`).
pub const HICR: Reg<u32> = Reg::new(0x08F00);
/// Strapping option register (`E1000_STRAP`), PCH.
pub const STRAP: Reg<u32> = Reg::new(0x0000C);
/// Rx time sync control (`E1000_TSYNCRXCTL`).
pub const TSYNCRXCTL: Reg<u32> = Reg::new(0x0B620);
/// Rx timestamp high (`E1000_RXSTMPH`).
pub const RXSTMPH: Reg<u32> = Reg::new(0x0B628);

/// Interrupt Throttling Rate per MSI-X vector, 82574 (`E1000_EITR_82574(n)`).
#[must_use]
pub const fn eitr_82574(n: usize) -> Reg<u32> {
    Reg::new(0x000E8 + 4 * n)
}

// ---------------------------------------------------------------------------
// Queue registers (`E1000_RDBAL(n)` etc.)
// ---------------------------------------------------------------------------

/// Byte offset of queue register `base`, queue `n`: queues 0..4 are 0x100
/// apart from `base`; queues 4.. live in a second block 0x40 apart
/// (Linux `E1000_RDBAL(_n)`).
#[must_use]
pub const fn queue_reg(base_lo: usize, base_hi: usize, n: usize) -> usize {
    if n < 4 {
        base_lo + n * 0x100
    } else {
        base_hi + n * 0x40
    }
}

/// Rx Descriptor Base Address Low (`E1000_RDBAL(n)`).
#[must_use]
pub const fn rdbal(n: usize) -> Reg<u32> {
    Reg::new(queue_reg(0x02800, 0x0C000, n))
}
/// Rx Descriptor Base Address High (`E1000_RDBAH(n)`).
#[must_use]
pub const fn rdbah(n: usize) -> Reg<u32> {
    Reg::new(queue_reg(0x02804, 0x0C004, n))
}
/// Rx Descriptor Length in bytes (`E1000_RDLEN(n)`).
#[must_use]
pub const fn rdlen(n: usize) -> Reg<u32> {
    Reg::new(queue_reg(0x02808, 0x0C008, n))
}
/// Rx Descriptor Head (`E1000_RDH(n)`).
#[must_use]
pub const fn rdh(n: usize) -> Reg<u32> {
    Reg::new(queue_reg(0x02810, 0x0C010, n))
}
/// Rx Descriptor Tail (`E1000_RDT(n)`).
#[must_use]
pub const fn rdt(n: usize) -> Reg<u32> {
    Reg::new(queue_reg(0x02818, 0x0C018, n))
}
/// Rx Descriptor Control (`E1000_RXDCTL(n)`).
#[must_use]
pub const fn rxdctl(n: usize) -> Reg<u32> {
    Reg::new(queue_reg(0x02828, 0x0C028, n))
}
/// Tx Descriptor Base Address Low (`E1000_TDBAL(n)`).
#[must_use]
pub const fn tdbal(n: usize) -> Reg<u32> {
    Reg::new(queue_reg(0x03800, 0x0E000, n))
}
/// Tx Descriptor Base Address High (`E1000_TDBAH(n)`).
#[must_use]
pub const fn tdbah(n: usize) -> Reg<u32> {
    Reg::new(queue_reg(0x03804, 0x0E004, n))
}
/// Tx Descriptor Length in bytes (`E1000_TDLEN(n)`).
#[must_use]
pub const fn tdlen(n: usize) -> Reg<u32> {
    Reg::new(queue_reg(0x03808, 0x0E008, n))
}
/// Tx Descriptor Head (`E1000_TDH(n)`).
#[must_use]
pub const fn tdh(n: usize) -> Reg<u32> {
    Reg::new(queue_reg(0x03810, 0x0E010, n))
}
/// Tx Descriptor Tail (`E1000_TDT(n)`).
#[must_use]
pub const fn tdt(n: usize) -> Reg<u32> {
    Reg::new(queue_reg(0x03818, 0x0E018, n))
}
/// Tx Descriptor Control (`E1000_TXDCTL(n)`).
#[must_use]
pub const fn txdctl(n: usize) -> Reg<Txdctl> {
    Reg::new(queue_reg(0x03828, 0x0E028, n))
}
/// Tx Arbitration Control (`E1000_TARC(n)`).
#[must_use]
pub const fn tarc(n: usize) -> Reg<u32> {
    Reg::new(0x03840 + n * 0x100)
}

/// Receive Address Low `i` (`E1000_RAL(i)`): entries 0..=15 at 0x5400,
/// 16.. at 0x54E0.
#[must_use]
pub const fn ral(i: usize) -> Reg<u32> {
    if i <= 15 {
        Reg::new(RA_BASE + i * 8)
    } else {
        Reg::new(0x054E0 + (i - 16) * 8)
    }
}
/// Receive Address High `i` (`E1000_RAH(i)`).
#[must_use]
pub const fn rah(i: usize) -> Reg<Rah> {
    Reg::new(ral(i).offset + 4)
}
/// Shared Receive Address Low (`E1000_SHRAL(i)`), 82579.
#[must_use]
pub const fn shral(i: usize) -> Reg<u32> {
    Reg::new(SHRA_BASE + i * 8)
}
/// Shared Receive Address High (`E1000_SHRAH(i)`), 82579.
#[must_use]
pub const fn shrah(i: usize) -> Reg<Rah> {
    Reg::new(SHRA_BASE + 4 + i * 8)
}
/// Shared Receive Address Low, PCH-LPT (`E1000_SHRAL_PCH_LPT(i)`).
#[must_use]
pub const fn shral_pch_lpt(i: usize) -> Reg<u32> {
    Reg::new(SHRA_PCH_LPT_BASE + i * 8)
}
/// Shared Receive Address High, PCH-LPT (`E1000_SHRAH_PCH_LPT(i)`).
#[must_use]
pub const fn shrah_pch_lpt(i: usize) -> Reg<Rah> {
    Reg::new(SHRA_PCH_LPT_BASE + 4 + i * 8)
}
/// Multicast Table Array word `i` (`E1000_WRITE_REG_ARRAY(E1000_MTA, i)`).
#[must_use]
pub const fn mta(i: usize) -> Reg<u32> {
    Reg::new(MTA_BASE + i * 4)
}
/// VLAN Filter Table Array word `i`.
#[must_use]
pub const fn vfta(i: usize) -> Reg<u32> {
    Reg::new(VFTA_BASE + i * 4)
}
/// RSS redirection table entry (`E1000_RETA(i)`).
#[must_use]
pub const fn reta(i: usize) -> Reg<u32> {
    Reg::new(0x05C00 + i * 4)
}
/// RSS random key word (`E1000_RSSRK(i)`).
#[must_use]
pub const fn rssrk(i: usize) -> Reg<u32> {
    Reg::new(0x05C80 + i * 4)
}

/// Statistics registers, clear-on-read (`regs.h`); the driver reads them
/// in `clear_hw_cntrs`, the model implements them.
pub mod stats {
    #![allow(missing_docs)]
    pub const CRCERRS: usize = 0x04000;
    pub const ALGNERRC: usize = 0x04004;
    pub const SYMERRS: usize = 0x04008;
    pub const RXERRC: usize = 0x0400C;
    pub const MPC: usize = 0x04010;
    pub const SCC: usize = 0x04014;
    pub const ECOL: usize = 0x04018;
    pub const MCC: usize = 0x0401C;
    pub const LATECOL: usize = 0x04020;
    pub const COLC: usize = 0x04028;
    pub const DC: usize = 0x04030;
    pub const TNCRS: usize = 0x04034;
    pub const SEC: usize = 0x04038;
    pub const CEXTERR: usize = 0x0403C;
    pub const RLEC: usize = 0x04040;
    pub const XONRXC: usize = 0x04048;
    pub const XONTXC: usize = 0x0404C;
    pub const XOFFRXC: usize = 0x04050;
    pub const XOFFTXC: usize = 0x04054;
    pub const FCRUC: usize = 0x04058;
    pub const PRC64: usize = 0x0405C;
    pub const PRC127: usize = 0x04060;
    pub const PRC255: usize = 0x04064;
    pub const PRC511: usize = 0x04068;
    pub const PRC1023: usize = 0x0406C;
    pub const PRC1522: usize = 0x04070;
    pub const GPRC: usize = 0x04074;
    pub const BPRC: usize = 0x04078;
    pub const MPRC: usize = 0x0407C;
    pub const GPTC: usize = 0x04080;
    pub const GORCL: usize = 0x04088;
    pub const GORCH: usize = 0x0408C;
    pub const GOTCL: usize = 0x04090;
    pub const GOTCH: usize = 0x04094;
    pub const RNBC: usize = 0x040A0;
    pub const RUC: usize = 0x040A4;
    pub const RFC: usize = 0x040A8;
    pub const ROC: usize = 0x040AC;
    pub const RJC: usize = 0x040B0;
    pub const MGTPRC: usize = 0x040B4;
    pub const MGTPDC: usize = 0x040B8;
    pub const MGTPTC: usize = 0x040BC;
    pub const TORL: usize = 0x040C0;
    pub const TORH: usize = 0x040C4;
    pub const TOTL: usize = 0x040C8;
    pub const TOTH: usize = 0x040CC;
    pub const TPR: usize = 0x040D0;
    pub const TPT: usize = 0x040D4;
    pub const PTC64: usize = 0x040D8;
    pub const PTC127: usize = 0x040DC;
    pub const PTC255: usize = 0x040E0;
    pub const PTC511: usize = 0x040E4;
    pub const PTC1023: usize = 0x040E8;
    pub const PTC1522: usize = 0x040EC;
    pub const MPTC: usize = 0x040F0;
    pub const BPTC: usize = 0x040F4;
    pub const TSCTC: usize = 0x040F8;
    pub const TSCTFC: usize = 0x040FC;
    pub const IAC: usize = 0x04100;
    pub const ICRXPTC: usize = 0x04104;
    pub const ICRXATC: usize = 0x04108;
    pub const ICTXPTC: usize = 0x0410C;
    pub const ICTXATC: usize = 0x04110;
    pub const ICTXQEC: usize = 0x04118;
    pub const ICTXQMTC: usize = 0x0411C;
    pub const ICRXDMTC: usize = 0x04120;
    pub const ICRXOC: usize = 0x04124;

    /// The counters `e1000e_clear_hw_cntrs_base()` reads, in its order.
    pub const BASE: &[usize] = &[
        CRCERRS, SYMERRS, MPC, SCC, ECOL, MCC, LATECOL, COLC, DC, SEC, RLEC, XONRXC, XONTXC,
        XOFFRXC, XOFFTXC, FCRUC, GPRC, BPRC, MPRC, GPTC, GORCL, GORCH, GOTCL, GOTCH, RNBC, RUC,
        RFC, ROC, RJC, TORL, TORH, TOTL, TOTH, TPR, TPT, MPTC, BPTC,
    ];
    /// The extra counters `e1000_clear_hw_cntrs_82571()` reads.
    pub const EXTRA_82571: &[usize] = &[
        PRC64, PRC127, PRC255, PRC511, PRC1023, PRC1522, PTC64, PTC127, PTC255, PTC511, PTC1023,
        PTC1522, ALGNERRC, RXERRC, TNCRS, CEXTERR, TSCTC, TSCTFC, MGTPRC, MGTPDC, MGTPTC, IAC,
        ICRXOC, ICRXPTC, ICRXATC, ICTXPTC, ICTXATC, ICTXQEC, ICTXQMTC, ICRXDMTC,
    ];
    /// The extra counters `e1000_clear_hw_cntrs_ich8lan()` reads.
    pub const EXTRA_ICH8LAN: &[usize] = &[
        ALGNERRC, RXERRC, TNCRS, CEXTERR, TSCTC, TSCTFC, MGTPRC, MGTPDC, MGTPTC, IAC, ICRXOC,
    ];
}

// ---------------------------------------------------------------------------
// ICH flash registers (relative to the flash BAR, or `FLASH_BASE_ADDR`
// inside BAR0 on SPT+). `ich8lan.h`.
// ---------------------------------------------------------------------------

/// ICH flash register block, as offsets within the flash region.
pub mod flash {
    use pure_hw::{Reg, bitfield};

    /// Gigabit Flash Primary Region (`ICH_FLASH_GFPREG`).
    pub const GFPREG: Reg<u32> = Reg::new(0x0000);
    /// Hardware Sequencing Flash Status (`ICH_FLASH_HSFSTS`), 16-bit.
    pub const HSFSTS: Reg<Hsfsts> = Reg::new(0x0004);
    /// Hardware Sequencing Flash Control (`ICH_FLASH_HSFCTL`), 16-bit.
    pub const HSFCTL: Reg<Hsfctl> = Reg::new(0x0006);
    /// HSFSTS and HSFCTL as one 32-bit register (SPT+ only allows 32-bit
    /// access: status in the low half, control in the high half).
    pub const HSFSTS_CTL32: Reg<u32> = Reg::new(0x0004);
    /// Flash Address (`ICH_FLASH_FADDR`).
    pub const FADDR: Reg<u32> = Reg::new(0x0008);
    /// Flash Data 0 (`ICH_FLASH_FDATA0`).
    pub const FDATA0: Reg<u32> = Reg::new(0x0010);
    /// Offset of the flash block inside BAR0 on SPT+ (`E1000_FLASH_BASE_ADDR`).
    pub const BASE_ADDR_SPT: usize = 0xE000;

    /// Flash cycle: read (`ICH_CYCLE_READ`).
    pub const CYCLE_READ: u16 = 0;
    /// Flash cycle: write (`ICH_CYCLE_WRITE`).
    pub const CYCLE_WRITE: u16 = 2;
    /// Flash cycle: erase (`ICH_CYCLE_ERASE`).
    pub const CYCLE_ERASE: u16 = 3;
    /// Linear address mask (`ICH_FLASH_LINEAR_ADDR_MASK`).
    pub const LINEAR_ADDR_MASK: u32 = 0x00FF_FFFF;
    /// How many times a failed cycle is retried (`ICH_FLASH_CYCLE_REPEAT_COUNT`).
    pub const CYCLE_REPEAT_COUNT: u32 = 10;
    /// `FLASH_GFPREG_BASE_MASK`.
    pub const GFPREG_BASE_MASK: u32 = 0x1FFF;
    /// `FLASH_SECTOR_ADDR_SHIFT`: sectors are 4 KiB.
    pub const SECTOR_ADDR_SHIFT: u32 = 12;

    bitfield! {
        /// `union ich8_hws_flash_status`.
        pub struct Hsfsts(u16) {
            /// Flash Cycle Done.
            FLCDONE: [0],
            /// Flash Cycle Error.
            FLCERR: [1],
            /// Direct Access Error Log.
            DAEL: [2],
            /// Block/Sector Erase Size.
            BERASESZ: [3..5],
            /// Flash Cycle In Progress.
            FLCINPROG: [5],
            /// Flash Descriptor Valid.
            FLDESVALID: [14],
            /// Flash Configuration Lock-Down.
            FLOCKDN: [15],
        }
    }

    bitfield! {
        /// `union ich8_hws_flash_ctrl`.
        pub struct Hsfctl(u16) {
            /// Flash Cycle Go.
            FLCGO: [0],
            /// Flash Cycle type.
            FLCYCLE: [1..3],
            /// Flash Data Byte Count minus one.
            FLDBCOUNT: [8..10],
        }
    }
}

// ---------------------------------------------------------------------------
// Bit layouts
// ---------------------------------------------------------------------------

bitfield! {
    /// Device Control (`E1000_CTRL_*`).
    pub struct Ctrl(u32) {
        /// Full duplex.
        FD: [0],
        /// Master disable: block new PCIe master requests.
        GIO_MASTER_DISABLE: [2],
        /// Link reset.
        LRST: [3],
        /// Auto-speed detection enable.
        ASDE: [5],
        /// Set link up (force link).
        SLU: [6],
        /// Invert loss-of-signal.
        ILOS: [7],
        /// Speed selection: 0 = 10, 1 = 100, 2 = 1000.
        SPD_SEL: [8..10],
        /// Force speed.
        FRCSPD: [11],
        /// Force duplex.
        FRCDPX: [12],
        /// Software control of LANPHYPC.
        LANPHYPC_OVERRIDE: [16],
        /// Software value of LANPHYPC.
        LANPHYPC_VALUE: [17],
        /// SWDPIN0 value.
        SWDPIN0: [18],
        /// SWDPIN1 value (fiber: signal detect) / MEHE (memory error
        /// handling enable on PCH-LPT, same bit).
        SWDPIN1: [19],
        /// D3 wakeup capability advertisement.
        ADVD3WUC: [20],
        /// PHY power management enable.
        EN_PHY_PWR_MGMT: [21],
        /// SWDPIN0 direction.
        SWDPIO0: [22],
        /// Global device reset.
        RST: [26],
        /// Receive flow control enable.
        RFCE: [27],
        /// Transmit flow control enable.
        TFCE: [28],
        /// 82573/82574/82583 bit 29, cleared by `initialize_hw_bits_82571`.
        BIT29: [29],
        /// VLAN mode enable.
        VME: [30],
        /// PHY reset.
        PHY_RST: [31],
    }
}

/// `E1000_CTRL_SPD_10`.
pub const CTRL_SPD_10: u32 = 0;
/// `E1000_CTRL_SPD_100`.
pub const CTRL_SPD_100: u32 = 1;
/// `E1000_CTRL_SPD_1000`.
pub const CTRL_SPD_1000: u32 = 2;
/// `E1000_CTRL_MEHE`: Memory Error Handling Enable (PCH-LPT), bit 19.
pub const CTRL_MEHE: u32 = 1 << 19;

bitfield! {
    /// Device Status (`E1000_STATUS_*`).
    pub struct Status(u32) {
        /// Full duplex.
        FD: [0],
        /// Link up.
        LU: [1],
        /// PCI function number.
        FUNC: [2..4],
        /// Transmission paused (flow control).
        TXOFF: [4],
        /// Speed: 0 = 10, 1 = 100, 2/3 = 1000.
        SPEED: [6..8],
        /// LAN init done by NVM (ICH).
        LAN_INIT_DONE: [9],
        /// PHY reset asserted (ICH).
        PHYRA: [10],
        /// Master requests enabled.
        GIO_MASTER_ENABLE: [19],
        /// PCIm function state (DMoff).
        PCIM_STATE: [30],
        /// ICH8 bit 31, cleared by `initialize_hw_bits_ich8lan`.
        BIT31: [31],
    }
}

/// `E1000_STATUS_SPEED_1000` encoding of [`Status::SPEED`].
pub const STATUS_SPEED_1000: u32 = 2;
/// `E1000_STATUS_SPEED_100`.
pub const STATUS_SPEED_100: u32 = 1;
/// `E1000_STATUS_SPEED_10`.
pub const STATUS_SPEED_10: u32 = 0;

bitfield! {
    /// EEPROM/Flash Control (`E1000_EECD_*`).
    pub struct Eecd(u32) {
        /// NVM clock.
        SK: [0],
        /// NVM chip select.
        CS: [1],
        /// NVM data in.
        DI: [2],
        /// NVM data out.
        DO: [3],
        /// NVM access request.
        REQ: [6],
        /// NVM access grant.
        GNT: [7],
        /// NVM present.
        PRES: [8],
        /// NVM auto read done (also "size" bit 9 on old parts).
        AUTO_RD: [9],
        /// Address bits: 0 = 8-bit (small SPI), 1 = 16-bit (large).
        ADDR_BITS: [10],
        /// NVM size exponent (`E1000_EECD_SIZE_EX_MASK`), words = 1 << (6 + n).
        SIZE_EX: [11..15],
        /// NVM type strap bits 15:16 (3 = flash on 82573/82574/82583).
        NVM_TYPE: [15..17],
        /// Flash update.
        FLUPD: [19],
        /// Autonomous flash update enable.
        AUPDEN: [20],
        /// Sector one valid (ICH).
        SEC1VAL: [22],
    }
}

bitfield! {
    /// EEPROM Read / Write (`E1000_EERD`, `E1000_EEWR`).
    pub struct Eerd(u32) {
        /// Start the operation (`E1000_NVM_RW_REG_START`).
        START: [0],
        /// Operation done (`E1000_NVM_RW_REG_DONE`).
        DONE: [1],
        /// Word address (`E1000_NVM_RW_ADDR_SHIFT`).
        ADDR: [2..16],
        /// Data (`E1000_NVM_RW_REG_DATA`).
        DATA: [16..32],
    }
}

bitfield! {
    /// Extended Device Control (`E1000_CTRL_EXT_*`).
    pub struct CtrlExt(u32) {
        /// LCD power cycle done.
        LPCD: [2],
        /// Dynamic power gating enable.
        DPG_EN: [3],
        /// Value of SDP3.
        SDP3_DATA: [7],
        /// Force SMBus mode.
        FORCE_SMBUS: [11],
        /// MACsec capability (LSECCK).
        LSECCK: [12],
        /// Reinitialise from EEPROM.
        EE_RST: [13],
        /// Speed select bypass.
        SPD_BYPS: [15],
        /// Relaxed ordering disable.
        RO_DIS: [17],
        /// DMA dynamic clock gating enable.
        DMA_DYN_CLK_EN: [19],
        /// PHY power down enable.
        PHYPDEN: [20],
        /// Link mode.
        LINK_MODE: [22..24],
        /// Extended interrupt auto-mask enable.
        EIAME: [24],
        /// Interrupt acknowledge auto-mask.
        IAME: [27],
        /// Driver loaded (for firmware).
        DRV_LOAD: [28],
        /// Clear MSI-X PBA on IMS write.
        PBA_CLR: [31],
    }
}

/// `E1000_CTRL_EXT_LINK_MODE_PCIE_SERDES`.
pub const CTRL_EXT_LINK_MODE_PCIE_SERDES: u32 = 3;

bitfield! {
    /// MDI Control (`E1000_MDIC_*`).
    pub struct Mdic(u32) {
        /// Data.
        DATA: [0..16],
        /// PHY register address.
        REG: [16..21],
        /// PHY address.
        PHY: [21..26],
        /// Opcode: 1 = write, 2 = read.
        OP: [26..28],
        /// Ready: the transaction completed.
        READY: [28],
        /// Interrupt enable.
        IE: [29],
        /// Error.
        ERROR: [30],
    }
}

/// `E1000_MDIC_OP_WRITE` as an [`Mdic::OP`] value.
pub const MDIC_OP_WRITE: u32 = 1;
/// `E1000_MDIC_OP_READ`.
pub const MDIC_OP_READ: u32 = 2;

bitfield! {
    /// Kumeran control/status (`E1000_KMRNCTRLSTA_*`).
    pub struct Kmrn(u32) {
        /// Data.
        DATA: [0..16],
        /// Register offset.
        OFFSET: [16..21],
        /// Read enable.
        REN: [21],
    }
}

bitfield! {
    /// Interrupt cause bits, shared by ICR/ICS/IMS/IMC (`E1000_ICR_*`).
    pub struct Icr(u32) {
        /// Transmit descriptor written back.
        TXDW: [0],
        /// Transmit queue empty.
        TXQE: [1],
        /// Link status change.
        LSC: [2],
        /// Rx sequence error.
        RXSEQ: [3],
        /// Rx descriptor minimum threshold.
        RXDMT0: [4],
        /// Rx overrun.
        RXO: [6],
        /// Rx timer interrupt (ring 0).
        RXT0: [7],
        /// MDIO access complete.
        MDAC: [9],
        /// Small receive packet detected.
        SRPD: [16],
        /// Receive ACK frame detected.
        ACK: [17],
        /// Manageability event.
        MNG: [18],
        /// Rx queue 0 (MSI-X).
        RXQ0: [20],
        /// Rx queue 1 (MSI-X).
        RXQ1: [21],
        /// Uncorrectable ECC error (PCH-LPT, same bit as TXQ0).
        TXQ0: [22],
        /// Tx queue 1 (MSI-X).
        TXQ1: [23],
        /// Other cause (MSI-X).
        OTHER: [24],
        /// Interrupt asserted; the driver should claim the interrupt.
        INT_ASSERTED: [31],
    }
}

impl Icr {
    /// `E1000_ICR_ECCER`: uncorrectable ECC error (bit 22, shares the
    /// position with `TXQ0`; meaningful on PCH-LPT and later).
    pub const ECCER: pure_hw::Field<u32> = Self::TXQ0;

    /// `IMS_ENABLE_MASK`: RXT0 | TXDW | RXDMT0 | RXSEQ | LSC.
    pub const ENABLE_MASK: Self = Self(0x80 | 0x01 | 0x10 | 0x08 | 0x04);
    /// `IMS_OTHER_MASK`: LSC | RXO | MDAC | SRPD | ACK | MNG.
    pub const OTHER_MASK: Self = Self(0x04 | 0x40 | 0x200 | 0x10000 | 0x20000 | 0x40000);
    /// `E1000_EIAC_MASK_82574`: the queue and other bits auto-cleared in
    /// MSI-X mode.
    pub const EIAC_MASK_82574: Self = Self(0x01F0_0000);
    /// Every bit set (`ew32(IMC, ~0)`).
    pub const ALL: Self = Self(u32::MAX);

    /// Union.
    #[inline(always)]
    #[must_use]
    pub const fn or(self, o: Self) -> Self {
        Self(self.0 | o.0)
    }
    /// Intersection.
    #[inline(always)]
    #[must_use]
    pub const fn and(self, o: Self) -> Self {
        Self(self.0 & o.0)
    }
    /// Is any bit of `o` set?
    #[inline(always)]
    #[must_use]
    pub const fn intersects(self, o: Self) -> bool {
        self.0 & o.0 != 0
    }
}

bitfield! {
    /// Interrupt Vector Allocation, 82574 (`e1000_configure_msix()`).
    pub struct Ivar(u32) {
        /// Vector for Rx queue 0 (bits 2:0) and its valid bit (3).
        RXQ0: [0..4],
        /// Vector for Tx queue 0 and valid bit.
        TXQ0: [8..12],
        /// Vector for other causes and valid bit.
        OTHER: [16..20],
        /// Tx interrupt on every writeback.
        TX_INT_EVERY_WB: [31],
    }
}

/// `E1000_IVAR_INT_ALLOC_VALID`.
pub const IVAR_INT_ALLOC_VALID: u32 = 0x8;

bitfield! {
    /// Receive Control (`E1000_RCTL_*`).
    pub struct Rctl(u32) {
        /// Receiver enable.
        EN: [1],
        /// Store bad packets.
        SBP: [2],
        /// Unicast promiscuous.
        UPE: [3],
        /// Multicast promiscuous.
        MPE: [4],
        /// Long packet enable.
        LPE: [5],
        /// Loopback mode.
        LBM: [6..8],
        /// Rx descriptor minimum threshold size.
        RDMTS: [8..10],
        /// Descriptor type (0 legacy/extended, 1 packet split).
        DTYP: [10..12],
        /// Multicast offset.
        MO: [12..14],
        /// Broadcast accept mode.
        BAM: [15],
        /// Buffer size (with BSEX): 0 = 2048/16384, 1 = 1024/8192, 2 =
        /// 512/4096, 3 = 256.
        BSIZE: [16..18],
        /// VLAN filter enable.
        VFE: [18],
        /// Canonical form indicator enable.
        CFIEN: [19],
        /// Canonical form indicator value.
        CFI: [20],
        /// Discard pause frames.
        DPF: [22],
        /// Pass MAC control frames.
        PMCF: [23],
        /// Buffer size extension.
        BSEX: [25],
        /// Strip Ethernet CRC.
        SECRC: [26],
    }
}

/// `E1000_RCTL_DTYP_PS` as an [`Rctl::DTYP`] value.
pub const RCTL_DTYP_PS: u32 = 1;

bitfield! {
    /// Transmit Control (`E1000_TCTL_*`).
    pub struct Tctl(u32) {
        /// Transmitter enable.
        EN: [1],
        /// Pad short packets.
        PSP: [3],
        /// Collision threshold.
        CT: [4..12],
        /// Collision distance.
        COLD: [12..22],
        /// Re-transmit on late collision.
        RTLC: [24],
        /// Multiple request support.
        MULR: [28],
    }
}

bitfield! {
    /// Transmit IPG (`E1000_TIPG_*`).
    pub struct Tipg(u32) {
        /// IPG transmit time.
        IPGT: [0..10],
        /// IPG receive time 1.
        IPGR1: [10..20],
        /// IPG receive time 2.
        IPGR2: [20..30],
    }
}

bitfield! {
    /// Transmit Descriptor Control (`E1000_TXDCTL_*`).
    pub struct Txdctl(u32) {
        /// Prefetch threshold.
        PTHRESH: [0..6],
        /// Host threshold.
        HTHRESH: [8..14],
        /// Writeback threshold.
        WTHRESH: [16..22],
        /// Count descriptors still to be processed (`E1000_TXDCTL_COUNT_DESC`, bit 22).
        COUNT_DESC: [22],
        /// Granularity: 1 = descriptors.
        GRAN: [24],
    }
}

/// `E1000_TXDCTL_FULL_TX_DESC_WB`: GRAN=1, WTHRESH=1.
pub const TXDCTL_FULL_TX_DESC_WB: u32 = 0x0101_0000;
/// `E1000_TXDCTL_MAX_TX_DESC_PREFETCH`: GRAN=1, PTHRESH=31.
pub const TXDCTL_MAX_TX_DESC_PREFETCH: u32 = 0x0100_001F;
/// `E1000_TXDCTL_DMA_BURST_ENABLE` (`e1000.h`): GRAN | COUNT_DESC |
/// WTHRESH=1 | HTHRESH=1 | PTHRESH=0x1f.
pub const TXDCTL_DMA_BURST_ENABLE: u32 = 0x0100_0000 | 0x0040_0000 | (1 << 16) | (1 << 8) | 0x1f;
/// `E1000_RXDCTL_DMA_BURST_ENABLE` (`e1000.h`).
pub const RXDCTL_DMA_BURST_ENABLE: u32 = 0x0100_0000 | (4 << 16) | (4 << 8) | 0x20;
/// `E1000_RXDCTL_THRESH_UNIT_DESC` (`ich8lan.h`).
pub const RXDCTL_THRESH_UNIT_DESC: u32 = 0x0100_0000;

bitfield! {
    /// Receive Checksum Control (`E1000_RXCSUM_*`).
    pub struct Rxcsum(u32) {
        /// Packet checksum start.
        PCSS: [0..8],
        /// IP checksum offload (82540 era; not used by e1000e).
        IPOFL: [8],
        /// TCP/UDP checksum offload.
        TUOFL: [9],
        /// IP payload checksum enable.
        IPPCSE: [12],
        /// Packet checksum disable.
        PCSD: [13],
    }
}

bitfield! {
    /// Receive Filter Control (`E1000_RFCTL_*`).
    pub struct Rfctl(u32) {
        /// NFS write disable.
        NFSW_DIS: [6],
        /// NFS read disable.
        NFSR_DIS: [7],
        /// ACK accelerate disable.
        ACK_DIS: [12],
        /// Extended status in Rx descriptors.
        EXTEN: [15],
        /// IPv6 extension header disable.
        IPV6_EX_DIS: [16],
        /// New IPv6 extension header disable.
        NEW_IPV6_EXT_DIS: [17],
    }
}

bitfield! {
    /// Receive Address High (`E1000_RAH_AV`).
    pub struct Rah(u32) {
        /// Address bytes 4..6.
        ADDR: [0..16],
        /// Address select (queue), unused here.
        ASEL: [16..18],
        /// Address valid.
        AV: [31],
    }
}

bitfield! {
    /// Packet Buffer Allocation (`E1000_PBA`): Rx KiB in the low half, Tx
    /// KiB (hardware-computed) in the high half (`e1000e_reset()`).
    pub struct Pba(u32) {
        /// Receive packet buffer allocation in KiB.
        RXA: [0..16],
        /// Transmit packet buffer allocation in KiB.
        TXA: [16..32],
    }
}

bitfield! {
    /// Software Semaphore (`E1000_SWSM_*`).
    pub struct Swsm(u32) {
        /// Driver semaphore bit.
        SMBI: [0],
        /// Firmware semaphore bit.
        SWESMBI: [1],
        /// Driver loaded.
        DRV_LOAD: [3],
    }
}

/// `E1000_SWSM2_LOCK`.
pub const SWSM2_LOCK: u32 = 0x2;

bitfield! {
    /// Firmware Semaphore (`E1000_FWSM_*`, `E1000_ICH_FWSM_*`).
    pub struct Fwsm(u32) {
        /// Manageability mode (`E1000_FWSM_MODE_MASK`, shift 1).
        MODE: [1..4],
        /// Reset PHY on PCI reset allowed (`E1000_ICH_FWSM_RSPCIPHY`).
        RSPCIPHY: [6],
        /// Write-lock MAC (`E1000_FWSM_WLOCK_MAC_MASK`).
        WLOCK_MAC: [7..10],
        /// ULP configuration done.
        ULP_CFG_DONE: [10],
        /// Firmware established a valid mode (`E1000_ICH_FWSM_FW_VALID`).
        FW_VALID: [15],
        /// ME PCIm-to-PCI active.
        PCIM2PCI: [24],
    }
}

/// `E1000_MNG_IAMT_MODE` (82573 FWSM.MODE value).
pub const MNG_IAMT_MODE: u32 = 0x3;
/// `E1000_ICH_MNG_IAMT_MODE`.
pub const ICH_MNG_IAMT_MODE: u32 = 0x2;

bitfield! {
    /// Extended Configuration Control (`E1000_EXTCNF_CTRL_*`).
    pub struct ExtcnfCtrl(u32) {
        /// LCD write enable.
        LCD_WRITE_ENABLE: [0],
        /// OEM write enable.
        OEM_WRITE_ENABLE: [3],
        /// MDIO software ownership / SW flag (same bit 5).
        SWFLAG: [5],
        /// Gate automatic PHY configuration.
        GATE_PHY_CFG: [7],
        /// Extended configuration pointer (dwords).
        EXT_CNF_POINTER: [16..28],
    }
}

bitfield! {
    /// PHY Control in CSR space (`E1000_PHY_CTRL_*`).
    pub struct PhyCtrl(u32) {
        /// D0a low power link up.
        D0A_LPLU: [1],
        /// Non-D0a LPLU.
        NOND0A_LPLU: [2],
        /// Non-D0a gigabit disable.
        NOND0A_GBE_DISABLE: [3],
        /// Gigabit disable.
        GBE_DISABLE: [6],
    }
}

bitfield! {
    /// Management Control (`E1000_MANC_*`).
    pub struct Manc(u32) {
        /// SMBus enabled.
        SMBUS_EN: [0],
        /// ASF enabled.
        ASF_EN: [1],
        /// ARP request filtering.
        ARP_EN: [13],
        /// Receive TCO packets.
        RCV_TCO_EN: [17],
        /// Block PHY reset on IDE.
        BLK_PHY_RST_ON_IDE: [18],
        /// MAC address filtering.
        EN_MAC_ADDR_FILTER: [20],
        /// Management packets to host.
        EN_MNG2HOST: [21],
    }
}

bitfield! {
    /// Transmit Configuration Word (`E1000_TXCW_*`).
    pub struct Txcw(u32) {
        /// Full duplex.
        FD: [5],
        /// Symmetric pause.
        PAUSE: [7],
        /// Asymmetric pause direction.
        ASM_DIR: [8],
        /// Auto-negotiation enable.
        ANE: [31],
    }
}

bitfield! {
    /// Receive Configuration Word (`E1000_RXCW_*`).
    pub struct Rxcw(u32) {
        /// Config word.
        CW: [0..16],
        /// Invalid.
        IV: [27],
        /// Receiving /C/ ordered sets.
        C: [29],
        /// Synchronised.
        SYNCH: [30],
    }
}

/// `E1000_PCS_LCTL_FORCE_FCTRL`.
pub const PCS_LCTL_FORCE_FCTRL: u32 = 0x80;
/// `E1000_PCS_LSTS_AN_COMPLETE`.
pub const PCS_LSTS_AN_COMPLETE: u32 = 0x10000;

// ---------------------------------------------------------------------------
// Assorted constants (`defines.h`)
// ---------------------------------------------------------------------------

/// `E1000_GCR_L1_ACT_WITHOUT_L0S_RX` (`82571.h`).
pub const GCR_L1_ACT_WITHOUT_L0S_RX: u32 = 0x0800_0000;
/// `PCIE_NO_SNOOP_ALL`.
pub const PCIE_NO_SNOOP_ALL: u32 = 0x3F;
/// `E1000_GCR2` bit 0 set by `initialize_hw_bits_82571` (errata).
pub const GCR2_ERRATA_BIT: u32 = 1;
/// `E1000_PBA_ECC_CORR_EN`.
pub const PBA_ECC_CORR_EN: u32 = 1;
/// `E1000_PBA_8K`, `E1000_PBA_16K`.
pub const PBA_8K: u32 = 0x0008;
/// `E1000_PBS_16K`.
pub const PBS_16K: u32 = 0x0010;
/// `E1000_PBECCSTS_ECC_ENABLE`.
pub const PBECCSTS_ECC_ENABLE: u32 = 0x0001_0000;
/// `E1000_KABGTXD_BGSQLBIAS`.
pub const KABGTXD_BGSQLBIAS: u32 = 0x0005_0000;
/// `FLOW_CONTROL_ADDRESS_LOW`.
pub const FLOW_CONTROL_ADDRESS_LOW: u32 = 0x00C2_8001;
/// `FLOW_CONTROL_ADDRESS_HIGH`.
pub const FLOW_CONTROL_ADDRESS_HIGH: u32 = 0x0000_0100;
/// `FLOW_CONTROL_TYPE`.
pub const FLOW_CONTROL_TYPE: u32 = 0x8808;
/// `E1000_FCRTL_XONE`.
pub const FCRTL_XONE: u32 = 0x8000_0000;
/// `E1000_FCRTH_RTH` / `E1000_FCRTL_RTL`: 8-byte granularity mask.
pub const FCRT_MASK: u32 = 0x0000_FFF8;
/// `E1000_FC_PAUSE_TIME`: 858 µs.
pub const FC_PAUSE_TIME: u32 = 0x0680;
/// `E1000_COLLISION_THRESHOLD`.
pub const COLLISION_THRESHOLD: u32 = 15;
/// `E1000_COLLISION_DISTANCE`.
pub const COLLISION_DISTANCE: u32 = 63;
/// `DEFAULT_82543_TIPG_IPGT_COPPER`.
pub const DEFAULT_TIPG_IPGT_COPPER: u32 = 8;
/// `DEFAULT_82543_TIPG_IPGR1`.
pub const DEFAULT_TIPG_IPGR1: u32 = 8;
/// `DEFAULT_82543_TIPG_IPGR2`.
pub const DEFAULT_TIPG_IPGR2: u32 = 6;
/// `ETH_P_8021Q`, written to `VET`.
pub const ETH_P_8021Q: u32 = 0x8100;
/// `E1000_VLAN_FILTER_TBL_SIZE`: 128 dwords.
pub const VLAN_FILTER_TBL_SIZE: usize = 128;
/// `MAX_MTA_REG`: largest MTA.
pub const MAX_MTA_REG: usize = 128;
/// `E1000_RAR_ENTRIES`: 15 usable RAR slots on 82571-class parts (`RAR[15]`
/// is reserved for manageability).
pub const RAR_ENTRIES: usize = 15;
/// `E1000_ICH_RAR_ENTRIES`.
pub const ICH_RAR_ENTRIES: usize = 7;
/// `E1000_PCH2_RAR_ENTRIES`.
pub const PCH2_RAR_ENTRIES: usize = 5;
/// `E1000_PCH_LPT_RAR_ENTRIES`.
pub const PCH_LPT_RAR_ENTRIES: usize = 12;
/// `E1000_TIDV_FPD` / `E1000_RDTR_FPD`: flush partial descriptors.
pub const FPD: u32 = 1 << 31;
/// `E1000_RX_BUFFER_WRITE`: Rx tail is published every this many buffers.
pub const RX_BUFFER_WRITE: u32 = 16;
/// `MAX_JUMBO_FRAME_SIZE`.
pub const MAX_JUMBO_FRAME_SIZE: u32 = 0x3F00;
/// `DEFAULT_JUMBO`.
pub const DEFAULT_JUMBO: u32 = 9234;
/// `E1000_RCTL_SZ_*` buffer sizes as `(bsize, bsex)` encodings.
pub mod bsize {
    /// 2048 bytes: BSIZE 0, BSEX 0.
    pub const SZ_2048: (u32, u32) = (0, 0);
    /// 1024 bytes.
    pub const SZ_1024: (u32, u32) = (1, 0);
    /// 512 bytes.
    pub const SZ_512: (u32, u32) = (2, 0);
    /// 256 bytes.
    pub const SZ_256: (u32, u32) = (3, 0);
    /// 16384 bytes: BSIZE 1, BSEX 1.
    pub const SZ_16384: (u32, u32) = (1, 1);
    /// 8192 bytes.
    pub const SZ_8192: (u32, u32) = (2, 1);
    /// 4096 bytes.
    pub const SZ_4096: (u32, u32) = (3, 1);
}

/// ICH-specific register constants (`ich8lan.h`).
pub mod ich {
    #![allow(missing_docs)]
    pub const FEXT_PHY_CABLE_DISCONNECTED: u32 = 0x0000_0004;
    pub const FEXTNVM_SW_CONFIG: u32 = 1;
    pub const FEXTNVM_SW_CONFIG_ICH8M: u32 = 1 << 27;
    pub const FEXTNVM3_PHY_CFG_COUNTER_MASK: u32 = 0x0C00_0000;
    pub const FEXTNVM3_PHY_CFG_COUNTER_50MSEC: u32 = 0x0800_0000;
    pub const FEXTNVM4_BEACON_DURATION_MASK: u32 = 0x7;
    pub const FEXTNVM4_BEACON_DURATION_8USEC: u32 = 0x7;
    pub const FEXTNVM4_BEACON_DURATION_16USEC: u32 = 0x3;
    pub const FEXTNVM6_REQ_PLL_CLK: u32 = 0x0000_0100;
    pub const FEXTNVM6_ENABLE_K1_ENTRY_CONDITION: u32 = 0x0000_0200;
    pub const FEXTNVM6_K1_OFF_ENABLE: u32 = 0x8000_0000;
    pub const FEXTNVM7_DISABLE_PB_READ: u32 = 0x0004_0000;
    pub const FEXTNVM7_SIDE_CLK_UNGATE: u32 = 0x0000_0004;
    pub const FEXTNVM7_DISABLE_SMB_PERST: u32 = 0x0000_0020;
    pub const FEXTNVM9_IOSFSB_CLKGATE_DIS: u32 = 0x0000_0800;
    pub const FEXTNVM9_IOSFSB_CLKREQ_DIS: u32 = 0x0000_1000;
    pub const FEXTNVM11_DISABLE_MULR_FIX: u32 = 0x0000_2000;
    pub const FEXTNVM12_PHYPD_CTRL_MASK: u32 = 0x00C0_0000;
    pub const FEXTNVM12_PHYPD_CTRL_P1: u32 = 0x0080_0000;
    pub const H2ME_ULP: u32 = 0x0000_0800;
    pub const H2ME_ENFORCE_SETTINGS: u32 = 0x0000_1000;
    pub const TARC0_CB_MULTIQ_3_REQ: u32 = 0x3000_0000;
    pub const TARC0_CB_MULTIQ_2_REQ: u32 = 0x2000_0000;
    pub const FFLT_DBG_DONT_GATE_WAKE_DMA_CLK: u32 = 0x1000;
    pub const STRAP_SMBUS_ADDRESS_MASK: u32 = 0x00FE_0000;
    pub const STRAP_SMBUS_ADDRESS_SHIFT: u32 = 17;
    pub const STRAP_SMT_FREQ_MASK: u32 = 0x0000_3000;
    pub const STRAP_SMT_FREQ_SHIFT: u32 = 12;
    pub const EXTCNF_SIZE_EXT_PCIE_LENGTH_MASK: u32 = 0x00FF_0000;
    pub const EXTCNF_SIZE_EXT_PCIE_LENGTH_SHIFT: u32 = 16;
    pub const LTRV_VALUE_MASK: u32 = 0x0000_03FF;
    pub const LTRV_SCALE_MAX: u32 = 5;
    pub const LTRV_SCALE_FACTOR: u32 = 5;
    pub const LTRV_SCALE_SHIFT: u32 = 10;
    pub const LTRV_SCALE_MASK: u32 = 0x0000_1C00;
    pub const LTRV_REQ_SHIFT: u32 = 15;
    pub const LTRV_NOSNOOP_SHIFT: u32 = 16;
    pub const LTRV_SEND: u32 = 1 << 30;
    /// `E1000_ICH_NVM_SIG_WORD`.
    pub const NVM_SIG_WORD: u32 = 0x13;
    /// `E1000_ICH_NVM_VALID_SIG_MASK`.
    pub const NVM_VALID_SIG_MASK: u8 = 0xC0;
    /// `E1000_ICH_NVM_SIG_VALUE`.
    pub const NVM_SIG_VALUE: u8 = 0x80;
    /// `E1000_ICH8_SHADOW_RAM_WORDS`.
    pub const SHADOW_RAM_WORDS: u16 = 2048;
    /// `NVM_SIZE_MULTIPLIER`.
    pub const NVM_SIZE_MULTIPLIER: u32 = 4096;
    /// `E1000_NVM_K1_CONFIG`.
    pub const NVM_K1_CONFIG: u16 = 0x1B;
    /// `E1000_NVM_K1_ENABLE`.
    pub const NVM_K1_ENABLE: u16 = 0x1;
    /// `E1000_ICH8_LAN_INIT_TIMEOUT` iterations of 100 µs.
    pub const LAN_INIT_TIMEOUT: u32 = 1500;
    /// `E1000_ICH_FWSM_PCIM2PCI_COUNT`.
    pub const FWSM_PCIM2PCI_COUNT: u32 = 2000;
}

/// NVM word offsets (`NVM_*` in `defines.h`).
pub mod nvm_word {
    #![allow(missing_docs)]
    pub const COMPAT: u16 = 0x0003;
    pub const ID_LED_SETTINGS: u16 = 0x0004;
    pub const PBA_OFFSET_0: u16 = 8;
    pub const PBA_OFFSET_1: u16 = 9;
    pub const INIT_CONTROL2_REG: u16 = 0x000F;
    pub const CFG: u16 = 0x0012;
    pub const INIT_CONTROL3_PORT_B: u16 = 0x0014;
    pub const FUTURE_INIT_WORD1: u16 = 0x0019;
    pub const INIT_3GIO_3: u16 = 0x001A;
    pub const INIT_CONTROL3_PORT_A: u16 = 0x0024;
    pub const ALT_MAC_ADDR_PTR: u16 = 0x0037;
    pub const CHECKSUM_REG: u16 = 0x003F;
    /// `NVM_SUM`: the words 0..=0x3F sum to this.
    pub const SUM: u16 = 0xBABA;
    /// `NVM_CHECKSUM_UNINITIALIZED`.
    pub const CHECKSUM_UNINITIALIZED: u16 = 0xFFFF;
    /// `NVM_WORD0F_PAUSE_MASK` and friends.
    pub const WORD0F_PAUSE_MASK: u16 = 0x3000;
    pub const WORD0F_PAUSE: u16 = 0x1000;
    pub const WORD0F_ASM_DIR: u16 = 0x2000;
    /// `E1000_NVM_INIT_CTRL2_MNGM` (`82571.h`).
    pub const INIT_CTRL2_MNGM: u16 = 0x6000;
    /// `NVM_WORD_SIZE_BASE_SHIFT`.
    pub const WORD_SIZE_BASE_SHIFT: u32 = 6;
    /// `NVM_PBA_PTR_GUARD`.
    pub const PBA_PTR_GUARD: u16 = 0xFAFA;
    /// `E1000_NVM_CFG_DONE_PORT_0` in EEMNGCTL.
    pub const CFG_DONE_PORT_0: u32 = 0x40000;
    /// `E1000_NVM_CFG_DONE_PORT_1`.
    pub const CFG_DONE_PORT_1: u32 = 0x80000;
    /// `E1000_EEPROM_APME`.
    pub const EEPROM_APME: u16 = 0x0400;
}

/// LED control constants (`ID_LED_*`, `E1000_LEDCTL_*`).
pub mod led {
    #![allow(missing_docs)]
    pub const ID_LED_RESERVED_0000: u16 = 0x0000;
    pub const ID_LED_RESERVED_FFFF: u16 = 0xFFFF;
    pub const ID_LED_RESERVED_F746: u16 = 0xF746;
    pub const ID_LED_DEF1_DEF2: u16 = 0x1;
    pub const ID_LED_DEF1_ON2: u16 = 0x2;
    pub const ID_LED_DEF1_OFF2: u16 = 0x3;
    pub const ID_LED_ON1_DEF2: u16 = 0x4;
    pub const ID_LED_ON1_ON2: u16 = 0x5;
    pub const ID_LED_ON1_OFF2: u16 = 0x6;
    pub const ID_LED_OFF1_DEF2: u16 = 0x7;
    pub const ID_LED_OFF1_ON2: u16 = 0x8;
    pub const ID_LED_OFF1_OFF2: u16 = 0x9;
    /// `ID_LED_DEFAULT`.
    pub const ID_LED_DEFAULT: u16 = (ID_LED_OFF1_ON2 << 12)
        | (ID_LED_OFF1_OFF2 << 8)
        | (ID_LED_DEF1_DEF2 << 4)
        | ID_LED_DEF1_DEF2;
    /// `ID_LED_DEFAULT_82573`.
    pub const ID_LED_DEFAULT_82573: u16 = (ID_LED_DEF1_DEF2 << 12)
        | (ID_LED_OFF1_ON2 << 8)
        | (ID_LED_DEF1_DEF2 << 4)
        | ID_LED_DEF1_DEF2;
    /// `ID_LED_DEFAULT_ICH8LAN`.
    pub const ID_LED_DEFAULT_ICH8LAN: u16 = (ID_LED_DEF1_DEF2 << 12)
        | (ID_LED_OFF1_OFF2 << 8)
        | (ID_LED_OFF1_ON2 << 4)
        | ID_LED_DEF1_DEF2;
    pub const LEDCTL_LED0_MODE_MASK: u32 = 0x0000_000F;
    pub const LEDCTL_LED0_IVRT: u32 = 0x0000_0040;
    pub const LEDCTL_LED0_BLINK: u32 = 0x0000_0080;
    pub const LEDCTL_MODE_LINK_UP: u32 = 0x2;
    pub const LEDCTL_MODE_LED_ON: u32 = 0xE;
    pub const LEDCTL_MODE_LED_OFF: u32 = 0xF;
    pub const PHY_LED0_MODE_MASK: u32 = 0x0000_0007;
    pub const PHY_LED0_IVRT: u32 = 0x0000_0008;
    pub const PHY_LED0_MASK: u32 = 0x0000_001F;
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn queue_register_offsets_match_linux() {
        assert_eq!(tdbal(0).offset, 0x03800);
        assert_eq!(tdt(0).offset, 0x03818);
        assert_eq!(tdt(1).offset, 0x03918);
        assert_eq!(tdt(4).offset, 0x0E000 + 0x18 + 4 * 0x40);
        assert_eq!(rdt(0).offset, 0x02818);
        assert_eq!(rxdctl(1).offset, 0x02928);
        assert_eq!(tarc(1).offset, 0x03940);
        assert_eq!(ral(0).offset, 0x05400);
        assert_eq!(rah(15).offset, 0x05400 + 15 * 8 + 4);
        assert_eq!(ral(16).offset, 0x054E0);
        assert_eq!(mta(127).offset, 0x05200 + 127 * 4);
        assert_eq!(eitr_82574(2).offset, 0x000F0);
    }

    #[test]
    fn bit_positions_match_defines() {
        assert_eq!(Ctrl(0).with(Ctrl::RST, 1).0, 0x0400_0000);
        assert_eq!(Ctrl(0).with(Ctrl::PHY_RST, 1).0, 0x8000_0000);
        assert_eq!(Ctrl(0).with(Ctrl::SLU, 1).0, 0x40);
        assert_eq!(Ctrl(0).with(Ctrl::SPD_SEL, CTRL_SPD_1000).0, 0x200);
        assert_eq!(Status(0).with(Status::GIO_MASTER_ENABLE, 1).0, 0x0008_0000);
        assert_eq!(Status(0x80).get(Status::SPEED), STATUS_SPEED_1000);
        assert_eq!(Eecd(0).with(Eecd::AUTO_RD, 1).0, 0x200);
        assert_eq!(Eecd(0).with(Eecd::SIZE_EX, 0xF).0, 0x7800);
        assert_eq!(Mdic(0).with(Mdic::OP, MDIC_OP_READ).0, 0x0800_0000);
        assert_eq!(Mdic(0).with(Mdic::READY, 1).0, 0x1000_0000);
        assert_eq!(Mdic(0).with(Mdic::ERROR, 1).0, 0x4000_0000);
        assert_eq!(Icr::ENABLE_MASK.0, 0x9d);
        assert_eq!(Icr::OTHER_MASK.0, 0x7_0244);
        assert_eq!(Icr(0).with(Icr::RXQ0, 1).0, 0x0010_0000);
        assert_eq!(Icr(0).with(Icr::INT_ASSERTED, 1).0, 0x8000_0000);
        assert_eq!(Rctl(0).with(Rctl::EN, 1).0, 0x2);
        assert_eq!(Rctl(0).with(Rctl::BAM, 1).0, 0x8000);
        assert_eq!(Rctl(0).with(Rctl::SECRC, 1).0, 0x0400_0000);
        assert_eq!(
            Rctl(0).with(Rctl::BSIZE, 3).with(Rctl::BSEX, 1).0,
            0x0203_0000
        );
        assert_eq!(Tctl(0).with(Tctl::COLD, COLLISION_DISTANCE).0, 63 << 12);
        assert_eq!(Tctl(0).with(Tctl::CT, COLLISION_THRESHOLD).0, 15 << 4);
        assert_eq!(TXDCTL_DMA_BURST_ENABLE, 0x0141_011f);
        assert_eq!(RXDCTL_DMA_BURST_ENABLE, 0x0104_0420);
        assert_eq!(Rfctl(0).with(Rfctl::EXTEN, 1).0, 0x8000);
        assert_eq!(Rah(0).with(Rah::AV, 1).0, 0x8000_0000);
        assert_eq!(Swsm(0).with(Swsm::SWESMBI, 1).0, 2);
        assert_eq!(ExtcnfCtrl(0).with(ExtcnfCtrl::SWFLAG, 1).0, 0x20);
        assert_eq!(Fwsm(0).with(Fwsm::FW_VALID, 1).0, 0x8000);
        assert_eq!(CtrlExt(0).with(CtrlExt::EE_RST, 1).0, 0x2000);
        assert_eq!(CtrlExt(0).with(CtrlExt::DRV_LOAD, 1).0, 0x1000_0000);
        assert_eq!(
            Eerd(0).with(Eerd::ADDR, 0x3F).with(Eerd::START, 1).0,
            (0x3F << 2) | 1
        );
        assert_eq!(PhyCtrl(0).with(PhyCtrl::GBE_DISABLE, 1).0, 0x40);
        assert_eq!(Kmrn(0).with(Kmrn::REN, 1).0, 0x0020_0000);
        assert_eq!(led::ID_LED_DEFAULT, 0x8911);
        assert_eq!(led::ID_LED_DEFAULT_82573, 0x1811);
        assert_eq!(led::ID_LED_DEFAULT_ICH8LAN, 0x1981);
    }
}
