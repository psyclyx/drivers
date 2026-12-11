//! Register map of the I225/I226 (Linux `igc_regs.h`, `igc_defines.h`,
//! `igc_base.h`, `igc.h`; Intel Ethernet Controller I225 datasheet §8).
//!
//! Offsets are bytes from the start of BAR0. Names match the Linux `IGC_*`
//! defines with the prefix dropped, so `IGC_CTRL_RST` is [`Ctrl::RST`] and
//! `IGC_TDT(n)` is [`tdt`]`(n)`.
//!
//! The map is the igb map moved around: the legacy interrupt block lives
//! at `0x01500` (not `0x000C0`), `EERD`/`EEWR` at `0x12014`/`0x12018`
//! (the flash interface), the per-queue registers in one range at
//! `0x0C000`/`0x0E000 + 0x40 n` for the four queues, `RETA`/`RSSRK` at
//! `0x05C00`/`0x05C80`. Compare `pure_igb::regs` when cross-reading.

use pure_hw::{Reg, bitfield};

/// Queues per direction (`IGC_MAX_RX_QUEUES`, `IGC_MAX_TX_QUEUES`).
pub const MAX_QUEUES: usize = 4;

// ---------------------------------------------------------------------------
// General
// ---------------------------------------------------------------------------

/// Device Control (`IGC_CTRL`).
pub const CTRL: Reg<Ctrl> = Reg::new(0x00000);
/// Device Status (`IGC_STATUS`).
pub const STATUS: Reg<Status> = Reg::new(0x00008);
/// EEPROM/Flash Control (`IGC_EECD`).
pub const EECD: Reg<Eecd> = Reg::new(0x00010);
/// Extended Device Control (`IGC_CTRL_EXT`).
pub const CTRL_EXT: Reg<CtrlExt> = Reg::new(0x00018);
/// MDI Control (`IGC_MDIC`).
pub const MDIC: Reg<Mdic> = Reg::new(0x00020);
/// Flow Control Address Low (`IGC_FCAL`).
pub const FCAL: Reg<u32> = Reg::new(0x00028);
/// Flow Control Address High (`IGC_FCAH`).
pub const FCAH: Reg<u32> = Reg::new(0x0002C);
/// Flow Control Type (`IGC_FCT`).
pub const FCT: Reg<u32> = Reg::new(0x00030);
/// Copper/Fiber switch control (`IGC_CONNSW`).
pub const CONNSW: Reg<u32> = Reg::new(0x00034);
/// VLAN Ether Type (`IGC_VET`).
pub const VET: Reg<u32> = Reg::new(0x00038);
/// Receive Control (`IGC_RCTL`).
pub const RCTL: Reg<Rctl> = Reg::new(0x00100);
/// Flow Control Transmit Timer Value (`IGC_FCTTV`).
pub const FCTTV: Reg<u32> = Reg::new(0x00170);
/// Latency Tolerance Reporting Control (`IGC_LTRC`).
pub const LTRC: Reg<u32> = Reg::new(0x001A0);
/// Transmit Control (`IGC_TCTL`).
pub const TCTL: Reg<Tctl> = Reg::new(0x00400);
/// Transmit Inter-Packet Gap (`IGC_TIPG`).
pub const TIPG: Reg<u32> = Reg::new(0x00410);
/// Retry Buffer Control (`IGC_RETX_CTL`).
pub const RETX_CTL: Reg<u32> = Reg::new(0x0041C);
/// LED Control (`IGC_LEDCTL`).
pub const LEDCTL: Reg<u32> = Reg::new(0x00E00);
/// PHY Power Management (`IGC_I225_PHPM`).
pub const PHPM: Reg<Phpm> = Reg::new(0x00E14);
/// Energy Efficient Ethernet control (`IGC_EEER`).
pub const EEER: Reg<Eeer> = Reg::new(0x00E30);
/// EEE Setup (`IGC_EEE_SU`).
pub const EEE_SU: Reg<u32> = Reg::new(0x00E34);
/// Internal PHY Configuration (`IGC_IPCNFG`).
pub const IPCNFG: Reg<Ipcnfg> = Reg::new(0x00E38);

// ---------------------------------------------------------------------------
// Interrupts
// ---------------------------------------------------------------------------

/// Interrupt Cause Read (`IGC_ICR`), read-to-clear.
pub const ICR: Reg<Icr> = Reg::new(0x01500);
/// Interrupt Cause Set (`IGC_ICS`).
pub const ICS: Reg<Icr> = Reg::new(0x01504);
/// Interrupt Mask Set/Read (`IGC_IMS`).
pub const IMS: Reg<Icr> = Reg::new(0x01508);
/// Interrupt Mask Clear (`IGC_IMC`).
pub const IMC: Reg<Icr> = Reg::new(0x0150C);
/// Interrupt Acknowledge Auto Mask (`IGC_IAM`).
pub const IAM: Reg<Icr> = Reg::new(0x01510);
/// General Purpose Interrupt Enable (`IGC_GPIE`).
pub const GPIE: Reg<Gpie> = Reg::new(0x01514);
/// Extended Interrupt Cause Set (`IGC_EICS`).
pub const EICS: Reg<u32> = Reg::new(0x01520);
/// Extended Interrupt Mask Set/Read (`IGC_EIMS`).
pub const EIMS: Reg<u32> = Reg::new(0x01524);
/// Extended Interrupt Mask Clear (`IGC_EIMC`).
pub const EIMC: Reg<u32> = Reg::new(0x01528);
/// Extended Interrupt Auto Clear (`IGC_EIAC`).
pub const EIAC: Reg<u32> = Reg::new(0x0152C);
/// Extended Interrupt Auto Mask (`IGC_EIAM`).
pub const EIAM: Reg<u32> = Reg::new(0x01530);
/// Extended Interrupt Cause Read (`IGC_EICR`).
pub const EICR: Reg<u32> = Reg::new(0x01580);
/// Interrupt Throttle (`IGC_EITR(n)`), `n` in 0..10 (`MAX_MSIX_ENTRIES`).
#[inline]
#[must_use]
pub const fn eitr(n: usize) -> Reg<u32> {
    Reg::new(0x01680 + 4 * n)
}
/// Interrupt Vector Allocation (`IGC_IVAR0 + 4n`), `n` in 0..2 (two
/// queues per row).
#[inline]
#[must_use]
pub const fn ivar(n: usize) -> Reg<u32> {
    Reg::new(0x01700 + 4 * n)
}
/// IVAR for "other" causes (`IGC_IVAR_MISC`).
pub const IVAR_MISC: Reg<u32> = Reg::new(0x01740);
/// `IGC_IVAR_VALID`: bit 7 of each `IVAR` byte.
pub const IVAR_VALID: u8 = 0x80;

// ---------------------------------------------------------------------------
// Flow control, packet buffers
// ---------------------------------------------------------------------------

/// Flow Control Receive Threshold Low (`IGC_FCRTL`).
pub const FCRTL: Reg<u32> = Reg::new(0x02160);
/// Flow Control Receive Threshold High (`IGC_FCRTH`).
pub const FCRTH: Reg<u32> = Reg::new(0x02168);
/// Rx Packet Buffer Size (`IGC_RXPBS`).
pub const RXPBS: Reg<u32> = Reg::new(0x02404);
/// Flow Control Refresh Timer Value (`IGC_FCRTV`).
pub const FCRTV: Reg<u32> = Reg::new(0x02460);
/// Tx Packet Buffer Size (`IGC_TXPBS`).
pub const TXPBS: Reg<u32> = Reg::new(0x03404);
/// Tx DMA max packet size (`IGC_DTXMXPKTSZ`).
pub const DTXMXPKTSZ: Reg<u32> = Reg::new(0x0355C);
/// Transmit scheduling control (`IGC_TQAVCTRL`).
pub const TQAVCTRL: Reg<u32> = Reg::new(0x03570);
/// Launch-time offset (`IGC_GTXOFFSET`).
pub const GTXOFFSET: Reg<u32> = Reg::new(0x03310);
/// Qbv base time low (`IGC_BASET_L`).
pub const BASET_L: Reg<u32> = Reg::new(0x03314);
/// Qbv base time high (`IGC_BASET_H`).
pub const BASET_H: Reg<u32> = Reg::new(0x03318);
/// Qbv cycle time (`IGC_QBVCYCLET`).
pub const QBVCYCLET: Reg<u32> = Reg::new(0x0331C);
/// Qbv cycle time shadow (`IGC_QBVCYCLET_S`).
pub const QBVCYCLET_S: Reg<u32> = Reg::new(0x03320);
/// Queue window start (`IGC_STQT(n)`).
#[inline]
#[must_use]
pub const fn stqt(n: usize) -> Reg<u32> {
    Reg::new(0x03324 + 4 * n)
}
/// Queue window end (`IGC_ENDQT(n)`).
#[inline]
#[must_use]
pub const fn endqt(n: usize) -> Reg<u32> {
    Reg::new(0x03334 + 4 * n)
}
/// Per-queue transmit scheduling control (`IGC_TXQCTL(n)`).
#[inline]
#[must_use]
pub const fn txqctl(n: usize) -> Reg<u32> {
    Reg::new(0x03344 + 4 * n)
}
/// Tx arbitration control (`IGC_TXARB`).
pub const TXARB: Reg<u32> = Reg::new(0x03354);

// ---------------------------------------------------------------------------
// Receive filtering
// ---------------------------------------------------------------------------

/// Rx Checksum Control (`IGC_RXCSUM`).
pub const RXCSUM: Reg<Rxcsum> = Reg::new(0x05000);
/// Rx Long Packet Max Length (`IGC_RLPML`).
pub const RLPML: Reg<u32> = Reg::new(0x05004);
/// Receive Filter Control (`IGC_RFCTL`).
pub const RFCTL: Reg<u32> = Reg::new(0x05008);
/// Multicast Table Array (`IGC_MTA + 4i`), `i` in 0..128.
#[inline]
#[must_use]
pub const fn mta(i: usize) -> Reg<u32> {
    Reg::new(0x05200 + 4 * i)
}
/// `mac->mta_reg_count`.
pub const MTA_REG_COUNT: usize = 128;
/// Receive Address Low (`IGC_RAL(n)`), `n` in 0..16.
#[inline]
#[must_use]
pub const fn ral(n: usize) -> Reg<u32> {
    Reg::new(0x05400 + 8 * n)
}
/// Receive Address High (`IGC_RAH(n)`).
#[inline]
#[must_use]
pub const fn rah(n: usize) -> Reg<Rah> {
    Reg::new(0x05404 + 8 * n)
}
/// `IGC_RAR_ENTRIES`.
pub const RAR_ENTRIES: usize = 16;
/// VLAN Priority Queue Filter (`IGC_VLANPQF`).
pub const VLANPQF: Reg<u32> = Reg::new(0x055B0);
/// Wakeup Control (`IGC_WUC`).
pub const WUC: Reg<u32> = Reg::new(0x05800);
/// Wakeup Filter Control (`IGC_WUFC`).
pub const WUFC: Reg<u32> = Reg::new(0x05808);
/// Wakeup Status (`IGC_WUS`).
pub const WUS: Reg<u32> = Reg::new(0x05810);
/// Multiple Receive Control (`IGC_MRQC`).
pub const MRQC: Reg<Mrqc> = Reg::new(0x05818);
/// Management Control (`IGC_MANC`).
pub const MANC: Reg<Manc> = Reg::new(0x05820);
/// Function Active and Power State to MNG (`IGC_FACTPS`).
pub const FACTPS: Reg<u32> = Reg::new(0x05B30);
/// SW Semaphore (`IGC_SWSM`).
pub const SWSM: Reg<Swsm> = Reg::new(0x05B50);
/// FW Semaphore (`IGC_FWSM`).
pub const FWSM: Reg<u32> = Reg::new(0x05B54);
/// SW-FW Synchronization (`IGC_SW_FW_SYNC`).
pub const SW_FW_SYNC: Reg<u32> = Reg::new(0x05B5C);
/// LTR Minimum Value (`IGC_LTRMINV`).
pub const LTRMINV: Reg<u32> = Reg::new(0x05BB0);
/// LTR Maximum Value (`IGC_LTRMAXV`).
pub const LTRMAXV: Reg<u32> = Reg::new(0x05BB4);
/// Redirection Table (`IGC_RETA(i)`), `i` in 0..32.
#[inline]
#[must_use]
pub const fn reta(i: usize) -> Reg<u32> {
    Reg::new(0x05C00 + 4 * i)
}
/// RSS Random Key (`IGC_RSSRK(i)`), `i` in 0..10.
#[inline]
#[must_use]
pub const fn rssrk(i: usize) -> Reg<u32> {
    Reg::new(0x05C80 + 4 * i)
}
/// EType Queue Filter (`IGC_ETQF(n)`), `n` in 0..8.
#[inline]
#[must_use]
pub const fn etqf(n: usize) -> Reg<u32> {
    Reg::new(0x05CB0 + 4 * n)
}
/// Unicast Table Array (`IGC_UTA`).
pub const UTA: Reg<u32> = Reg::new(0x0A000);
/// Time Sync Interrupt Cause (`IGC_TSICR`).
pub const TSICR: Reg<u32> = Reg::new(0x0B66C);

// ---------------------------------------------------------------------------
// NVM (the flash interface)
// ---------------------------------------------------------------------------

/// Shadow RAM read (`IGC_EERD`).
pub const EERD: Reg<Eerd> = Reg::new(0x12014);
/// Shadow RAM write (`IGC_EEWR`, `IGC_SRWR`).
pub const EEWR: Reg<Eerd> = Reg::new(0x12018);

// ---------------------------------------------------------------------------
// PCIe PTM (timing measurement; the PTP side is a gap, the offsets are here
// for the quirk and the model)
// ---------------------------------------------------------------------------

/// PTM Control (`IGC_PTM_CTRL`).
pub const PTM_CTRL: Reg<u32> = Reg::new(0x12540);
/// PTM Status (`IGC_PTM_STAT`).
pub const PTM_STAT: Reg<u32> = Reg::new(0x12544);

// ---------------------------------------------------------------------------
// Queues
// ---------------------------------------------------------------------------

/// `0xC000 + 0x40 n + off` (Rx) / `0xE000 + 0x40 n + off` (Tx).
#[inline]
#[must_use]
pub const fn queue_reg(base: usize, n: usize, off: usize) -> usize {
    base + 0x40 * n + off
}

const RXQ: usize = 0x0C000;
const TXQ: usize = 0x0E000;

/// Rx Descriptor Base Low (`IGC_RDBAL(n)`).
#[inline]
#[must_use]
pub const fn rdbal(n: usize) -> Reg<u32> {
    Reg::new(queue_reg(RXQ, n, 0x00))
}
/// Rx Descriptor Base High (`IGC_RDBAH(n)`).
#[inline]
#[must_use]
pub const fn rdbah(n: usize) -> Reg<u32> {
    Reg::new(queue_reg(RXQ, n, 0x04))
}
/// Rx Descriptor Length (`IGC_RDLEN(n)`).
#[inline]
#[must_use]
pub const fn rdlen(n: usize) -> Reg<u32> {
    Reg::new(queue_reg(RXQ, n, 0x08))
}
/// Split and Replication Receive Control (`IGC_SRRCTL(n)`).
#[inline]
#[must_use]
pub const fn srrctl(n: usize) -> Reg<Srrctl> {
    Reg::new(queue_reg(RXQ, n, 0x0C))
}
/// Rx Descriptor Head (`IGC_RDH(n)`).
#[inline]
#[must_use]
pub const fn rdh(n: usize) -> Reg<u32> {
    Reg::new(queue_reg(RXQ, n, 0x10))
}
/// Rx Descriptor Tail (`IGC_RDT(n)`).
#[inline]
#[must_use]
pub const fn rdt(n: usize) -> Reg<u32> {
    Reg::new(queue_reg(RXQ, n, 0x18))
}
/// Rx Descriptor Control (`IGC_RXDCTL(n)`).
#[inline]
#[must_use]
pub const fn rxdctl(n: usize) -> Reg<Rxdctl> {
    Reg::new(queue_reg(RXQ, n, 0x28))
}
/// Rx Queue Drop Packet Count (`IGC_RQDPC(n)`), cleared by writing 0.
#[inline]
#[must_use]
pub const fn rqdpc(n: usize) -> Reg<u32> {
    Reg::new(queue_reg(RXQ, n, 0x30))
}
/// Tx Descriptor Base Low (`IGC_TDBAL(n)`).
#[inline]
#[must_use]
pub const fn tdbal(n: usize) -> Reg<u32> {
    Reg::new(queue_reg(TXQ, n, 0x00))
}
/// Tx Descriptor Base High (`IGC_TDBAH(n)`).
#[inline]
#[must_use]
pub const fn tdbah(n: usize) -> Reg<u32> {
    Reg::new(queue_reg(TXQ, n, 0x04))
}
/// Tx Descriptor Length (`IGC_TDLEN(n)`).
#[inline]
#[must_use]
pub const fn tdlen(n: usize) -> Reg<u32> {
    Reg::new(queue_reg(TXQ, n, 0x08))
}
/// Tx Descriptor Head (`IGC_TDH(n)`).
#[inline]
#[must_use]
pub const fn tdh(n: usize) -> Reg<u32> {
    Reg::new(queue_reg(TXQ, n, 0x10))
}
/// Tx Descriptor Tail (`IGC_TDT(n)`).
#[inline]
#[must_use]
pub const fn tdt(n: usize) -> Reg<u32> {
    Reg::new(queue_reg(TXQ, n, 0x18))
}
/// Tx Descriptor Control (`IGC_TXDCTL(n)`).
#[inline]
#[must_use]
pub const fn txdctl(n: usize) -> Reg<Txdctl> {
    Reg::new(queue_reg(TXQ, n, 0x28))
}

// ---------------------------------------------------------------------------
// Statistics (clear on read)
// ---------------------------------------------------------------------------

/// Statistics register offsets (`IGC_CRCERRS` ... `IGC_LENERRS`). All
/// are read-to-clear; the 64-bit octet counters clear on reading the high
/// half.
pub mod stats {
    /// CRC Error Count.
    pub const CRCERRS: usize = 0x04000;
    /// Alignment Error Count.
    pub const ALGNERRC: usize = 0x04004;
    /// Receive Error Count.
    pub const RXERRC: usize = 0x0400C;
    /// Missed Packet Count.
    pub const MPC: usize = 0x04010;
    /// Single Collision Count.
    pub const SCC: usize = 0x04014;
    /// Excessive Collision Count.
    pub const ECOL: usize = 0x04018;
    /// Multiple Collision Count.
    pub const MCC: usize = 0x0401C;
    /// Late Collision Count.
    pub const LATECOL: usize = 0x04020;
    /// Collision Count.
    pub const COLC: usize = 0x04028;
    /// Receive Error Count (`IGC_RERC`).
    pub const RERC: usize = 0x0402C;
    /// Defer Count.
    pub const DC: usize = 0x04030;
    /// Tx with No CRS.
    pub const TNCRS: usize = 0x04034;
    /// Host Transmit Discarded by MAC.
    pub const HTDPMC: usize = 0x0403C;
    /// Receive Length Error Count.
    pub const RLEC: usize = 0x04040;
    /// XON Rx Count.
    pub const XONRXC: usize = 0x04048;
    /// XON Tx Count.
    pub const XONTXC: usize = 0x0404C;
    /// XOFF Rx Count.
    pub const XOFFRXC: usize = 0x04050;
    /// XOFF Tx Count.
    pub const XOFFTXC: usize = 0x04054;
    /// Flow Control Rx Unsupported Count.
    pub const FCRUC: usize = 0x04058;
    /// Packets Rx (64 bytes).
    pub const PRC64: usize = 0x0405C;
    /// Packets Rx (65-127 bytes).
    pub const PRC127: usize = 0x04060;
    /// Packets Rx (128-255 bytes).
    pub const PRC255: usize = 0x04064;
    /// Packets Rx (256-511 bytes).
    pub const PRC511: usize = 0x04068;
    /// Packets Rx (512-1023 bytes).
    pub const PRC1023: usize = 0x0406C;
    /// Packets Rx (1024-1522 bytes).
    pub const PRC1522: usize = 0x04070;
    /// Good Packets Rx Count.
    pub const GPRC: usize = 0x04074;
    /// Broadcast Packets Rx Count.
    pub const BPRC: usize = 0x04078;
    /// Multicast Packets Rx Count.
    pub const MPRC: usize = 0x0407C;
    /// Good Packets Tx Count.
    pub const GPTC: usize = 0x04080;
    /// Good Octets Rx Count Low.
    pub const GORCL: usize = 0x04088;
    /// Good Octets Rx Count High.
    pub const GORCH: usize = 0x0408C;
    /// Good Octets Tx Count Low.
    pub const GOTCL: usize = 0x04090;
    /// Good Octets Tx Count High.
    pub const GOTCH: usize = 0x04094;
    /// Rx No Buffers Count.
    pub const RNBC: usize = 0x040A0;
    /// Rx Undersize Count.
    pub const RUC: usize = 0x040A4;
    /// Rx Fragment Count.
    pub const RFC: usize = 0x040A8;
    /// Rx Oversize Count.
    pub const ROC: usize = 0x040AC;
    /// Rx Jabber Count.
    pub const RJC: usize = 0x040B0;
    /// Management Packets Rx Count.
    pub const MGTPRC: usize = 0x040B4;
    /// Management Packets Dropped Count.
    pub const MGTPDC: usize = 0x040B8;
    /// Management Packets Tx Count.
    pub const MGTPTC: usize = 0x040BC;
    /// Total Octets Rx Low.
    pub const TORL: usize = 0x040C0;
    /// Total Octets Rx High.
    pub const TORH: usize = 0x040C4;
    /// Total Octets Tx Low.
    pub const TOTL: usize = 0x040C8;
    /// Total Octets Tx High.
    pub const TOTH: usize = 0x040CC;
    /// Total Packets Rx.
    pub const TPR: usize = 0x040D0;
    /// Total Packets Tx.
    pub const TPT: usize = 0x040D4;
    /// Packets Tx (64 bytes).
    pub const PTC64: usize = 0x040D8;
    /// Packets Tx (65-127 bytes).
    pub const PTC127: usize = 0x040DC;
    /// Packets Tx (128-255 bytes).
    pub const PTC255: usize = 0x040E0;
    /// Packets Tx (256-511 bytes).
    pub const PTC511: usize = 0x040E4;
    /// Packets Tx (512-1023 bytes).
    pub const PTC1023: usize = 0x040E8;
    /// Packets Tx (1024-1522 bytes).
    pub const PTC1522: usize = 0x040EC;
    /// Multicast Packets Tx Count.
    pub const MPTC: usize = 0x040F0;
    /// Broadcast Packets Tx Count.
    pub const BPTC: usize = 0x040F4;
    /// TCP Segmentation Context Tx.
    pub const TSCTC: usize = 0x040F8;
    /// Interrupt Assertion Count.
    pub const IAC: usize = 0x04100;
    /// Rx Packets To Host.
    pub const RPTHC: usize = 0x04104;
    /// Host Good Packets Tx Count.
    pub const HGPTC: usize = 0x04118;
    /// Rx Descriptor Minimum Threshold Count.
    pub const RXDMTC: usize = 0x04120;
    /// Host Good Octets Received Count Low.
    pub const HGORCL: usize = 0x04128;
    /// Host Good Octets Received Count High.
    pub const HGORCH: usize = 0x0412C;
    /// Host Good Octets Transmit Count Low.
    pub const HGOTCL: usize = 0x04130;
    /// Host Good Octets Transmit Count High.
    pub const HGOTCH: usize = 0x04134;
    /// Length Errors Count.
    pub const LENERRS: usize = 0x04138;
    /// EEE Tx LPI Count.
    pub const TLPIC: usize = 0x04148;
    /// EEE Rx LPI Count.
    pub const RLPIC: usize = 0x0414C;
    /// The clear-on-read block (`CRCERRS` through `RLPIC`).
    pub const RANGE: core::ops::RangeInclusive<usize> = CRCERRS..=RLPIC;

    /// `igc_clear_hw_cntrs_base()`'s reads, in Linux's order.
    pub const CLEAR_ORDER: [usize; 64] = [
        CRCERRS, MPC, SCC, ECOL, MCC, LATECOL, COLC, RERC, DC, RLEC, XONRXC, XONTXC, XOFFRXC,
        XOFFTXC, FCRUC, GPRC, BPRC, MPRC, GPTC, GORCL, GORCH, GOTCL, GOTCH, RNBC, RUC, RFC, ROC,
        RJC, TORL, TORH, TOTL, TOTH, TPR, TPT, MPTC, BPTC, PRC64, PRC127, PRC255, PRC511, PRC1023,
        PRC1522, PTC64, PTC127, PTC255, PTC511, PTC1023, PTC1522, ALGNERRC, RXERRC, TNCRS, HTDPMC,
        TSCTC, MGTPRC, MGTPDC, MGTPTC, IAC, RPTHC, TLPIC, RLPIC, HGPTC, RXDMTC, HGORCL, HGORCH,
    ];
    /// The rest of `igc_clear_hw_cntrs_base()`, after [`CLEAR_ORDER`].
    pub const CLEAR_TAIL: [usize; 3] = [HGOTCL, HGOTCH, LENERRS];
}

// ---------------------------------------------------------------------------
// Constants
// ---------------------------------------------------------------------------

/// Assorted values from `igc_defines.h`.
pub mod val {
    /// `ETH_P_8021Q`, written to `VET`.
    pub const ETHERNET_IEEE_VLAN_TYPE: u32 = 0x8100;
    /// `MAX_JUMBO_FRAME_SIZE` (9728 bytes, "as per the EAS").
    pub const MAX_JUMBO_FRAME_SIZE: u32 = 0x2600;
    /// `IGC_PBA_34K`.
    pub const PBA_34K: u32 = 0x22;
    /// `IGC_COLLISION_THRESHOLD`.
    pub const COLLISION_THRESHOLD: u32 = 15;
    /// `IGC_COLLISION_DISTANCE`.
    pub const COLLISION_DISTANCE: u32 = 63;
    /// `FLOW_CONTROL_ADDRESS_LOW`.
    pub const FLOW_CONTROL_ADDRESS_LOW: u32 = 0x00C2_8001;
    /// `FLOW_CONTROL_ADDRESS_HIGH`.
    pub const FLOW_CONTROL_ADDRESS_HIGH: u32 = 0x0000_0100;
    /// `FLOW_CONTROL_TYPE`.
    pub const FLOW_CONTROL_TYPE: u32 = 0x8808;
    /// `IGC_FCRTL_XONE`.
    pub const FCRTL_XONE: u32 = 0x8000_0000;
    /// `IGC_EITR_CNT_IGNR`.
    pub const EITR_CNT_IGNR: u32 = 0x8000_0000;
    /// `IGC_QVECTOR_MASK`.
    pub const QVECTOR_MASK: u32 = 0x7FFC;
    /// `IGC_ITR_VAL_MASK`: what a zero interval becomes.
    pub const ITR_VAL_MASK: u32 = 0x04;
    /// `IGC_RXPBSIZE_EXP_BMC_DEFAULT`: 34 KiB express + 2 KiB BMC
    /// (I225/I226 SW User Manual §8.3.1).
    pub const RXPBSIZE_EXP_BMC_DEFAULT: u32 = 0x22 | (2 << 6);
    /// `IGC_TXPBSIZE_DEFAULT`: 20 KiB queue 0, 4 KiB OS-to-BMC (§8.3.2).
    pub const TXPBSIZE_DEFAULT: u32 = 0x14 | (4 << 24);
    /// `IGC_RXPBS_SIZE_I225_MASK`.
    pub const RXPBS_SIZE_MASK: u32 = 0x3F;
    /// `IGC_DTXMXPKTSZ_DEFAULT`: 9728-byte jumbo frames.
    pub const DTXMXPKTSZ_DEFAULT: u32 = 0x98;
    /// `IGC_SWFW_EEP_SM`.
    pub const SWFW_EEP_SM: u16 = 0x1;
    /// `IGC_SWFW_PHY0_SM`.
    pub const SWFW_PHY0_SM: u16 = 0x2;
    /// `IGC_EERD_EEWR_MAX_COUNT`: words per semaphore hold.
    pub const EERD_EEWR_MAX_COUNT: u16 = 512;
    /// `NVM_CHECKSUM_REG`.
    pub const NVM_CHECKSUM_REG: u16 = 0x3F;
    /// `NVM_SUM`.
    pub const NVM_SUM: u16 = 0xBABA;
    /// `IGC_LTRMINV_LSNP_REQ` / `IGC_LTRMAXV_LSNP_REQ`.
    pub const LTR_LSNP_REQ: u32 = 0x8000;
    /// `IGC_LTRMINV_SCALE_SHIFT` / `IGC_LTRMAXV_SCALE_SHIFT`.
    pub const LTR_SCALE_SHIFT: u32 = 10;
    /// `IGC_LTRMINV_LTRV_MASK` / `IGC_LTRMAXV_LTRV_MASK`.
    pub const LTR_VALUE_MASK: u32 = 0x3FF;
    /// `IGC_LTRC_EEEMS_EN`.
    pub const LTRC_EEEMS_EN: u32 = 0x20;
    /// `IGC_FACTPS_MNGCG`.
    pub const FACTPS_MNGCG: u32 = 0x2000_0000;
    /// `IGC_FWSM_MODE_MASK`.
    pub const FWSM_MODE_MASK: u32 = 0xE;
    /// `igc_mng_mode_pt << IGC_FWSM_MODE_SHIFT` (pass-through, 2).
    pub const FWSM_MODE_PT: u32 = 2 << 1;
    /// `IGC_RFCTL_IPV6_EX_DIS`.
    pub const RFCTL_IPV6_EX_DIS: u32 = 0x0001_0000;
    /// `IGC_RFCTL_LEF`.
    pub const RFCTL_LEF: u32 = 0x0004_0000;
    /// `IGC_RXPBSIZE_EXP_MASK | IGC_BMC2OSPBSIZE_MASK | IGC_RXPBSIZE_BE_MASK`.
    pub const RXPBS_SIZES_MASK: u32 = 0x0003_FFFF;
    /// `IGC_TQAVCTRL_TRANSMIT_MODE_TSN | _ENHANCED_QAV | _FUTSCDDIS |
    /// _PREEMPT_ENA | _MIN_FRAG_MASK`: what `igc_tsn_disable_offload()` clears.
    pub const TQAVCTRL_TSN_BITS: u32 = 0x1 | 0x8 | 0x80 | 0x2 | 0xC000;
    /// `IGC_TXARB` priority fields (`IGC_TXARB_TXQ_PRIO_0..3_MASK`).
    pub const TXARB_PRIO_MASK: u32 = 0xFF;
    /// The default arbitration: priority `n` is queue `n`.
    pub const TXARB_DEFAULT: u32 = (1 << 2) | (2 << 4) | (3 << 6);
    /// `IGC_RETX_CTL_WATERMARK_MASK`.
    pub const RETX_CTL_WATERMARK_MASK: u32 = 0xF;
    /// `NSEC_PER_SEC`: the idle Qbv cycle and window end.
    pub const NSEC_PER_SEC: u32 = 1_000_000_000;
}

// ---------------------------------------------------------------------------
// Bit fields
// ---------------------------------------------------------------------------

bitfield! {
    /// Device Control (`IGC_CTRL_*`).
    pub struct Ctrl(u32) {
        /// Full duplex (forced).
        FD: [0],
        /// Master disable (`IGC_CTRL_GIO_MASTER_DISABLE`).
        GIO_MASTER_DISABLE: [2],
        /// Set link up.
        SLU: [6],
        /// Forced speed (`IGC_CTRL_SPEED_MASK`, bits 10:8).
        SPEED: [8..11],
        /// Force speed.
        FRCSPD: [11],
        /// Force duplex.
        FRCDPX: [12],
        /// D3 wake-up capability (`IGC_CTRL_ADVD3WUC`).
        ADVD3WUC: [20],
        /// SDP0 direction.
        SDP0_DIR: [22],
        /// SDP1 direction.
        SDP1_DIR: [23],
        /// Global reset (self-clearing).
        RST: [26],
        /// Receive flow control enable.
        RFCE: [27],
        /// Transmit flow control enable.
        TFCE: [28],
        /// VLAN mode enable (strip on receive).
        VME: [30],
        /// PHY reset.
        PHY_RST: [31],
    }
}

impl Ctrl {
    /// `IGC_CTRL_SPEED_10`.
    pub const SPEED_10: u32 = 0;
    /// `IGC_CTRL_SPEED_100`.
    pub const SPEED_100: u32 = 1;
}

bitfield! {
    /// Device Status (`IGC_STATUS_*`).
    pub struct Status(u32) {
        /// Full duplex.
        FD: [0],
        /// Link up.
        LU: [1],
        /// PCI function (`IGC_STATUS_FUNC_MASK`).
        FUNC: [2..4],
        /// Transmission paused.
        TXOFF: [4],
        /// 100 Mb/s.
        SPEED_100: [6],
        /// 1000 Mb/s (also set at 2.5 Gb/s).
        SPEED_1000: [7],
        /// PCIe master requests pending.
        GIO_MASTER_ENABLE: [19],
        /// 2.5 Gb/s (`IGC_STATUS_SPEED_2500`), with `SPEED_1000`.
        SPEED_2500: [22],
    }
}

bitfield! {
    /// EEPROM/Flash Control (`IGC_EECD_*`).
    pub struct Eecd(u32) {
        /// NVM access request.
        REQ: [6],
        /// NVM access grant.
        GNT: [7],
        /// NVM auto read done.
        AUTO_RD: [9],
        /// Addressing: 0 = small, 1 = large.
        ADDR_BITS: [10],
        /// NVM size: `1 << (SIZE_EX + 6)` words (`IGC_EECD_SIZE_EX_MASK`).
        SIZE_EX: [11..15],
        /// Flash detected (`IGC_EECD_FLASH_DETECTED_I225`).
        FLASH_DETECTED: [19],
        /// Update flash from the shadow RAM (`IGC_EECD_FLUPD_I225`).
        FLUPD: [23],
        /// Flash update done (`IGC_EECD_FLUDONE_I225`).
        FLUDONE: [26],
    }
}

bitfield! {
    /// Shadow RAM read/write (`IGC_NVM_RW_*`): start, done, word address,
    /// data.
    pub struct Eerd(u32) {
        /// Start (`IGC_NVM_RW_REG_START`).
        START: [0],
        /// Done (`IGC_NVM_RW_REG_DONE`).
        DONE: [1],
        /// Word address (`IGC_NVM_RW_ADDR_SHIFT`).
        ADDR: [2..16],
        /// Data (`IGC_NVM_RW_REG_DATA`).
        DATA: [16..32],
    }
}

bitfield! {
    /// Extended Device Control (`IGC_CTRL_EXT_*`).
    pub struct CtrlExt(u32) {
        /// SDP2 direction.
        SDP2_DIR: [10],
        /// SDP3 direction.
        SDP3_DIR: [11],
        /// Driver loaded (`IGC_CTRL_EXT_DRV_LOAD`).
        DRV_LOAD: [28],
    }
}

bitfield! {
    /// MDI Control (`IGC_MDIC_*`).
    pub struct Mdic(u32) {
        /// Data.
        DATA: [0..16],
        /// PHY register.
        REG: [16..21],
        /// PHY address.
        PHY: [21..26],
        /// Op: 1 = write, 2 = read.
        OP: [26..28],
        /// Ready.
        READY: [28],
        /// Error.
        ERROR: [30],
    }
}

impl Mdic {
    /// `IGC_MDIC_OP_WRITE >> 26`.
    pub const OP_WRITE: u32 = 1;
    /// `IGC_MDIC_OP_READ >> 26`.
    pub const OP_READ: u32 = 2;
}

bitfield! {
    /// Interrupt causes (`IGC_ICR_*`, `IGC_IMS_*`).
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
        /// Rx timer.
        RXT0: [7],
        /// Time sync.
        TS: [19],
        /// DMA out of sync.
        DOUTSYNC: [28],
        /// Device reset asserted.
        DRSTA: [30],
        /// Interrupt asserted.
        INT_ASSERTED: [31],
    }
}

impl Icr {
    /// `IMS_ENABLE_MASK`: `RXT0 | TXDW | RXDMT0 | RXSEQ | LSC` (igc drops
    /// igb's `DOUTSYNC` here).
    pub const ENABLE_MASK: Self = Self(0)
        .with(Self::RXT0, 1)
        .with(Self::TXDW, 1)
        .with(Self::RXDMT0, 1)
        .with(Self::RXSEQ, 1)
        .with(Self::LSC, 1);
}

bitfield! {
    /// General Purpose Interrupt Enable (`IGC_GPIE_*`).
    pub struct Gpie(u32) {
        /// Non-selective `ICR` clear on read.
        NSICR: [0],
        /// MSI-X mode.
        MSIX_MODE: [4],
        /// Extended interrupt auto-mask enable.
        EIAME: [30],
        /// PBA support.
        PBA: [31],
    }
}

bitfield! {
    /// Receive Control (`IGC_RCTL_*`).
    pub struct Rctl(u32) {
        /// Enable.
        EN: [1],
        /// Store bad packets.
        SBP: [2],
        /// Unicast promiscuous.
        UPE: [3],
        /// Multicast promiscuous.
        MPE: [4],
        /// Long packet enable.
        LPE: [5],
        /// Loopback mode (`IGC_RCTL_LBM_MAC` = 1, `_TCVR` = 3).
        LBM: [6..8],
        /// Rx descriptor minimum threshold size.
        RDMTS: [8..10],
        /// Multicast offset (`IGC_RCTL_MO_SHIFT`).
        MO: [12..14],
        /// Broadcast accept.
        BAM: [15],
        /// Buffer size (`IGC_RCTL_SZ_256` = 3).
        SZ: [16..18],
        /// Canonical form enable.
        CFIEN: [19],
        /// Discard pause frames.
        DPF: [22],
        /// Pass MAC control frames.
        PMCF: [23],
        /// Strip Ethernet CRC.
        SECRC: [26],
    }
}

bitfield! {
    /// Transmit Control (`IGC_TCTL_*`).
    pub struct Tctl(u32) {
        /// Enable.
        EN: [1],
        /// Pad short packets.
        PSP: [3],
        /// Collision threshold.
        CT: [4..12],
        /// Collision distance.
        COLD: [12..22],
        /// Re-transmit on late collision.
        RTLC: [24],
    }
}

bitfield! {
    /// Split and Replication Receive Control (`IGC_SRRCTL_*`).
    pub struct Srrctl(u32) {
        /// Packet buffer size, 1 KiB units.
        BSIZEPKT: [0..7],
        /// Header buffer size, 64-byte units.
        BSIZEHDR: [8..14],
        /// Timer 1 select for timestamps.
        TIMER1SEL: [14..16],
        /// Timer 0 select for timestamps.
        TIMER0SEL: [17..19],
        /// Descriptor type (`IGC_SRRCTL_DESCTYPE_ADV_ONEBUF` = 1).
        DESCTYPE: [25..28],
        /// Timestamp received packets in the buffer (`IGC_SRRCTL_TIMESTAMP`).
        TIMESTAMP: [30],
    }
}

impl Srrctl {
    /// `IGC_SRRCTL_DESCTYPE_ADV_ONEBUF >> 25`.
    pub const DESCTYPE_ADV_ONEBUF: u32 = 1;
}

bitfield! {
    /// Rx Descriptor Control (`IGC_RXDCTL_*`).
    pub struct Rxdctl(u32) {
        /// Prefetch threshold.
        PTHRESH: [0..5],
        /// Host threshold.
        HTHRESH: [8..13],
        /// Write-back threshold.
        WTHRESH: [16..21],
        /// Queue enable.
        QUEUE_ENABLE: [25],
        /// Software flush.
        SWFLUSH: [26],
    }
}

bitfield! {
    /// Tx Descriptor Control (`IGC_TXDCTL_*`).
    pub struct Txdctl(u32) {
        /// Prefetch threshold.
        PTHRESH: [0..5],
        /// Host threshold.
        HTHRESH: [8..13],
        /// Write-back threshold.
        WTHRESH: [16..21],
        /// Queue enable.
        QUEUE_ENABLE: [25],
        /// Software flush.
        SWFLUSH: [26],
        /// High priority (TSN).
        PRIORITY: [27],
    }
}

bitfield! {
    /// Rx Checksum Control (`IGC_RXCSUM_*`).
    pub struct Rxcsum(u32) {
        /// IP checksum offload (default 1).
        IPOFL: [8],
        /// TCP/UDP checksum offload (default 1).
        TUOFL: [9],
        /// CRC32 (SCTP) offload.
        CRCOFL: [11],
        /// Packet checksum disable: report the RSS hash instead.
        PCSD: [13],
    }
}

bitfield! {
    /// Multiple Receive Control (`IGC_MRQC_*`).
    pub struct Mrqc(u32) {
        /// Mode (`IGC_MRQC_ENABLE_RSS_MQ` = 2).
        ENABLE: [0..3],
        /// Default queue (`IGC_MRQC_DEFAULT_QUEUE_MASK`).
        DEFAULT_QUEUE: [3..6],
        /// Hash TCP/IPv4.
        RSS_FIELD_IPV4_TCP: [16],
        /// Hash IPv4.
        RSS_FIELD_IPV4: [17],
        /// Hash TCP/IPv6 with extensions.
        RSS_FIELD_IPV6_TCP_EX: [18],
        /// Hash IPv6.
        RSS_FIELD_IPV6: [20],
        /// Hash TCP/IPv6.
        RSS_FIELD_IPV6_TCP: [21],
        /// Hash UDP/IPv4.
        RSS_FIELD_IPV4_UDP: [22],
        /// Hash UDP/IPv6.
        RSS_FIELD_IPV6_UDP: [23],
    }
}

impl Mrqc {
    /// `IGC_MRQC_ENABLE_RSS_MQ`.
    pub const ENABLE_RSS_MQ: u32 = 2;
}

bitfield! {
    /// Receive Address High (`IGC_RAH_*`).
    pub struct Rah(u32) {
        /// Address bytes 4..6.
        RAH: [0..16],
        /// Address select (`IGC_RAH_ASEL_SRC_ADDR` = 1: match source).
        ASEL: [16..18],
        /// Queue select.
        QSEL: [18..20],
        /// Queue select enable.
        QSEL_ENABLE: [28],
        /// Address valid.
        AV: [31],
    }
}

bitfield! {
    /// Management Control (`IGC_MANC_*`).
    pub struct Manc(u32) {
        /// SMBus enabled.
        SMBUS_EN: [0],
        /// ASF enabled.
        ASF_EN: [1],
        /// Receive TCO packets.
        RCV_TCO_EN: [17],
        /// Firmware blocks PHY resets (`IGC_MANC_BLK_PHY_RST_ON_IDE`).
        BLK_PHY_RST_ON_IDE: [18],
    }
}

bitfield! {
    /// Software semaphore (`IGC_SWSM_*`).
    pub struct Swsm(u32) {
        /// Driver semaphore (set by the read that finds it clear).
        SMBI: [0],
        /// Firmware semaphore (latches when software wins).
        SWESMBI: [1],
    }
}

bitfield! {
    /// PHY Power Management (`IGC_I225_PHPM`).
    pub struct Phpm(u32) {
        /// Go link disconnect.
        GO_LINKD: [5],
        /// Internal PHY reset completion (`IGC_PHY_RST_COMP`).
        RST_COMP: [8],
    }
}

bitfield! {
    /// Energy Efficient Ethernet control (`IGC_EEER_*`).
    pub struct Eeer(u32) {
        /// Tx LPI enable.
        TX_LPI_EN: [16],
        /// Rx LPI enable.
        RX_LPI_EN: [17],
        /// LPI on flow control.
        LPI_FC: [18],
        /// EEE negotiated (read only).
        EEE_NEG: [29],
    }
}

bitfield! {
    /// Internal PHY Configuration (`IGC_IPCNFG_*`).
    pub struct Ipcnfg(u32) {
        /// Advertise EEE at 100 Mb/s.
        EEE_100M_AN: [2],
        /// Advertise EEE at 1 Gb/s.
        EEE_1G_AN: [3],
        /// Advertise EEE at 2.5 Gb/s.
        EEE_2_5G_AN: [4],
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn offsets_match_igc_regs_h() {
        assert_eq!(ICR.offset, 0x1500);
        assert_eq!(IMS.offset, 0x1508);
        assert_eq!(EERD.offset, 0x12014);
        assert_eq!(rdt(0).offset, 0xC018);
        assert_eq!(rdt(3).offset, 0xC0D8);
        assert_eq!(tdt(1).offset, 0xE058);
        assert_eq!(txdctl(2).offset, 0xE0A8);
        assert_eq!(srrctl(1).offset, 0xC04C);
        assert_eq!(rqdpc(1).offset, 0xC070);
        assert_eq!(rah(15).offset, 0x5404 + 15 * 8);
        assert_eq!(reta(31).offset, 0x5C7C);
        assert_eq!(rssrk(9).offset, 0x5CA4);
        assert_eq!(eitr(9).offset, 0x16A4);
        assert_eq!(stats::CLEAR_ORDER.len() + stats::CLEAR_TAIL.len(), 67);
        assert!(stats::CLEAR_ORDER.iter().all(|o| stats::RANGE.contains(o)));
    }

    #[test]
    fn bits_match_igc_defines_h() {
        assert_eq!(Ctrl(0).with(Ctrl::RST, 1).0, 0x0400_0000);
        assert_eq!(Ctrl(0).with(Ctrl::PHY_RST, 1).0, 0x8000_0000);
        assert_eq!(Ctrl(0).with(Ctrl::SPEED, 7).0, 0x0700);
        assert_eq!(Status(0).with(Status::SPEED_2500, 1).0, 0x0040_0000);
        assert_eq!(Status(0).with(Status::GIO_MASTER_ENABLE, 1).0, 0x0008_0000);
        assert_eq!(Eecd(0).with(Eecd::SIZE_EX, 0xF).0, 0x7800);
        assert_eq!(Eecd(0).with(Eecd::FLUDONE, 1).0, 0x0400_0000);
        assert_eq!(Eecd(0).with(Eecd::FLUPD, 1).0, 0x0080_0000);
        assert_eq!(Eecd(0).with(Eecd::FLASH_DETECTED, 1).0, 0x0008_0000);
        assert_eq!(Mdic(0).with(Mdic::OP, Mdic::OP_READ).0, 0x0800_0000);
        assert_eq!(Mdic(0).with(Mdic::READY, 1).0, 0x1000_0000);
        assert_eq!(Icr::ENABLE_MASK.0, 0x9D);
        assert_eq!(
            Gpie(0).with(Gpie::EIAME, 1).with(Gpie::PBA, 1).0,
            0xC000_0000
        );
        assert_eq!(Rctl(0).with(Rctl::SECRC, 1).0, 0x0400_0000);
        assert_eq!(Rctl(0).with(Rctl::SZ, 3).0, 0x0003_0000);
        assert_eq!(Tctl(0).with(Tctl::COLD, 0x3FF).0, 0x003F_F000);
        assert_eq!(Srrctl(0).with(Srrctl::DESCTYPE, 1).0, 0x0200_0000);
        assert_eq!(Txdctl(0).with(Txdctl::QUEUE_ENABLE, 1).0, 0x0200_0000);
        assert_eq!(Rxcsum(0).with(Rxcsum::PCSD, 1).0, 0x2000);
        assert_eq!(Mrqc(0).with(Mrqc::RSS_FIELD_IPV6_UDP, 1).0, 0x0080_0000);
        assert_eq!(Rah(0).with(Rah::QSEL_ENABLE, 1).0, 0x1000_0000);
        assert_eq!(Manc(0).with(Manc::BLK_PHY_RST_ON_IDE, 1).0, 0x0004_0000);
        assert_eq!(Phpm(0).with(Phpm::RST_COMP, 1).0, 0x0100);
        assert_eq!(Eeer(0).with(Eeer::EEE_NEG, 1).0, 0x2000_0000);
        assert_eq!(Ipcnfg(0).with(Ipcnfg::EEE_2_5G_AN, 1).0, 0x10);
        assert_eq!(val::RXPBSIZE_EXP_BMC_DEFAULT, 0xA2);
        assert_eq!(val::TXPBSIZE_DEFAULT, 0x0400_0014);
    }
}
