//! The clear-on-read statistics block every family shares (Linux
//! `e1000_regs.h` `E1000_CRCERRS`..`E1000_LENERRS`; `igc_regs.h`), and the
//! `*_clear_hw_cntrs_*()` read sequences: Linux's base and extended lists,
//! as tables a driver chains.
//!
//! Each counter clears when read; the octet pairs clear on reading the
//! high half.

use hw::{Mmio, Reg};

// The block, offset by offset (`E1000_*`).
/// CRC Error Count.
pub const CRCERRS: usize = 0x04000;
/// Alignment Error Count.
pub const ALGNERRC: usize = 0x04004;
/// Symbol Error Count.
pub const SYMERRS: usize = 0x04008;
/// Rx Error Count.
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
/// Defer Count.
pub const DC: usize = 0x04030;
/// Tx with No CRS.
pub const TNCRS: usize = 0x04034;
/// Sequence Error Count.
pub const SEC: usize = 0x04038;
/// Carrier Extension Error Count.
pub const CEXTERR: usize = 0x0403C;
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
/// TCP Segmentation Context Tx Fail.
pub const TSCTFC: usize = 0x040FC;
/// Interrupt Assertion Count.
pub const IAC: usize = 0x04100;
/// Rx Packets to Host (`E1000_RPTHC`).
pub const RPTHC: usize = 0x04104;
/// Interrupt Cause Rx Absolute Timer Expire Count.
pub const ICRXATC: usize = 0x04108;
/// Interrupt Cause Tx Packet Timer Expire Count.
pub const ICTXPTC: usize = 0x0410C;
/// Interrupt Cause Tx Absolute Timer Expire Count.
pub const ICTXATC: usize = 0x04110;
/// Host Good Packets Tx (`E1000_HGPTC`).
pub const HGPTC: usize = 0x04118;
/// Interrupt Cause Tx Queue Min Threshold Count.
pub const ICTXQMTC: usize = 0x0411C;
/// Interrupt Cause Rx Desc Min Threshold Count.
pub const ICRXDMTC: usize = 0x04120;
/// Interrupt Cause Receiver Overrun Count.
pub const ICRXOC: usize = 0x04124;
/// Host Good Octets Rx Low.
pub const HGORCL: usize = 0x04128;
/// Host Good Octets Rx High.
pub const HGORCH: usize = 0x0412C;
/// Host Good Octets Tx Low.
pub const HGOTCL: usize = 0x04130;
/// Host Good Octets Tx High.
pub const HGOTCH: usize = 0x04134;
/// Length Errors.
pub const LENERRS: usize = 0x04138;
/// Switch Circuit breaker... SerDes/SGMII Code Violation Packet Count
/// (`E1000_SCVPC`), not to be read on copper.
pub const SCVPC: usize = 0x04228;
/// The whole clear-on-read range the model treats as counters.
pub const RANGE: core::ops::RangeInclusive<usize> = CRCERRS..=LENERRS;

/// `e1000_clear_hw_cntrs_base()`'s list (every family).
pub const BASE: &[usize] = &[
    CRCERRS, SYMERRS, MPC, SCC, ECOL, MCC, LATECOL, COLC, DC, SEC, RLEC, XONRXC, XONTXC, XOFFRXC,
    XOFFTXC, FCRUC, GPRC, BPRC, MPRC, GPTC, GORCL, GORCH, GOTCL, GOTCH, RNBC, RUC, RFC, ROC, RJC,
    TORL, TORH, TOTL, TOTH, TPR, TPT, MPTC, BPTC,
];

/// `igb_clear_hw_cntrs_82575()`'s additions after the base list.
pub const EXTRA_82575: &[usize] = &[
    PRC64, PRC127, PRC255, PRC511, PRC1023, PRC1522, PTC64, PTC127, PTC255, PTC511, PTC1023,
    PTC1522, ALGNERRC, RXERRC, TNCRS, CEXTERR, TSCTC, TSCTFC, MGTPRC, MGTPDC, MGTPTC, IAC, ICRXOC,
    RPTHC, ICRXATC, ICTXPTC, ICTXATC, HGPTC, ICTXQMTC, ICRXDMTC, HGORCL, HGORCH, HGOTCL, HGOTCH,
    LENERRS,
];

/// Read (and so clear) every counter in `offsets`, in order.
#[inline]
pub fn read_clear<M: Mmio>(regs: &M, offsets: &[usize]) {
    for &o in offsets {
        let _ = regs.read(Reg::<u32>::new(o));
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn lists_stay_in_the_block() {
        for &o in BASE.iter().chain(EXTRA_82575) {
            assert!(RANGE.contains(&o) && o % 4 == 0, "{o:#x}");
        }
        assert_eq!(BASE.len() + EXTRA_82575.len(), 72);
    }
}
