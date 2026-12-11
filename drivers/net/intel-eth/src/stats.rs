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

/// The accumulated counters, the fields Linux's `*_update_stats()`
/// maintain (`struct igc_hw_stats`, `struct e1000_hw_stats`). Each family
/// reads its own list of registers into them ([`Read`], [`reads!`](crate::reads)):
/// which registers a MAC has, and in what order Linux reads them, is the
/// family's; the 64-bit totals and the derived interface counters are
/// shared.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Default)]
#[allow(missing_docs)]
pub struct HwStats {
    pub crcerrs: u64,
    pub gprc: u64,
    pub gorc: u64,
    pub bprc: u64,
    pub mprc: u64,
    pub roc: u64,
    pub prc64: u64,
    pub prc127: u64,
    pub prc255: u64,
    pub prc511: u64,
    pub prc1023: u64,
    pub prc1522: u64,
    pub tlpic: u64,
    pub rlpic: u64,
    pub hgptc: u64,
    pub mpc: u64,
    pub scc: u64,
    pub ecol: u64,
    pub mcc: u64,
    pub latecol: u64,
    pub dc: u64,
    pub rlec: u64,
    pub xonrxc: u64,
    pub xontxc: u64,
    pub xoffrxc: u64,
    pub xofftxc: u64,
    pub fcruc: u64,
    pub gptc: u64,
    pub gotc: u64,
    pub rnbc: u64,
    pub ruc: u64,
    pub rfc: u64,
    pub rjc: u64,
    pub tor: u64,
    pub tot: u64,
    pub tpr: u64,
    pub ptc64: u64,
    pub ptc127: u64,
    pub ptc255: u64,
    pub ptc511: u64,
    pub ptc1023: u64,
    pub ptc1522: u64,
    pub mptc: u64,
    pub bptc: u64,
    pub tpt: u64,
    pub colc: u64,
    pub algnerrc: u64,
    pub tsctc: u64,
    pub iac: u64,
    pub mgptc: u64,
    pub mgprc: u64,
    pub mgpdc: u64,
    /// `RQDPC` summed over the queues (`rx_stats.drops`, `rx_fifo_errors`).
    pub rqdpc: u64,
    /// Not read by igc (Linux keeps it zero there too, though the derived
    /// counters name it).
    pub rxerrc: u64,
    /// See `rxerrc`.
    pub cexterr: u64,
    /// See `rxerrc`.
    pub tncrs: u64,
    // The counters igb reads that igc does not (`struct e1000_hw_stats`).
    pub symerrs: u64,
    pub sec: u64,
    pub tsctfc: u64,
    pub icrxoc: u64,
    pub icrxptc: u64,
    pub icrxatc: u64,
    pub ictxptc: u64,
    pub ictxatc: u64,
    pub ictxqec: u64,
    pub ictxqmtc: u64,
    pub icrxdmtc: u64,
    /// OS-to-BMC packets received by the BMC.
    pub o2bgptc: u64,
    /// OS-to-BMC packets sent by the host.
    pub o2bspc: u64,
    /// BMC-to-OS packets sent by the BMC.
    pub b2ospc: u64,
    /// BMC-to-OS packets received by the host.
    pub b2ogprc: u64,
}

/// One register read of an update: add the value to a counter, or read
/// only to clear (the high half of an octet pair whose low half was
/// taken). Generic over the counter struct `S`: [`HwStats`] for the
/// `e1000` families, a family's own (ixgbe's) through
/// [`reads!`](crate::reads)`[in S; ..]` and [`accumulate`].
pub struct Read<S = HwStats> {
    /// The register.
    pub offset: usize,
    /// The counter it adds to, if any.
    pub into: Option<fn(&mut S) -> &mut u64>,
}

impl<S> Clone for Read<S> {
    fn clone(&self) -> Self {
        *self
    }
}
impl<S> Copy for Read<S> {}

/// Add each read in `list`, in order, to its counter in `stats`.
/// `read(offset)` reads a register, so the arithmetic is testable without
/// a device.
pub fn accumulate<S>(stats: &mut S, list: &[Read<S>], mut read: impl FnMut(usize) -> u32) {
    for r in list {
        let v = u64::from(read(r.offset));
        if let Some(f) = r.into {
            let c = f(stats);
            *c = c.wrapping_add(v);
        }
    }
}

impl<S> core::fmt::Debug for Read<S> {
    fn fmt(&self, f: &mut core::fmt::Formatter<'_>) -> core::fmt::Result {
        write!(f, "Read({:#x}, {})", self.offset, self.into.is_some())
    }
}

/// A list of [`Read`]s as a table, `counter <- OFFSET` (or `_ <- OFFSET`
/// to read and discard), in the order Linux reads them:
///
/// ```
/// use intel_eth::stats::{self, HwStats, Read};
/// const LIST: &[Read] = intel_eth::reads![gorc <- stats::GORCL, _ <- stats::GORCH];
/// let mut s = HwStats::default();
/// s.accumulate(LIST, |o| if o == stats::GORCL { 7 } else { 1 });
/// assert_eq!(s.gorc, 7);
/// ```
///
/// A family with its own counter struct names it first, `in Type;`:
///
/// ```
/// use intel_eth::stats::{Read, accumulate};
/// #[derive(Default)]
/// struct Mine { crc: u64 }
/// const LIST: &[Read<Mine>] = intel_eth::reads![in Mine; crc <- 0x4000, _ <- 0x4004];
/// let mut s = Mine::default();
/// accumulate(&mut s, LIST, |o| (o & 0xF) as u32 + 1);
/// assert_eq!(s.crc, 1);
/// ```
#[macro_export]
macro_rules! reads {
    (in $S:ty; $($f:tt <- $o:expr),* $(,)?) => {
        &[$($crate::reads!(@in $S; $f $o)),*]
    };
    (@in $S:ty; _ $o:expr) => {
        $crate::stats::Read::<$S> { offset: $o, into: None }
    };
    (@in $S:ty; $f:ident $o:expr) => {
        $crate::stats::Read::<$S> { offset: $o, into: Some(|s: &mut $S| &mut s.$f) }
    };
    ($($f:tt <- $o:expr),* $(,)?) => {
        &[$($crate::reads!(@one $f $o)),*]
    };
    (@one _ $o:expr) => {
        $crate::stats::Read { offset: $o, into: None }
    };
    (@one $f:ident $o:expr) => {
        $crate::stats::Read { offset: $o, into: Some(|s: &mut $crate::stats::HwStats| &mut s.$f) }
    };
}

/// The `rtnl_link_stats64` fields Linux's `*_update_stats()` derive from
/// the hardware counters.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Default)]
#[allow(missing_docs)]
pub struct NetStats {
    pub multicast: u64,
    pub collisions: u64,
    pub rx_errors: u64,
    pub rx_length_errors: u64,
    pub rx_crc_errors: u64,
    pub rx_frame_errors: u64,
    pub rx_missed_errors: u64,
    pub rx_fifo_errors: u64,
    pub tx_errors: u64,
    pub tx_aborted_errors: u64,
    pub tx_window_errors: u64,
    pub tx_carrier_errors: u64,
}

impl HwStats {
    /// The register half of an update: each read in `list`, in order,
    /// added to its counter. `read(offset)` reads a register, so the
    /// arithmetic is testable without a device.
    pub fn accumulate(&mut self, list: &[Read], read: impl FnMut(usize) -> u32) {
        accumulate(self, list, read);
    }

    /// The derived interface counters (linux: `igc_update_stats()`,
    /// `igb_update_stats()`: "RLEC on some newer hardware can be incorrect
    /// so build our own version based on RUC and ROC").
    #[must_use]
    pub const fn net(&self) -> NetStats {
        NetStats {
            multicast: self.mprc,
            collisions: self.colc,
            rx_errors: self.rxerrc
                + self.crcerrs
                + self.algnerrc
                + self.ruc
                + self.roc
                + self.cexterr,
            rx_length_errors: self.ruc + self.roc,
            rx_crc_errors: self.crcerrs,
            rx_frame_errors: self.algnerrc,
            rx_missed_errors: self.mpc,
            rx_fifo_errors: self.rqdpc + self.mpc,
            tx_errors: self.ecol + self.latecol,
            tx_aborted_errors: self.ecol,
            tx_window_errors: self.latecol,
            tx_carrier_errors: self.tncrs,
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn accumulate_follows_the_table() {
        const LIST: &[Read] = crate::reads![gprc <- GPRC, colc <- COLC, _ <- GORCH, colc <- MPC];
        let mut seen = std::vec::Vec::new();
        let mut s = HwStats::default();
        s.accumulate(LIST, |o| {
            seen.push(o);
            (o & 0xff) as u32
        });
        assert_eq!(seen, [GPRC, COLC, GORCH, MPC]);
        assert_eq!((s.gprc, s.colc), (0x74, 0x28 + 0x10));
        s.rqdpc = 1;
        s.mpc = 2;
        assert_eq!(s.net().rx_fifo_errors, 3);
    }

    #[test]
    fn lists_stay_in_the_block() {
        for &o in BASE.iter().chain(EXTRA_82575) {
            assert!(RANGE.contains(&o) && o % 4 == 0, "{o:#x}");
        }
        assert_eq!(BASE.len() + EXTRA_82575.len(), 72);
    }
}
