//! Hardware statistics: which clear-on-read counters ixgbe reads, in
//! Linux's order, and what the interface counters derive from them
//! (Linux `ixgbe_main.c` `ixgbe_update_stats()`; `ixgbe_common.c`
//! `ixgbe_clear_hw_cntrs_generic()`).
//!
//! The scalar counters are `intel_eth::reads!` tables over [`Stats`]
//! (the `e1000` families' mechanism, generic over the counter struct);
//! the per-queue and per-packet-buffer arrays are loops in
//! [`Controller::update_stats`](crate::ctrl::Controller::update_stats).

use intel_eth::stats::Read;

use crate::regs::stats as r;

/// The accumulated counters (`struct ixgbe_hw_stats`, the members this
/// driver reads).
#[derive(Debug, Clone, Copy, PartialEq, Eq, Default)]
#[allow(missing_docs)]
pub struct Stats {
    pub crcerrs: u64,
    pub illerrc: u64,
    pub errbc: u64,
    pub mspdc: u64,
    /// `MPC` per packet buffer.
    pub mpc: [u64; 8],
    pub mlfc: u64,
    pub mrfc: u64,
    pub rlec: u64,
    pub lxontxc: u64,
    pub lxofftxc: u64,
    pub lxonrxc: u64,
    pub lxoffrxc: u64,
    pub prc64: u64,
    pub prc127: u64,
    pub prc255: u64,
    pub prc511: u64,
    pub prc1023: u64,
    pub prc1522: u64,
    pub gprc: u64,
    pub bprc: u64,
    pub mprc: u64,
    pub gptc: u64,
    pub gorc: u64,
    pub gotc: u64,
    pub ruc: u64,
    pub rfc: u64,
    pub roc: u64,
    pub rjc: u64,
    pub mngprc: u64,
    pub mngpdc: u64,
    pub mngptc: u64,
    pub tor: u64,
    pub tpr: u64,
    pub tpt: u64,
    pub ptc64: u64,
    pub ptc127: u64,
    pub ptc255: u64,
    pub ptc511: u64,
    pub ptc1023: u64,
    pub ptc1522: u64,
    pub mptc: u64,
    pub bptc: u64,
    pub xec: u64,
    /// Per-queue packets received (`QPRC`, 16).
    pub qprc: [u64; 16],
    /// Per-queue packets transmitted (`QPTC`).
    pub qptc: [u64; 16],
    /// Per-queue bytes received (`QBRC_L`).
    pub qbrc: [u64; 16],
    /// Per-queue bytes transmitted (`QBTC_L`).
    pub qbtc: [u64; 16],
    /// Receive drops for lack of descriptors (`QPRDC` summed,
    /// `hw_rx_no_dma_resources`).
    pub rx_no_dma_resources: u64,
}

/// The `rtnl_link_stats64` fields `ixgbe_update_stats()` derives.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Default)]
#[allow(missing_docs)]
pub struct NetStats {
    pub multicast: u64,
    pub rx_errors: u64,
    pub rx_length_errors: u64,
    pub rx_crc_errors: u64,
    pub rx_missed_errors: u64,
}

impl Stats {
    /// "Fill out the OS statistics structure": Rx errors are CRC and
    /// length errors; missed is every packet buffer's `MPC`.
    #[must_use]
    pub fn net(&self) -> NetStats {
        NetStats {
            multicast: self.mprc,
            rx_errors: self.crcerrs + self.rlec,
            rx_length_errors: self.rlec,
            rx_crc_errors: self.crcerrs,
            rx_missed_errors: self.mpc.iter().sum(),
        }
    }
}

/// The 82599+ octet and flow-control block of `ixgbe_update_stats()`:
/// the low halves of the 36-bit octet counters (the high half read to
/// clear), link XON received.
pub const OCTETS: &[Read<Stats>] = intel_eth::reads![in Stats;
    gorc <- r::GORCL,
    _ <- r::GORCH,
    gotc <- r::GOTCL,
    _ <- r::GOTCH,
    tor <- r::TORL,
    _ <- r::TORH,
    lxonrxc <- r::LXONRXCNT,
];

/// `ixgbe_update_stats()` from `BPRC` on.
pub const TAIL: &[Read<Stats>] = intel_eth::reads![in Stats;
    bprc <- r::BPRC,
    mprc <- r::MPRC,
    roc <- r::ROC,
    prc64 <- r::PRC64,
    prc127 <- r::PRC127,
    prc255 <- r::PRC255,
    prc511 <- r::PRC511,
    prc1023 <- r::PRC1023,
    prc1522 <- r::PRC1522,
    rlec <- r::RLEC,
    lxontxc <- r::LXONTXC,
    lxofftxc <- r::LXOFFTXC,
    gptc <- r::GPTC,
    mptc <- r::MPTC,
    ruc <- r::RUC,
    rfc <- r::RFC,
    rjc <- r::RJC,
    tpr <- r::TPR,
    ptc64 <- r::PTC64,
    ptc127 <- r::PTC127,
    ptc255 <- r::PTC255,
    ptc511 <- r::PTC511,
    ptc1023 <- r::PTC1023,
    ptc1522 <- r::PTC1522,
    bptc <- r::BPTC,
];

/// Counters Linux keeps that `ixgbe_update_stats()` reads elsewhere
/// (`ixgbe_update_xoff_received()`, the error block the service task
/// reads): illegal bytes, error bytes, short packet discards, MAC faults,
/// management packets, XSUM errors, link XOFF received, total packets.
pub const EXTRA: &[Read<Stats>] = intel_eth::reads![in Stats;
    illerrc <- r::ILLERRC,
    errbc <- r::ERRBC,
    mspdc <- r::MSPDC,
    mlfc <- r::MLFC,
    mrfc <- r::MRFC,
    mngprc <- r::MNGPRC,
    mngpdc <- r::MNGPDC,
    mngptc <- r::MNGPTC,
    xec <- r::XEC,
    lxoffrxc <- r::LXOFFRXCNT,
    tpt <- r::TPT,
];

#[cfg(test)]
mod tests {
    use super::*;
    use intel_eth::stats::accumulate;
    use std::vec::Vec;

    #[test]
    fn tables_read_each_register_once_and_halves_after_lows() {
        let mut seen = Vec::new();
        let mut s = Stats::default();
        for list in [OCTETS, TAIL, EXTRA] {
            accumulate(&mut s, list, |o| {
                seen.push(o);
                1
            });
        }
        let pos = |o| seen.iter().position(|&x| x == o).unwrap();
        assert_eq!(pos(r::GORCH), pos(r::GORCL) + 1);
        assert_eq!(pos(r::TORH), pos(r::TORL) + 1);
        let mut sorted = seen.clone();
        sorted.sort_unstable();
        sorted.dedup();
        assert_eq!(sorted.len(), seen.len());
        assert_eq!((s.gorc, s.tor, s.bptc, s.xec), (1, 1, 1, 1));
        for o in &seen {
            assert!(r::is_counter(*o), "{o:#x}");
        }
        s.mpc[3] = 2;
        s.crcerrs = 1;
        assert_eq!(s.net().rx_missed_errors, 2);
        assert_eq!(s.net().rx_errors, 2);
    }
}
