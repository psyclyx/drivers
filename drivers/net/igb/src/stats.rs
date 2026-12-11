//! Hardware statistics: which clear-on-read counters igb reads and the
//! order Linux reads them in (linux: `igb_main.c` `igb_update_stats()`).
//! The 64-bit totals and the derived interface counters are
//! [`intel_eth::stats`]'s ([`HwStats`], [`NetStats`]);
//! [`Controller::update_stats`](crate::ctrl::Controller::update_stats)
//! reads these lists into them, choosing [`COPPER`]/[`TNCRS`] and
//! [`BMC2OS`] from `CTRL_EXT` and `MANC` as Linux does.

pub use intel_eth::stats::{HwStats, NetStats, Read};

use crate::regs::stats as r;

/// The unconditional head of `igb_update_stats()`, up to `ALGNERRC`, in
/// Linux's read order (which matters: the octet counters clear on reading
/// the high half, and Linux adds only the low half of `GORC`/`GOTC` and
/// the high half of `TOR`/`TOT`).
pub const UPDATE: &[Read] = intel_eth::reads![
    crcerrs <- r::CRCERRS,
    gprc <- r::GPRC,
    gorc <- r::GORCL,
    _ <- r::GORCH,
    bprc <- r::BPRC,
    mprc <- r::MPRC,
    roc <- r::ROC,
    prc64 <- r::PRC64,
    prc127 <- r::PRC127,
    prc255 <- r::PRC255,
    prc511 <- r::PRC511,
    prc1023 <- r::PRC1023,
    prc1522 <- r::PRC1522,
    symerrs <- r::SYMERRS,
    sec <- r::SEC,
    mpc <- r::MPC,
    scc <- r::SCC,
    ecol <- r::ECOL,
    mcc <- r::MCC,
    latecol <- r::LATECOL,
    dc <- r::DC,
    rlec <- r::RLEC,
    xonrxc <- r::XONRXC,
    xontxc <- r::XONTXC,
    xoffrxc <- r::XOFFRXC,
    xofftxc <- r::XOFFTXC,
    fcruc <- r::FCRUC,
    gptc <- r::GPTC,
    gotc <- r::GOTCL,
    _ <- r::GOTCH,
    rnbc <- r::RNBC,
    ruc <- r::RUC,
    rfc <- r::RFC,
    rjc <- r::RJC,
    tor <- r::TORH,
    tot <- r::TOTH,
    tpr <- r::TPR,
    ptc64 <- r::PTC64,
    ptc127 <- r::PTC127,
    ptc255 <- r::PTC255,
    ptc511 <- r::PTC511,
    ptc1023 <- r::PTC1023,
    ptc1522 <- r::PTC1522,
    mptc <- r::MPTC,
    bptc <- r::BPTC,
    tpt <- r::TPT,
    colc <- r::COLC,
    algnerrc <- r::ALGNERRC,
];

/// "read internal phy specific stats": only when `CTRL_EXT.LINK_MODE` is
/// the internal PHY.
pub const COPPER: &[Read] = intel_eth::reads![rxerrc <- r::RXERRC];

/// After [`COPPER`], except on I210/I211 ("this stat has invalid values").
pub const TNCRS: &[Read] = intel_eth::reads![tncrs <- r::TNCRS];

/// The unconditional tail: segmentation, interrupt-cause and management
/// counters.
pub const TAIL: &[Read] = intel_eth::reads![
    tsctc <- r::TSCTC,
    tsctfc <- r::TSCTFC,
    iac <- r::IAC,
    icrxoc <- r::ICRXOC,
    icrxptc <- r::ICRXPTC,
    icrxatc <- r::ICRXATC,
    ictxptc <- r::ICTXPTC,
    ictxatc <- r::ICTXATC,
    ictxqec <- r::ICTXQEC,
    ictxqmtc <- r::ICTXQMTC,
    icrxdmtc <- r::ICRXDMTC,
    mgptc <- r::MGTPTC,
    mgprc <- r::MGTPRC,
    mgpdc <- r::MGTPDC,
];

/// "OS2BMC Stats": only when `MANC.EN_BMC2OS` is set.
pub const BMC2OS: &[Read] = intel_eth::reads![
    o2bgptc <- r::O2BGPTC,
    o2bspc <- r::O2BSPC,
    b2ospc <- r::B2OSPC,
    b2ogprc <- r::B2OGPRC,
];

#[cfg(test)]
mod tests {
    use super::*;
    use std::vec::Vec;

    #[test]
    fn accumulates_in_linux_order() {
        let mut seen = Vec::new();
        let mut s = HwStats::default();
        for list in [UPDATE, COPPER, TNCRS, TAIL, BMC2OS] {
            s.accumulate(list, |o| {
                seen.push(o);
                1
            });
        }
        // Each octet pair: low half, then the high half that clears it.
        let pos = |o| seen.iter().position(|&x| x == o).unwrap();
        assert_eq!(pos(r::GORCH), pos(r::GORCL) + 1);
        assert_eq!(pos(r::GOTCH), pos(r::GOTCL) + 1);
        // Linux's first and last reads.
        assert_eq!(seen.first(), Some(&r::CRCERRS));
        assert_eq!(seen.last(), Some(&r::B2OGPRC));
        // Every register is read once; every read but the two high halves
        // lands in a counter.
        let mut sorted = seen.clone();
        sorted.sort_unstable();
        sorted.dedup();
        assert_eq!(sorted.len(), seen.len());
        assert_eq!((s.gorc, s.gotc, s.tor, s.tot), (1, 1, 1, 1));
        assert_eq!((s.rxerrc, s.tncrs, s.b2ogprc), (1, 1, 1));
        assert_eq!(seen.len(), 68);
    }

    #[test]
    fn the_block_counters_stay_in_the_block() {
        for list in [UPDATE, COPPER, TNCRS, TAIL] {
            for read in list {
                assert!(r::RANGE.contains(&read.offset), "{read:?}");
            }
        }
    }
}
