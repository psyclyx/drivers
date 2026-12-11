//! Hardware statistics: which clear-on-read counters the I225 has and the
//! order Linux reads them in (linux: `igc_main.c` `igc_update_stats()`).
//! The 64-bit totals and the derived interface counters are
//! [`intel_eth::stats`]'s ([`HwStats`], [`NetStats`]);
//! [`Controller::update_stats`](crate::ctrl::Controller::update_stats)
//! reads [`UPDATE`] into them.

pub use intel_eth::stats::{HwStats, NetStats, Read};

use crate::regs::stats as r;

/// The register half of `igc_update_stats()`, in Linux's read order
/// (which matters: the octet counters clear on reading the high half, and
/// Linux adds only the low half of `GORC`/`GOTC` and the high half of
/// `TOR`/`TOT`; `RERC` adds into `colc`).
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
    tlpic <- r::TLPIC,
    rlpic <- r::RLPIC,
    hgptc <- r::HGPTC,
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
    colc <- r::RERC,
    algnerrc <- r::ALGNERRC,
    tsctc <- r::TSCTC,
    iac <- r::IAC,
    mgptc <- r::MGTPTC,
    mgprc <- r::MGTPRC,
    mgpdc <- r::MGTPDC,
];

#[cfg(test)]
mod tests {
    use super::*;
    use std::vec::Vec;

    #[test]
    fn accumulates_in_linux_order() {
        let mut seen = Vec::new();
        let mut s = HwStats::default();
        s.accumulate(UPDATE, |o| {
            seen.push(o);
            match o {
                r::GPRC => 5,
                r::GORCL => 1000,
                r::GORCH => 7,
                r::TORL => 9,
                r::TORH | r::RERC => 2,
                r::COLC => 1,
                r::RUC => 3,
                r::ROC => 4,
                r::MPC => 6,
                _ => 0,
            }
        });
        assert_eq!(seen[2..4], [r::GORCL, r::GORCH]);
        assert_eq!(seen.len(), 55);
        assert_eq!((s.gprc, s.gorc, s.tor, s.colc), (5, 1000, 2, 3));
        s.rqdpc = 10;
        let n = s.net();
        assert_eq!(
            (n.rx_length_errors, n.rx_errors, n.rx_fifo_errors),
            (7, 7, 16)
        );
        s.accumulate(UPDATE, |o| u32::from(o == r::GPRC));
        assert_eq!(s.gprc, 6);
    }
}
