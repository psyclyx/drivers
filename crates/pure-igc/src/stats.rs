//! Hardware statistics: the clear-on-read counters accumulated into 64-bit
//! totals, and the interface counters Linux derives from them (Linux
//! `igc_main.c` `igc_update_stats()`; `igc_hw.h` `struct igc_hw_stats`).
//!
//! [`HwStats::accumulate`] takes the register reader as a closure so the
//! arithmetic is testable without a device; [`Controller::update_stats`](crate::ctrl::Controller::update_stats)
//! hands it the BAR.

use crate::regs::stats as r;

/// `struct igc_hw_stats`, the fields `igc_update_stats()` maintains.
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
    /// Never read by igc (`rxerrc`, `cexterr`, `tncrs` stay zero in Linux
    /// too, though the derived counters name them).
    pub rxerrc: u64,
    /// See `rxerrc`.
    pub cexterr: u64,
    /// See `rxerrc`.
    pub tncrs: u64,
}

/// The `rtnl_link_stats64` fields `igc_update_stats()` derives from the
/// hardware counters.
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
    /// The register half of `igc_update_stats()`, in Linux's read order
    /// (which matters: the octet counters clear on reading the high half,
    /// and Linux adds only the low half of `GORC`/`GOTC` and the high half
    /// of `TOR`/`TOT`). `read(offset)` reads a register.
    pub fn accumulate(&mut self, mut read: impl FnMut(usize) -> u32) {
        let mut rd = |o| u64::from(read(o));
        self.crcerrs += rd(r::CRCERRS);
        self.gprc += rd(r::GPRC);
        self.gorc += rd(r::GORCL);
        let _ = rd(r::GORCH); // clear GORCL
        self.bprc += rd(r::BPRC);
        self.mprc += rd(r::MPRC);
        self.roc += rd(r::ROC);
        self.prc64 += rd(r::PRC64);
        self.prc127 += rd(r::PRC127);
        self.prc255 += rd(r::PRC255);
        self.prc511 += rd(r::PRC511);
        self.prc1023 += rd(r::PRC1023);
        self.prc1522 += rd(r::PRC1522);
        self.tlpic += rd(r::TLPIC);
        self.rlpic += rd(r::RLPIC);
        self.hgptc += rd(r::HGPTC);
        self.mpc += rd(r::MPC);
        self.scc += rd(r::SCC);
        self.ecol += rd(r::ECOL);
        self.mcc += rd(r::MCC);
        self.latecol += rd(r::LATECOL);
        self.dc += rd(r::DC);
        self.rlec += rd(r::RLEC);
        self.xonrxc += rd(r::XONRXC);
        self.xontxc += rd(r::XONTXC);
        self.xoffrxc += rd(r::XOFFRXC);
        self.xofftxc += rd(r::XOFFTXC);
        self.fcruc += rd(r::FCRUC);
        self.gptc += rd(r::GPTC);
        self.gotc += rd(r::GOTCL);
        let _ = rd(r::GOTCH); // clear GOTCL
        self.rnbc += rd(r::RNBC);
        self.ruc += rd(r::RUC);
        self.rfc += rd(r::RFC);
        self.rjc += rd(r::RJC);
        self.tor += rd(r::TORH);
        self.tot += rd(r::TOTH);
        self.tpr += rd(r::TPR);
        self.ptc64 += rd(r::PTC64);
        self.ptc127 += rd(r::PTC127);
        self.ptc255 += rd(r::PTC255);
        self.ptc511 += rd(r::PTC511);
        self.ptc1023 += rd(r::PTC1023);
        self.ptc1522 += rd(r::PTC1522);
        self.mptc += rd(r::MPTC);
        self.bptc += rd(r::BPTC);
        self.tpt += rd(r::TPT);
        self.colc += rd(r::COLC);
        self.colc += rd(r::RERC);
        self.algnerrc += rd(r::ALGNERRC);
        self.tsctc += rd(r::TSCTC);
        self.iac += rd(r::IAC);
        self.mgptc += rd(r::MGTPTC);
        self.mgprc += rd(r::MGTPRC);
        self.mgpdc += rd(r::MGTPDC);
    }

    /// The derived interface counters ("RLEC on some newer hardware can be
    /// incorrect so build our own version based on RUC and ROC").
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
    use std::vec::Vec;

    #[test]
    fn accumulates_in_linux_order() {
        let mut seen = Vec::new();
        let mut s = HwStats::default();
        s.accumulate(|o| {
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
        s.accumulate(|o| u32::from(o == r::GPRC));
        assert_eq!(s.gprc, 6);
    }
}
