//! Hardware statistics: the per-family read plan of Linux
//! `e1000e_update_stats()` / `e1000e_update_phy_stats()` and the
//! `e1000_clear_hw_cntrs_*()` lists, as tables over the shared
//! [`intel_eth::stats`] machinery ([`HwStats`], [`Read`], `reads!`).
//!
//! An update is three tables read in Linux's order (the octet counters
//! clear on reading the high half, and Linux adds only the low half):
//!
//! | Part | When | Source |
//! |------|------|--------|
//! | [`HEAD`] | always | MAC registers |
//! | the plan's [`Collisions`] | half duplex only | MAC registers ([`HALF_DUPLEX`], [`HALF_DUPLEX_NO_TNCRS`] on 82574/82583), or the PHY's statistics page [`PHY`] under the PHY semaphore on PCH (`FLAG2_HAS_PHY_STATS`: 82577 and later) |
//! | [`TAIL`] | always | MAC registers |
//!
//! and, on PCH-LPT and later, the packet buffer ECC counts in `PBECCSTS`
//! ([`Plan::ecc`]). Each family's [`Plan`] is a row selected by
//! [`chip::Stats`](crate::chip::Stats); [`Controller::update_stats`](crate::ctrl::Controller::update_stats)
//! runs it.
//!
//! `COLC` is Linux's "collision delta" (also used for adaptive IFS): the
//! watchdog takes the difference of the totals across an update
//! (`colc - colc_old`), and so does [`Deltas::between`].

pub use intel_eth::stats::{HwStats, NetStats, Read};

use crate::regs::stats as r;

/// The unconditional head of `e1000e_update_stats()`, up to `MPC`.
pub const HEAD: &[Read] = intel_eth::reads![
    crcerrs <- r::CRCERRS,
    gprc <- r::GPRC,
    gorc <- r::GORCL,
    _ <- r::GORCH,
    bprc <- r::BPRC,
    mprc <- r::MPRC,
    roc <- r::ROC,
    mpc <- r::MPC,
];

/// "Half-duplex statistics" from the MAC: the collision counters, `COLC`
/// last but one, then `TNCRS`.
pub const HALF_DUPLEX: &[Read] = intel_eth::reads![
    scc <- r::SCC,
    ecol <- r::ECOL,
    mcc <- r::MCC,
    latecol <- r::LATECOL,
    dc <- r::DC,
    colc <- r::COLC,
    tncrs <- r::TNCRS,
];

/// [`HALF_DUPLEX`] without `TNCRS`, which Linux does not read on the
/// 82574 and 82583.
pub const HALF_DUPLEX_NO_TNCRS: &[Read] = intel_eth::reads![
    scc <- r::SCC,
    ecol <- r::ECOL,
    mcc <- r::MCC,
    latecol <- r::LATECOL,
    dc <- r::DC,
    colc <- r::COLC,
];

/// The PHY statistics page (`HV_STATS_PAGE`, `ich8lan.h`).
pub const HV_STATS_PAGE: u16 = 778;

/// `e1000e_update_phy_stats()`: the PHY's collision counters on
/// [`HV_STATS_PAGE`], where `offset` is the register number in that page.
/// Each counter is an upper/lower pair: the upper read clears it and is
/// discarded, the lower half is added (`HV_SCC_UPPER`..`HV_TNCRS_LOWER`).
pub const PHY: &[Read] = intel_eth::reads![
    _ <- 16, scc <- 17,
    _ <- 18, ecol <- 19,
    _ <- 20, mcc <- 21,
    _ <- 23, latecol <- 24,
    _ <- 25, colc <- 26,
    _ <- 27, dc <- 28,
    _ <- 29, tncrs <- 30,
];

/// The unconditional tail: flow control, transmit, error, segmentation
/// and management counters ("Management Stats" after Linux's derived
/// interface counters, which read no register).
pub const TAIL: &[Read] = intel_eth::reads![
    xonrxc <- r::XONRXC,
    xontxc <- r::XONTXC,
    xoffrxc <- r::XOFFRXC,
    xofftxc <- r::XOFFTXC,
    gptc <- r::GPTC,
    gotc <- r::GOTCL,
    _ <- r::GOTCH,
    rnbc <- r::RNBC,
    ruc <- r::RUC,
    mptc <- r::MPTC,
    bptc <- r::BPTC,
    tpt <- r::TPT,
    algnerrc <- r::ALGNERRC,
    rxerrc <- r::RXERRC,
    cexterr <- r::CEXTERR,
    tsctc <- r::TSCTC,
    tsctfc <- r::TSCTFC,
    mgptc <- r::MGTPTC,
    mgprc <- r::MGTPRC,
    mgpdc <- r::MGTPDC,
];

/// Where the half-duplex collision counters come from.
#[derive(Debug, Clone, Copy)]
pub enum Collisions {
    /// MAC registers, read like the rest.
    Mac(&'static [Read]),
    /// The PHY statistics page under the PHY semaphore
    /// (`FLAG2_HAS_PHY_STATS`); `offset`s are registers of
    /// [`HV_STATS_PAGE`].
    Phy(&'static [Read]),
}

/// One family's statistics registers: what `clear_hw_cntrs` reads after
/// the base list, and how `update_stats` reads the collision counters.
#[derive(Debug, Clone, Copy)]
pub struct Plan {
    /// The family's additions to `e1000e_clear_hw_cntrs_base()`.
    pub clear_extra: &'static [usize],
    /// The half-duplex collision counters.
    pub collisions: Collisions,
    /// Accumulate `PBECCSTS`'s correctable/uncorrectable ECC error counts
    /// (`mac.type >= e1000_pch_lpt`).
    pub ecc: bool,
}

impl Plan {
    /// 82571/82572/82573 (`e1000_clear_hw_cntrs_82571()`) and the
    /// 80003ES2LAN (`e1000_clear_hw_cntrs_80003es2lan()`, the same list).
    pub const I82571: Self = Self {
        clear_extra: r::EXTRA_82571,
        collisions: Collisions::Mac(HALF_DUPLEX),
        ecc: false,
    };
    /// 82574/82583: no `TNCRS` in the update.
    pub const I82574: Self = Self {
        collisions: Collisions::Mac(HALF_DUPLEX_NO_TNCRS),
        ..Self::I82571
    };
    /// ICH8/ICH9/ICH10 (`e1000_clear_hw_cntrs_ich8lan()`).
    pub const ICH: Self = Self {
        clear_extra: r::EXTRA_ICH8LAN,
        collisions: Collisions::Mac(HALF_DUPLEX),
        ecc: false,
    };
    /// PCH and PCH2 (82577/82578/82579): the PHY statistics page.
    pub const PCH: Self = Self {
        collisions: Collisions::Phy(PHY),
        ..Self::ICH
    };
    /// PCH-LPT and later: [`PCH`](Self::PCH) plus the ECC counts.
    pub const PCH_LPT: Self = Self {
        ecc: true,
        ..Self::PCH
    };
}

/// `E1000_PBECCSTS_CORR_ERR_CNT_MASK`.
pub const PBECCSTS_CORR_ERR_CNT_MASK: u32 = 0x0000_00FF;
/// `E1000_PBECCSTS_UNCORR_ERR_CNT_MASK`.
pub const PBECCSTS_UNCORR_ERR_CNT_MASK: u32 = 0x0000_FF00;

/// Packet buffer ECC errors (`adapter->corr_errors`/`uncorr_errors`).
#[derive(Debug, Clone, Copy, PartialEq, Eq, Default)]
pub struct EccErrors {
    /// Correctable.
    pub corrected: u64,
    /// Uncorrectable.
    pub uncorrected: u64,
}

impl EccErrors {
    /// Add one `PBECCSTS` reading.
    #[must_use]
    pub const fn add(self, pbeccsts: u32) -> Self {
        Self {
            corrected: self.corrected + (pbeccsts & PBECCSTS_CORR_ERR_CNT_MASK) as u64,
            uncorrected: self.uncorrected + ((pbeccsts & PBECCSTS_UNCORR_ERR_CNT_MASK) >> 8) as u64,
        }
    }
}

/// What one update added, as the watchdog uses it (`e1000_watchdog_task()`
/// after `e1000e_update_stats()`): the adaptive IFS inputs
/// ([`Controller::update_adaptive`](crate::ctrl::Controller::update_adaptive))
/// and the octet deltas of the simple ITR mode
/// ([`Controller::update_simple_itr`](crate::ctrl::Controller::update_simple_itr)),
/// truncated to Linux's `u32`s.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Default)]
pub struct Deltas {
    /// `mac->collision_delta`.
    pub collisions: u32,
    /// `mac->tx_packet_delta`.
    pub tx_packets: u32,
    /// `adapter->gorc`.
    pub gorc: u32,
    /// `adapter->gotc`.
    pub gotc: u32,
}

impl Deltas {
    /// The differences of the totals from `old` to `new`.
    #[must_use]
    #[allow(clippy::cast_possible_truncation)] // linux: u32 deltas
    pub const fn between(old: &HwStats, new: &HwStats) -> Self {
        Self {
            collisions: new.colc.wrapping_sub(old.colc) as u32,
            tx_packets: new.tpt.wrapping_sub(old.tpt) as u32,
            gorc: new.gorc.wrapping_sub(old.gorc) as u32,
            gotc: new.gotc.wrapping_sub(old.gotc) as u32,
        }
    }
}

/// The most registers a [`Collisions::Phy`] list may name.
pub const PHY_MAX: usize = 16;
const _: () = assert!(PHY.len() <= PHY_MAX);

/// Add the PHY page's values to `stats`: `values[i]` is the result of
/// reading `list[i]` (`None` if the read failed, which Linux skips).
pub fn add_phy(stats: &mut HwStats, list: &[Read], values: &[Option<u16>]) {
    for (r, v) in list.iter().zip(values) {
        if let (Some(f), Some(v)) = (r.into, v) {
            let c = f(stats);
            *c = c.wrapping_add(u64::from(*v));
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::chip::{CHIPS, Stats};
    use crate::quirks::MacType;
    use std::vec::Vec;

    fn order(lists: &[&[Read]]) -> Vec<usize> {
        let mut seen = Vec::new();
        let mut s = HwStats::default();
        for l in lists {
            s.accumulate(l, |o| {
                seen.push(o);
                1
            });
        }
        seen
    }

    #[test]
    fn mac_update_follows_linux_order() {
        let seen = order(&[HEAD, HALF_DUPLEX, TAIL]);
        let pos = |o| seen.iter().position(|&x| x == o).unwrap();
        assert_eq!(pos(r::GORCH), pos(r::GORCL) + 1);
        assert_eq!(pos(r::GOTCH), pos(r::GOTCL) + 1);
        assert_eq!(pos(r::TNCRS), pos(r::COLC) + 1);
        assert_eq!(seen.first(), Some(&r::CRCERRS));
        assert_eq!(seen.last(), Some(&r::MGTPDC));
        let mut sorted = seen.clone();
        sorted.sort_unstable();
        sorted.dedup();
        assert_eq!(sorted.len(), seen.len(), "each register read once");
        assert_eq!(seen.len(), 8 + 7 + 20);
        // Everything is in the clear-on-read block, and is cleared at init
        // by some family's list.
        for o in seen {
            assert!((r::CRCERRS..=r::ICRXOC).contains(&o), "{o:#x}");
            assert!(
                r::BASE.contains(&o)
                    || (r::EXTRA_82571.contains(&o) && r::EXTRA_ICH8LAN.contains(&o)),
                "{o:#x}"
            );
        }
    }

    #[test]
    fn half_duplex_lists_differ_only_by_tncrs() {
        let (a, b) = (order(&[HALF_DUPLEX]), order(&[HALF_DUPLEX_NO_TNCRS]));
        assert_eq!(&a[..a.len() - 1], &b[..]);
        assert_eq!(a.last(), Some(&r::TNCRS));
    }

    #[test]
    fn phy_page_is_upper_lower_pairs_of_the_mac_counters() {
        assert_eq!(PHY.len(), 14);
        for pair in PHY.chunks(2) {
            assert!(pair[0].into.is_none() && pair[1].into.is_some());
            assert_eq!(pair[1].offset, pair[0].offset + 1);
        }
        // The lower halves add to the same counters as the MAC list.
        let mut phy = HwStats::default();
        add_phy(&mut phy, PHY, &[Some(1); 14]);
        let mut mac = HwStats::default();
        mac.accumulate(HALF_DUPLEX, |_| 1);
        assert_eq!(phy, mac);
    }

    #[test]
    fn a_failed_phy_read_adds_nothing() {
        let mut s = HwStats::default();
        let mut values = [Some(5u16); 14];
        values[9] = None; // HV_COLC_LOWER
        add_phy(&mut s, PHY, &values);
        assert_eq!((s.scc, s.colc, s.dc, s.tncrs), (5, 0, 5, 5));
    }

    #[test]
    fn plans_follow_linux_per_family() {
        for c in CHIPS {
            let p = c.stats.plan();
            let pch = c.mac as u8 >= MacType::Pchlan as u8;
            let lpt = c.mac as u8 >= MacType::PchLpt as u8;
            assert_eq!(
                matches!(p.collisions, Collisions::Phy(_)),
                pch,
                "{:?}",
                c.mac
            );
            assert_eq!(p.ecc, lpt, "{:?}", c.mac);
            let tncrs = match p.collisions {
                Collisions::Mac(l) => l.iter().any(|r| r.into.is_some() && r.offset == r::TNCRS),
                Collisions::Phy(l) => l.iter().any(|r| r.into.is_some() && r.offset == 30),
            };
            assert_eq!(
                tncrs,
                !matches!(c.mac, MacType::I82574 | MacType::I82583),
                "{:?}",
                c.mac
            );
        }
        assert_eq!(Stats::I82571.plan().clear_extra, r::EXTRA_82571);
        assert_eq!(Stats::Ich8lan.plan().clear_extra, r::EXTRA_ICH8LAN);
    }

    #[test]
    fn ecc_counts_split_the_register() {
        let e = EccErrors::default().add(0x0001_0302).add(0x0000_0101);
        assert_eq!((e.corrected, e.uncorrected), (3, 4));
    }

    #[test]
    fn deltas_are_differences_of_the_totals() {
        let old = HwStats {
            colc: 10,
            tpt: u64::from(u32::MAX) + 5,
            ..HwStats::default()
        };
        let new = HwStats {
            colc: 13,
            tpt: u64::from(u32::MAX) + 9,
            gorc: 100,
            gotc: 7,
            ..old
        };
        let d = Deltas::between(&old, &new);
        assert_eq!(
            d,
            Deltas {
                collisions: 3,
                tx_packets: 4,
                gorc: 100,
                gotc: 7
            }
        );
    }

    proptest::proptest! {
        /// The PHY page against a model: each counter is the sum of its
        /// successfully read lower halves; upper halves are never added.
        #[test]
        fn add_phy_adds_the_lower_halves(
            values in proptest::collection::vec(proptest::option::of(proptest::prelude::any::<u16>()), 14),
            rounds in 1usize..4,
        ) {
            let mut s = HwStats::default();
            for _ in 0..rounds {
                add_phy(&mut s, PHY, &values);
            }
            let lower = |i: usize| rounds as u64 * values[i].map_or(0, u64::from);
            proptest::prop_assert_eq!(
                (s.scc, s.ecol, s.mcc, s.latecol, s.colc, s.dc, s.tncrs),
                (lower(1), lower(3), lower(5), lower(7), lower(9), lower(11), lower(13))
            );
            let mut rest = s;
            (rest.scc, rest.ecol, rest.mcc, rest.latecol, rest.colc, rest.dc, rest.tncrs) =
                (0, 0, 0, 0, 0, 0, 0);
            proptest::prop_assert_eq!(rest, HwStats::default());
        }

        /// Deltas are the 32-bit truncation of the 64-bit differences.
        #[test]
        fn deltas_truncate_the_differences(old: [u64; 4], add: [u64; 4]) {
            let o = HwStats { colc: old[0], tpt: old[1], gorc: old[2], gotc: old[3], ..HwStats::default() };
            let n = HwStats {
                colc: old[0].wrapping_add(add[0]),
                tpt: old[1].wrapping_add(add[1]),
                gorc: old[2].wrapping_add(add[2]),
                gotc: old[3].wrapping_add(add[3]),
                ..o
            };
            let d = Deltas::between(&o, &n);
            proptest::prop_assert_eq!(
                [d.collisions, d.tx_packets, d.gorc, d.gotc],
                add.map(|a| a as u32)
            );
        }

        /// ECC counts against a model of the two byte fields.
        #[test]
        fn ecc_adds_the_two_byte_fields(reads in proptest::collection::vec(proptest::prelude::any::<u32>(), 0..8)) {
            let e = reads.iter().fold(EccErrors::default(), |e, &v| e.add(v));
            let c: u64 = reads.iter().map(|v| u64::from(v & 0xFF)).sum();
            let u: u64 = reads.iter().map(|v| u64::from((v >> 8) & 0xFF)).sum();
            proptest::prop_assert_eq!((e.corrected, e.uncorrected), (c, u));
        }
    }
}
