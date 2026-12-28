//! Kani bounded proofs for the pure functions.
//!
//! Compiled only under `cargo kani` (`cfg(kani)`). Symbolic widths are
//! bounded before any arithmetic on them.

#![allow(dead_code)]

use crate::regs::{GicdTyper, GicrTyper, IccCtlr, Sgi1r, bank, espi};
use crate::wire::affinity::{cluster_id, cpu_to_affinity, sgi1r, typer_affinity};
use crate::wire::intid::{
    Bank, ESPI_BASE_INTID, Range, Trigger, bit_reg, cfg_reg, dist_has, espi_nr, line_nr, locate,
    nr_ppis, rdist_has,
};
use crate::wire::prio::{Priorities, ap_regs, group0_probe, ns_to_prio, pribits, prio_to_ns};

/// Every INTID below 2^24 is classified as at most one range, the ranges
/// agree with Linux's boundaries, and `locate` puts each SGI/PPI/SPI/EPPI
/// in the normal bank below 1084 and each ESPI in the extended bank
/// below 1024.
#[kani::proof]
fn ranges_and_locate() {
    let intid: u32 = kani::any();
    kani::assume(intid < (1 << 24));
    match (Range::of(intid), locate(intid)) {
        (Some(Range::Sgi | Range::Ppi | Range::Spi), Some((Bank::Normal, i))) => {
            assert!(intid < 1020 && i == intid);
        }
        (Some(Range::Eppi), Some((Bank::Normal, i))) => {
            assert!((1056..1120).contains(&intid) && (32..96).contains(&i));
        }
        (Some(Range::Espi), Some((Bank::Extended, i))) => {
            assert!((4096..5120).contains(&intid) && i < 1024);
        }
        (Some(Range::Lpi), None) => assert!(intid >= 8192),
        (None, None) => {
            assert!(
                (1020..1056).contains(&intid)
                    || (1120..4096).contains(&intid)
                    || (5120..8192).contains(&intid)
            );
        }
        _ => panic!("range and locate disagree"),
    }
}

/// The bit and two-bit positions name exactly the index's slot: one bit,
/// the right word, and `Trigger::apply` changes that bit only.
#[kani::proof]
fn bank_positions() {
    let index: u32 = kani::any();
    kani::assume(index < 1120);
    let (off, mask) = bit_reg(bank::ISENABLER, index);
    assert!(mask.is_power_of_two());
    assert_eq!(
        (off - bank::ISENABLER) as u32 * 8 + mask.trailing_zeros(),
        index
    );
    let (coff, cmask) = cfg_reg(bank::ICFGR, index);
    assert!(cmask.is_power_of_two() && cmask.trailing_zeros() % 2 == 1);
    assert_eq!(
        (coff - bank::ICFGR) as u32 * 4 + cmask.trailing_zeros() / 2,
        index
    );
    let old: u32 = kani::any();
    let edge: bool = kani::any();
    let t = if edge { Trigger::Edge } else { Trigger::Level };
    let new = t.apply(old, cmask);
    assert_eq!(new & !cmask, old & !cmask);
    assert_eq!(Trigger::read(new, cmask), t);
    assert_eq!(Bank::Extended.offset(bank::ICFGR), espi::ICFGR);
}

/// `GICD_TYPER` decoding: SPI lines are a multiple of 32 capped at 1020,
/// ESPIs are a multiple of 32 up to 1024 and zero without `ESPI`, and
/// `dist_has` accepts exactly the implemented SPIs and ESPIs.
#[kani::proof]
fn typer_decoding() {
    let t = GicdTyper(kani::any());
    let lines = line_nr(t);
    assert!(lines >= 32 && lines <= 1020);
    assert!(lines == 1020 || lines % 32 == 0);
    let e = espi_nr(t);
    assert!(e <= 1024 && e % 32 == 0);
    assert!(t.is_set(GicdTyper::ESPI) || e == 0);
    let intid: u32 = kani::any();
    kani::assume(intid < 8192);
    let has = dist_has(t, intid);
    let want =
        (32..lines).contains(&intid) || (ESPI_BASE_INTID..ESPI_BASE_INTID + e).contains(&intid);
    assert_eq!(has, want);
}

/// `GICR_TYPER_NR_PPIS` is 16, 48 or 80, and a redistributor holds every
/// SGI/PPI and exactly its EPPIs.
#[kani::proof]
fn rdist_ppis() {
    let t = GicrTyper(kani::any());
    let n = nr_ppis(t);
    assert!(n == 16 || n == 48 || n == 80);
    let intid: u32 = kani::any();
    kani::assume(intid < 8192);
    let want = intid < 32 || (1056..1056 + n - 16).contains(&intid);
    assert_eq!(rdist_has(t, intid), want);
}

/// Affinity encodings: `cpu_to_affinity` keeps the four affinity bytes and
/// drops `MPIDR`'s U/MT bits; `typer_affinity` packs the same bytes; an
/// `ICC_SGI1R` value carries the cluster, the list and the INTID in their
/// fields and nothing else.
#[kani::proof]
fn affinity_and_sgi1r() {
    let mpidr: u64 = kani::any();
    let aff = cpu_to_affinity(mpidr, false);
    assert_eq!(aff, mpidr & 0xff_00ff_ffff);
    let t = typer_affinity(aff);
    assert_eq!(u64::from(t & 0xff_ffff), aff & 0xff_ffff);
    assert_eq!(u64::from(t >> 24), aff >> 32);
    let tlist: u16 = kani::any();
    let intid: u32 = kani::any();
    kani::assume(intid < 16);
    let c = cluster_id(aff);
    let v = sgi1r(c, tlist, intid);
    assert_eq!(v.get(Sgi1r::TARGET_LIST), u64::from(tlist));
    assert_eq!(v.get(Sgi1r::INTID), u64::from(intid));
    assert_eq!(v.get(Sgi1r::AFF1), (c >> 8) & 0xff);
    assert_eq!(v.get(Sgi1r::AFF2), (c >> 16) & 0xff);
    assert_eq!(v.get(Sgi1r::AFF3), (c >> 32) & 0xff);
    assert_eq!(v.get(Sgi1r::RS), (c >> 4) & 0xf);
    assert_eq!(
        v.0 & !(0x00ff_f0ff_0fff_ffff),
        0,
        "reserved bits and IRM clear"
    );
}

/// Priorities: the non-secure view round-trips the values Linux uses,
/// the Group 0 probe is a single bit in the implemented range, the
/// active-priority register count matches the table, and `gic_prio_init`
/// shifts exactly in the "Group 0 ours, security on" case.
#[kani::proof]
fn priorities() {
    let p: u8 = kani::any();
    kani::assume(p & 1 == 0 && p >= 0x80);
    assert_eq!(ns_to_prio(prio_to_ns(p)), p | 0x80);
    let ctlr = IccCtlr(kani::any());
    let bits = pribits(ctlr);
    assert!((1..=8).contains(&bits));
    let probe = group0_probe(bits);
    assert!(probe.is_power_of_two());
    assert_eq!(probe.trailing_zeros(), 8 - bits);
    let n = ap_regs(bits);
    assert!(n <= 4 && (bits < 4 || n >= 1));
    let g: bool = kani::any();
    let ds: bool = kani::any();
    let pr = Priorities::new(g, ds);
    assert_eq!(pr.irq == 0xc0, !(g && !ds));
    assert!(pr.nmi < pr.irq);
}

#[kani::proof]
#[kani::unwind(4)]
fn ppi_owner() {
    use crate::partition::{Cpu, Partition, Partitions};
    let affinity = Cpu::new(kani::any());
    let first = [affinity];
    let second = [Cpu::new(kani::any())];
    let entries = [
        Partition {
            members: &first,
            trigger: crate::Trigger::Level,
            owner: 0u8,
        },
        Partition {
            members: &second,
            trigger: crate::Trigger::Edge,
            owner: 1u8,
        },
    ];
    let intid: u32 = kani::any();
    let table = Partitions::new(intid, &entries);
    let private = (16..=31).contains(&intid) || (1056..=1119).contains(&intid);
    assert_eq!(table.is_ok(), private && first[0] != second[0]);
    if let Ok(table) = table {
        let cpu: u32 = kani::any();
        let target = table.lookup(cpu);
        assert_eq!(
            target.is_some(),
            cpu == affinity.packed() || cpu == second[0].packed()
        );
        if let Some(p) = target {
            assert_eq!(p.owner, u8::from(cpu == second[0].packed()));
        }
    }
}

/// A class write names its interrupt and no other, in both forms.
#[kani::proof]
fn class_values() {
    use crate::classes::{Class, class_bits, set_value};
    let intid: u32 = kani::any();
    kani::assume(intid >= 32 && intid < 1020);
    for class in [Class::Zero, Class::One, Class::Both] {
        let v = set_value(intid, class);
        assert!(v & 0x3fff_ffff == intid && v >> 30 != 0);
        // The physical form says who is kept out, the virtual who is in.
        assert!(class_bits(class) == !(v >> 30) & 0b11);
    }
}
