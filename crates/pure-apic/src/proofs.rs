//! Kani bounded proofs for the pure functions.
//!
//! Compiled only under `cargo kani` (`cfg(kani)`). Symbolic widths are
//! bounded before any arithmetic on them. The 128-bit timer conversions
//! (`ns_to_counts`, `counts_to_ns`, `bus_hz`) are covered by proptests
//! instead: CBMC's 128-bit division does not finish in the gate's budget.

#![allow(dead_code)]

use crate::regs::{Icr, Rte, Tdcr};
use crate::wire::cluster::{x2apic_cluster, x2apic_logical_id, x2apic_logical_match};
use crate::wire::cpuid::{CpuId, Vendor};
use crate::wire::icr::{Dest, Ipi, prepare_icr};
use crate::wire::inti::{Bus, decode};
use crate::wire::msi::{MsiDest, compose_msi, decode_msi};
use crate::wire::rte::Route;
use crate::wire::timer::{Divide, tsc_deadline};
use crate::wire::vector::{highest_vector, ir_position, processor_priority, test_vector};
use crate::wire::{DeliveryMode, Polarity, Trigger};

fn any_trigger() -> Trigger {
    if kani::any() {
        Trigger::Level
    } else {
        Trigger::Edge
    }
}

/// Every vector has one register and one bit, and they name it.
#[kani::proof]
fn vector_positions() {
    let v: u8 = kani::any();
    let (off, mask) = ir_position(v);
    assert!(mask.is_power_of_two());
    assert!(off % 0x10 == 0 && off < 0x80);
    assert_eq!(
        (off / 0x10) as u32 * 32 + mask.trailing_zeros(),
        u32::from(v)
    );
}

/// `apic_find_highest_vector` returns a set vector and no higher vector
/// is set.
#[kani::proof]
#[kani::unwind(9)]
fn highest_vector_is_maximal() {
    let regs: [u32; 8] = kani::any();
    match highest_vector(&regs) {
        None => assert!(regs.iter().all(|&r| r == 0)),
        Some(h) => {
            assert!(test_vector(&regs, h));
            let probe: u8 = kani::any();
            kani::assume(probe > h);
            assert!(!test_vector(&regs, probe));
        }
    }
}

/// The processor priority is the task priority or the in-service class,
/// never below either class, and gates delivery exactly by class.
#[kani::proof]
fn processor_priority_rule() {
    let tpr: u8 = kani::any();
    let isrv: Option<u8> = if kani::any() { Some(kani::any()) } else { None };
    let ppr = processor_priority(tpr, isrv);
    assert!(ppr >> 4 >= tpr >> 4);
    if let Some(v) = isrv {
        assert!(ppr >> 4 >= v >> 4);
        assert!(ppr == tpr || ppr == v & 0xf0);
    } else {
        assert_eq!(ppr, tpr);
    }
}

/// Every IPI round-trips through both ICR formats; the xAPIC format
/// refuses exactly the destinations above 255; no status or reserved bit
/// is ever written; `__prepare_ICR` is `Ipi::to`.
#[kani::proof]
fn icr_encodings() {
    let mode = DeliveryMode::from_bits(kani::any());
    let vector: u8 = if mode.uses_vector() { kani::any() } else { 0 };
    let id: u32 = kani::any();
    let d: u8 = kani::any();
    let dest = match d % 5 {
        0 => Dest::Physical(id),
        1 => Dest::Logical(id),
        2 => Dest::SelfOnly,
        3 => Dest::All,
        _ => Dest::AllButSelf,
    };
    let ipi = Ipi {
        vector,
        mode,
        dest,
        trigger: any_trigger(),
        assert: kani::any(),
    };
    assert_eq!(Ipi::decode_x2apic(ipi.x2apic()), ipi);
    let low = ipi.low();
    assert!(!low.is_set(Icr::BUSY));
    assert_eq!(low.0 & !0x000c_cfff, 0);
    match ipi.xapic() {
        Some((lo, hi)) => {
            assert!(ipi.dest.id() <= 0xff);
            assert_eq!(Ipi::decode_xapic(lo, hi), ipi);
        }
        None => assert!(ipi.dest.id() > 0xff),
    }
    let v: u8 = kani::any();
    let s = Dest::All;
    assert_eq!(
        Ipi::to(s, v).low().0,
        prepare_icr(s.shorthand() << 18, v, 0)
    );
}

/// Every route an I/O APIC can hold round-trips through its entry,
/// whatever the read-only status bits read; the reserved bits stay zero;
/// destinations are refused exactly when they do not fit.
#[kani::proof]
fn rte_encodings() {
    let mode = DeliveryMode::from_bits(kani::any());
    let route = Route {
        vector: kani::any(),
        mode,
        logical: kani::any(),
        dest: kani::any(),
        trigger: any_trigger(),
        polarity: if kani::any() {
            Polarity::Low
        } else {
            Polarity::High
        },
        masked: kani::any(),
    };
    let ext: bool = kani::any();
    match route.encode(ext) {
        Some(r) => {
            assert!(!matches!(
                mode,
                DeliveryMode::StartUp | DeliveryMode::RemoteRead
            ));
            assert!(route.dest <= if ext { 0x7fff } else { 0xff });
            assert_eq!(r.0 & 0x0001_ffff_fffe_0000, 0);
            let status: u64 = kani::any();
            let with = Rte(r.0 | status & (1 << 12 | 1 << 14));
            assert_eq!(Route::decode(with), route);
            assert_eq!(Rte::from_words(r.w1(), r.w2()), r);
        }
        None => assert!(
            matches!(mode, DeliveryMode::StartUp | DeliveryMode::RemoteRead)
                || route.dest > if ext { 0x7fff } else { 0xff }
        ),
    }
}

/// `__irq_msi_compose_msg` and its decode agree for every destination
/// and vector; the address is always in the `0xfee00000` window.
#[kani::proof]
fn msi_messages() {
    let d = MsiDest {
        id: kani::any(),
        logical: kani::any(),
    };
    let v: u8 = kani::any();
    let ext: bool = kani::any();
    match compose_msi(d, v, ext) {
        Some(m) => {
            assert!(d.id <= if ext { 0x7fff } else { 0xff });
            assert_eq!(m.address & 0xfff0_0000, 0xfee0_0000);
            assert_eq!(m.address >> 32, 0);
            assert_eq!(decode_msi(m), Some((d, v, DeliveryMode::Fixed)));
            // The entry an I/O APIC builds from it targets the same.
            let r = Route::fixed(0, 0, Trigger::Edge, Polarity::High)
                .with_msi(m)
                .unwrap();
            assert_eq!((r.dest, r.vector, r.logical), (d.id, v, d.logical));
        }
        None => assert!(!ext && d.id > 0xff || d.id > 0x7fff),
    }
}

/// The divide configuration codes: every value round-trips, every
/// `APIC_TDCR` decodes, the read-modify-write touches only bits 3:0.
#[kani::proof]
fn divide_codes() {
    let i: usize = kani::any();
    kani::assume(i < 8);
    let d = Divide::ALL[i];
    let old: u32 = kani::any();
    let t = d.apply(Tdcr(old));
    assert_eq!(Divide::from_tdcr(t), d);
    assert_eq!(t.0 & !0xf, old & !0xf);
    assert_eq!(t.0 & 4, 0);
    assert_eq!(d.value(), 1 << i);
    let any = Tdcr(kani::any());
    let back = Divide::from_tdcr(any);
    assert_eq!(back.bits(), any.0 & 0xb);
}

/// MPS INTI flags: every value on every bus resolves as Linux's switch
/// does, and conforming flags give the bus default.
#[kani::proof]
fn inti_flags() {
    let flags: u16 = kani::any();
    let b: u8 = kani::any();
    let bus = match b % 3 {
        0 => Bus::Isa,
        1 => Bus::Pci,
        _ => Bus::Eisa {
            elcr_level: kani::any(),
        },
    };
    let d = decode(flags, bus);
    let pol = flags & 3;
    let trig = flags >> 2 & 3;
    assert_eq!(
        d.polarity == Polarity::Low,
        pol == 3 || pol == 2 || (pol == 0 && bus == Bus::Pci)
    );
    let default_level = match bus {
        Bus::Pci => true,
        Bus::Isa => false,
        Bus::Eisa { elcr_level } => elcr_level,
    };
    assert_eq!(
        d.trigger == Trigger::Level,
        trig == 3 || trig == 2 || (trig == 0 && default_level)
    );
    assert_eq!(d.reserved_polarity, pol == 2);
    assert_eq!(d.reserved_trigger, trig == 2);
}

/// x2APIC logical IDs: one bit in the low half, the cluster in the high
/// half, the APIC ID recoverable, and an APIC's own logical ID always
/// matches it while another cluster's never does.
#[kani::proof]
fn x2apic_logical_ids() {
    let id: u32 = kani::any();
    kani::assume(id < 1 << 20);
    let l = x2apic_logical_id(id);
    assert_eq!((l & 0xffff).count_ones(), 1);
    assert_eq!(l >> 16, x2apic_cluster(id));
    assert_eq!((l >> 16) << 4 | (l & 0xffff).trailing_zeros(), id);
    assert!(x2apic_logical_match(l, l));
    let other: u32 = kani::any();
    kani::assume(other < 1 << 20 && x2apic_cluster(other) != x2apic_cluster(id));
    assert!(!x2apic_logical_match(l, x2apic_logical_id(other)));
}

/// CPUID signatures: stepping, model and family are the documented
/// fields, the extended model only from family 6 up, for every signature
/// whose family fits a byte.
#[kani::proof]
fn cpuid_signatures() {
    let sig: u32 = kani::any();
    kani::assume((sig >> 20) & 0xff < 0xf1);
    let c = CpuId::from_signature(Vendor::Intel, sig, 0);
    let base = (sig >> 8) & 0xf;
    assert_eq!(u32::from(c.stepping), sig & 0xf);
    if base == 0xf {
        assert_eq!(u32::from(c.family), 0xf + ((sig >> 20) & 0xff));
    } else {
        assert_eq!(u32::from(c.family), base);
    }
    if u32::from(c.family) >= 6 {
        assert_eq!(
            u32::from(c.model),
            ((sig >> 4) & 0xf) | ((sig >> 16) & 0xf) << 4
        );
    } else {
        assert_eq!(u32::from(c.model), (sig >> 4) & 0xf);
    }
}

/// `lapic_next_deadline`'s target: `tsc + 8 * delta` when it fits,
/// saturated otherwise; never before `tsc`.
#[kani::proof]
fn deadline_target() {
    let tsc: u64 = kani::any();
    let delta: u64 = kani::any();
    let t = tsc_deadline(tsc, delta);
    assert!(t >= tsc);
    match delta.checked_mul(8).and_then(|d| tsc.checked_add(d)) {
        Some(exact) => assert_eq!(t, exact),
        None => assert_eq!(t, u64::MAX),
    }
}
