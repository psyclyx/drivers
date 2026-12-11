//! Kani bounded proofs for the pure functions of this crate.
//!
//! Compiled only under `cargo kani` (`cfg(kani)`); run with
//! `scripts/kani.sh -p intel-iommu`. Each harness states a property over
//! every input of the given width, or over a bounded input where it says
//! so.

use hw::BusAddr;

use crate::qi::{MAX_QS, queue_size_for, seq_done};
use crate::regs::{Cap, Ecap, Ver};
use crate::wire::caps::{Agaw, Caps, SourceId, agaw_up_to, width_to_agaw};
use crate::wire::dmar::Dmar;
use crate::wire::entry::{ContextEntry, RootEntry, TranslationType};
use crate::wire::fault::FaultRecord;
use crate::wire::inv::{
    ContextInv, Desc, Drain, IotlbInv, MAX_AGAW_PFN_WIDTH, psi_aligned, range_last,
};
use crate::wire::pte::{
    PTE_ADDR_MASK, Perms, Pte, chunk_level, level_index, level_shift, level_size, table_key,
};

/// The AGAW Linux picks is supported, no deeper than asked, and the
/// deepest such: for every `SAGAW` and every requested width.
#[kani::proof]
#[kani::unwind(5)]
fn agaw_is_the_deepest_supported() {
    let sagaw: u8 = kani::any();
    let max_gaw: u8 = kani::any();
    let cap = width_to_agaw(max_gaw).min(3);
    match agaw_up_to(sagaw, max_gaw) {
        Some(a) => {
            let aw = a.aw();
            assert!((1..=3).contains(&aw));
            assert!(sagaw & (1 << aw) != 0);
            assert!(aw <= cap);
            let mut deeper = aw + 1;
            while deeper <= cap {
                assert!(sagaw & (1 << deeper) == 0);
                deeper += 1;
            }
            assert_eq!(Agaw::from_aw(aw), Some(a));
            assert_eq!(a.levels(), aw + 2);
            assert_eq!(a.width(), 30 + 9 * aw);
        }
        None => {
            let mut aw = 1;
            while aw <= cap {
                assert!(sagaw & (1 << aw) == 0);
                aw += 1;
            }
        }
    }
}

/// `width_to_agaw` is Linux's `DIV_ROUND_UP(width - 30, 9)`: the
/// shallowest depth covering the width.
#[kani::proof]
fn width_to_agaw_rounds_up() {
    let w: u8 = kani::any();
    let a = width_to_agaw(w);
    if w <= 30 {
        assert_eq!(a, 0);
    } else {
        assert!(30 + 9 * u32::from(a) >= u32::from(w));
        assert!(30 + 9 * (u32::from(a) - 1) < u32::from(w));
    }
}

/// `psi_aligned` covers the page-rounded range with a naturally aligned
/// power-of-two block, and the next smaller block would not.
#[kani::proof]
fn psi_range_is_minimal_cover() {
    let start: u64 = kani::any();
    let last: u64 = kani::any();
    kani::assume(start <= last);
    let (addr, am) = psi_aligned(start, last);
    let page = start & !0xfff;
    if am == MAX_AGAW_PFN_WIDTH {
        assert_eq!(addr, 0);
        // Only a range spanning bit 63 needs everything.
        assert!((page ^ last) >> 63 == 1);
        return;
    }
    assert!(am < MAX_AGAW_PFN_WIDTH);
    let shift = 12 + u32::from(am);
    assert_eq!(addr & ((1u64 << shift) - 1), 0);
    assert!(addr <= page);
    assert!(range_last(addr, am) >= last);
    if am > 0 {
        // Half the size starting at the aligned base of `page` misses `last`
        // or the base misses `page`.
        let half = shift - 1;
        let base = page & !((1u64 << half) - 1);
        assert!(base | ((1u64 << half) - 1) < last);
    }
}

/// The chunk level is allowed, fits, and aligns both addresses.
#[kani::proof]
#[kani::unwind(4)]
fn chunk_level_is_valid() {
    let iova: u64 = kani::any();
    let pa: u64 = kani::any();
    let len: u64 = kani::any();
    let large: u8 = kani::any();
    let top: u8 = kani::any();
    kani::assume(iova % 4096 == 0 && pa % 4096 == 0 && len % 4096 == 0 && len > 0);
    kani::assume((3..=5).contains(&top));
    let l = chunk_level(iova, pa, len, large, top);
    assert!(l >= 1 && l <= 3 && l < top);
    let size = level_size(l);
    assert!(size <= len);
    assert_eq!(iova % size, 0);
    assert_eq!(pa % size, 0);
    if l > 1 {
        assert!(large & (1 << (l - 2)) != 0);
    }
}

/// The per-level indices of an address are in range and rebuild it; two
/// addresses share a level's table exactly when they agree above it.
#[kani::proof]
#[kani::unwind(7)]
fn level_indices_rebuild_the_address() {
    let iova: u64 = kani::any();
    kani::assume(iova < 1 << 57);
    let mut rebuilt = iova & 0xfff;
    let mut level = 1u8;
    while level <= 5 {
        let i = level_index(iova, level);
        assert!(i < 512);
        rebuilt |= (i as u64) << level_shift(level);
        level += 1;
    }
    assert_eq!(rebuilt, iova);
    let other: u64 = kani::any();
    let l: u8 = kani::any();
    kani::assume((1..=4).contains(&l));
    let same = table_key(iova, l) == table_key(other, l);
    assert_eq!(
        same,
        iova >> (level_shift(l) + 9) == other >> (level_shift(l) + 9)
    );
}

/// Leaf and table entries decode to what built them.
#[kani::proof]
fn ptes_roundtrip() {
    let pa: u64 = kani::any();
    let p: u64 = kani::any();
    let large: bool = kani::any();
    let perms = Perms(p & (Perms::RW.0 | Perms::SNOOP.0));
    let e = Pte::leaf(pa, perms, large);
    assert_eq!(e.addr(), pa & PTE_ADDR_MASK);
    assert_eq!(e.perms(), perms);
    assert_eq!(e.is_large(), large);
    assert_eq!(e.is_present(), perms.grants_access());
    let t = Pte::table(pa);
    assert!(t.is_present() && !t.is_large());
    assert_eq!(t.addr(), pa & PTE_ADDR_MASK);
    assert!(!Pte::NONE.is_present());
}

/// Root and context entries decode to what built them.
#[kani::proof]
fn entries_roundtrip() {
    let did: u16 = kani::any();
    let aw: u8 = kani::any();
    let table: u64 = kani::any();
    kani::assume((1..=3).contains(&aw));
    let a = Agaw::from_aw(aw).unwrap();
    let c = ContextEntry::translated(did, a, BusAddr(table));
    assert!(c.is_present() && !c.fault_processing_disabled());
    assert_eq!(c.domain_id(), did);
    assert_eq!(c.aw(), aw);
    assert_eq!(c.table(), BusAddr(table & !0xfff));
    assert_eq!(c.translation_type(), TranslationType::MultiLevel);
    assert!(!c.without_present().is_present());
    assert_eq!(c.without_present().domain_id(), did);
    let p = ContextEntry::pass_through(did, a);
    assert_eq!(p.translation_type(), TranslationType::PassThrough);
    assert_eq!(p.domain_id(), did);
    let r = RootEntry::present(BusAddr(table));
    assert!(r.is_present());
    assert_eq!(r.context_table(), BusAddr(table & !0xfff));
}

/// Invalidation descriptors carry their fields where the specification
/// puts them, and the register forms agree with the descriptors.
#[kani::proof]
fn invalidations_encode_their_fields() {
    let did: u16 = kani::any();
    let sid: u16 = kani::any();
    let fm: u8 = kani::any();
    let addr: u64 = kani::any();
    let am: u8 = kani::any();
    let ih: bool = kani::any();
    let drain = Drain {
        read: kani::any(),
        write: kani::any(),
    };
    let c = ContextInv::Device {
        did,
        sid: SourceId(sid),
        fm,
    };
    let d = c.desc();
    assert_eq!(d.kind(), 1);
    assert_eq!((d.qw0 >> 4) & 3, 3);
    assert_eq!((d.qw0 >> 16) as u16, did);
    assert_eq!((d.qw0 >> 32) as u16, sid);
    assert_eq!((d.qw0 >> 48) & 3, u64::from(fm & 3));
    let r = c.ccmd();
    assert!(r.is_set(crate::regs::Ccmd::ICC));
    assert_eq!(r.get(crate::regs::Ccmd::CIRG), 3);
    assert_eq!(r.get(crate::regs::Ccmd::DID), u64::from(did));
    assert_eq!(r.get(crate::regs::Ccmd::SID), u64::from(sid));

    let i = IotlbInv::Pages { did, addr, am, ih };
    let d = i.desc(drain);
    assert_eq!(d.kind(), 2);
    assert_eq!((d.qw0 >> 4) & 3, 3);
    assert_eq!((d.qw0 >> 16) as u16, did);
    assert_eq!((d.qw0 >> 7) & 1 != 0, drain.read);
    assert_eq!((d.qw0 >> 6) & 1 != 0, drain.write);
    assert_eq!(d.qw1 & !0xfff, addr & !0xfff);
    assert_eq!(d.qw1 & 0x3f, u64::from(am & 0x3f));
    assert_eq!((d.qw1 >> 6) & 1 != 0, ih);
    let (iva, reg) = i.regs(drain);
    assert_eq!(iva.unwrap().0, d.qw1);
    assert!(reg.is_set(crate::regs::Iotlb::IVT));
    assert_eq!(reg.get(crate::regs::Iotlb::IIRG), 3);
    assert_eq!(reg.get(crate::regs::Iotlb::DID), u64::from(did));

    let status: u64 = kani::any();
    let data: u32 = kani::any();
    let w = Desc::wait(status, data);
    assert_eq!(w.wait_status(), Some((status & !3, data)));
    assert_eq!(Desc::from_bytes(w.to_bytes()), w);
}

/// Fault records: every record survives encode/decode, and decode reads
/// each field from its documented bits.
#[kani::proof]
fn fault_records_roundtrip() {
    let dw: [u32; 4] = kani::any();
    match FaultRecord::decode(dw) {
        None => assert!(dw[3] >> 31 == 0),
        Some(r) => {
            assert_eq!(r.reason, dw[3] as u8);
            assert_eq!(r.source.0, dw[2] as u16);
            assert_eq!(
                r.addr,
                (u64::from(dw[0]) | (u64::from(dw[1]) << 32)) & !0xfff
            );
            assert_eq!(r.pasid.is_some(), dw[2] >> 31 == 1);
            assert_eq!(FaultRecord::decode(r.encode()), Some(r));
        }
    }
}

/// The DMAR header check never panics, for any table of up to 52 bytes
/// (a header plus one structure header), and accepts only tables whose
/// length fits and whose bytes sum to zero.
#[kani::proof]
#[kani::unwind(54)]
fn dmar_header_is_total() {
    let bytes: [u8; 52] = kani::any();
    let len: usize = kani::any();
    kani::assume(len <= 52);
    if let Ok(d) = Dmar::parse(&bytes[..len]) {
        assert!(d.bytes().len() >= 48 && d.bytes().len() <= len);
        assert_eq!(d.bytes().iter().fold(0u8, |s, b| s.wrapping_add(*b)), 0);
    }
}

/// The structure walk never panics and ends, for any 20 bytes of
/// remapping structures (a zero length stops it, an overrun is an error).
#[kani::proof]
#[kani::unwind(8)]
fn dmar_structure_walk_is_total() {
    let body: [u8; 20] = kani::any();
    let len: usize = kani::any();
    kani::assume(len <= 20);
    let mut n = 0usize;
    for s in crate::wire::dmar::Structures::from_offset(&body[..len], 0) {
        n += 1;
        assert!(n <= 5);
        let _ = s;
    }
}

/// The device-scope walk and path resolution never panic and end, for
/// any 14 bytes of scope entries.
#[kani::proof]
#[kani::unwind(8)]
fn dmar_scope_walk_is_total() {
    let body: [u8; 14] = kani::any();
    let len: usize = kani::any();
    kani::assume(len <= 14);
    let mut n = 0usize;
    for sc in crate::wire::dmar::Scopes::from_bytes(&body[..len]).iter() {
        n += 1;
        assert!(n <= 3);
        if let Ok(sc) = sc {
            assert!(sc.path.len() % 2 == 0);
            let _ = sc.resolve(|bus, _, _| Some(bus.wrapping_add(1)));
        }
    }
}

/// Queue sizing and sequence comparison.
#[kani::proof]
fn queue_arithmetic() {
    let len: usize = kani::any();
    match queue_size_for(len) {
        None => assert!(len < 4096),
        Some(qs) => {
            assert!(qs <= MAX_QS);
            assert!(4096usize << qs <= len);
            assert!(qs == MAX_QS || 4096usize << (qs + 1) > len);
        }
    }
    let seq: u32 = kani::any();
    let ahead: u32 = kani::any();
    kani::assume(ahead < 1 << 31);
    assert!(seq_done(seq.wrapping_add(ahead), seq));
    assert!(!seq_done(seq.wrapping_sub(1), seq));
}

/// The decoded capability numbers stay in their documented ranges for
/// every register value.
#[kani::proof]
fn caps_decode_in_range() {
    let cap: u64 = kani::any();
    let ecap: u64 = kani::any();
    let c = Caps::new(Ver(0x10), Cap(cap), Ecap(ecap));
    assert!(c.num_domains() >= 16 && c.num_domains() <= 1 << 16);
    assert!(c.mgaw() >= 1 && c.mgaw() <= 64);
    assert!(c.num_fault_regs() >= 1 && c.num_fault_regs() <= 256);
    assert!(c.fault_reg_offset() < 1 << 14);
    assert!(c.iotlb_reg_offset() < 1 << 14);
    assert!(c.large_pages() <= 3);
    let did: u16 = kani::any();
    if c.domain_id_usable(did) {
        assert!(did >= 2 && u32::from(did) < c.num_domains());
    }
    let s = SourceId(did);
    assert_eq!(SourceId::new(s.bus(), s.dev(), s.func()), s);
    assert_eq!(SourceId::from_devfn(s.bus(), s.devfn()), s);
}
