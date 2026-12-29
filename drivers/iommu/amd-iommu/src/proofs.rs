//! Kani bounded proofs for the pure functions of this crate.
//!
//! Compiled only under `cargo kani` (`cfg(kani)`); run with
//! `scripts/kani.sh -p amd-iommu`. Each harness states a property over
//! every input of the given width, or over a bounded input where it says
//! so.

use crate::cmdbuf::{log_len_code, seq_done};
use crate::ctrl::init_flags;
use crate::regs::Control;
use crate::wire::cmd::{Cmd, aligned_piece, decode_inv_address, inv_address};
use crate::wire::dte::{Dte, table_bytes};
use crate::wire::event::{Event, EventKind};
use crate::wire::features::Features;
use crate::wire::ivrs::{Blocks, Entries, Ivrs, entry_length};
use crate::wire::pte::{
    PTE_OA_MASK, Perms, Pte, SZ_512G, leaf_entries, leaf_level, level_index, level_shift,
    mode_bits, mode_for, page_sizes,
};

/// `build_inv_address()` names a naturally aligned power-of-two block
/// that covers the page-rounded range, and the next smaller block would
/// not; or, past 2^51, every page.
#[kani::proof]
fn inv_address_is_the_smallest_cover() {
    let a: u64 = kani::any();
    let l: u64 = kani::any();
    kani::assume(a <= l);
    let page = a & !0xfff;
    match decode_inv_address(inv_address(a, l)) {
        None => assert!(64 - (page ^ l).leading_zeros() > 50),
        Some((base, size)) => {
            assert!(size.is_power_of_two() && size >= 4096);
            assert!(base & (size - 1) == 0);
            assert!(base <= page && l - base < size);
            if size > 4096 {
                // The half block holding `page` does not hold `l`.
                assert!((page ^ l) >> (size.trailing_zeros() - 1) != 0);
            }
        }
    }
}

/// Each NpCache flush piece starts at `a`, ends inside the range, is a
/// power of two that `a` is aligned to, and doubling it would break one
/// of those.
#[kani::proof]
fn np_cache_pieces_are_maximal_aligned_blocks() {
    let a: u64 = kani::any();
    let l: u64 = kani::any();
    kani::assume(a <= l);
    let e = aligned_piece(a, l);
    assert!(a <= e && e <= l);
    if a == 0 && l == u64::MAX {
        assert!(e == u64::MAX);
        return;
    }
    let size = e - a + 1;
    assert!(size.is_power_of_two());
    assert!(a & (size - 1) == 0);
    if size < 1 << 63 {
        let twice = 2 * size;
        // A block twice the size starting at `a` would be misaligned or overrun.
        assert!((a != 0 && a & (twice - 1) != 0) || twice - 1 > l - a);
    }
}

/// A leaf of any size the format has, at the level it goes in, decodes
/// to the same page, size and permissions.
#[kani::proof]
fn leaves_roundtrip() {
    let lg2: u32 = kani::any();
    kani::assume((12..52).contains(&lg2) && 1u64 << lg2 != SZ_512G);
    let pa: u64 = kani::any();
    kani::assume(pa & !PTE_OA_MASK == 0 && pa & ((1u64 << lg2) - 1) == 0);
    let perms = Perms {
        read: kani::any(),
        write: kani::any(),
    };
    let level = leaf_level(lg2);
    assert!((1..=5).contains(&level));
    assert!(level_shift(level) <= lg2 && lg2 < level_shift(level) + 9);
    assert!((leaf_entries(lg2) as u64) << level_shift(level) == 1u64 << lg2);
    let e = Pte::leaf(pa, lg2, level, perms);
    assert!(e.is_present() && e.is_leaf(level));
    assert!(e.page_lg2(level) == lg2);
    assert!(e.page_addr(level) == pa);
    assert!(e.perms() == perms);
}

/// A directory entry is present, not a leaf above level 1, and points
/// where it was told at the level it was told.
#[kani::proof]
fn tables_roundtrip() {
    let t: u64 = kani::any();
    let next: u8 = kani::any();
    kani::assume(t & !PTE_OA_MASK == 0 && (1..=5).contains(&next));
    let e = Pte::table(t, next);
    assert!(e.is_present() && !e.is_leaf(next + 1));
    assert!(e.addr() == t && e.next_level() == next);
    assert!(e.perms() == Perms::RW);
}

/// Every page size a mode offers is a leaf the table can hold: 4 KiB up
/// to 2^51, never 512 GiB, at a level no higher than the mode's top or
/// the fifth.
#[kani::proof]
#[kani::unwind(65)]
fn page_sizes_fit_the_mode() {
    let mode: u8 = kani::any();
    kani::assume((1..=6).contains(&mode));
    let s = page_sizes(mode);
    assert!(s & 0xfff == 0 && s & SZ_512G == 0 && s & 1 << 12 != 0);
    let mut k = 0u32;
    while k < 64 {
        if s & (1u64 << k) != 0 {
            assert!(k <= 51);
            assert!(leaf_level(k) <= mode && leaf_level(k) <= 5);
            assert!(k < mode_bits(mode));
        }
        k += 1;
    }
}

/// The level indices of a 6-level walk rebuild the address.
#[kani::proof]
#[kani::unwind(8)]
fn level_indices_rebuild_the_address() {
    let iova: u64 = kani::any();
    let mut rebuilt = iova & 0xfff;
    let mut level = 1u8;
    while level <= 6 {
        let i = level_index(iova, level) as u64;
        assert!(i < 512);
        rebuilt |= i << level_shift(level);
        level += 1;
    }
    assert!(rebuilt == iova);
}

/// `mode_for` is the shallowest mode covering the width.
#[kani::proof]
#[kani::unwind(8)]
fn mode_for_is_minimal() {
    let bits: u32 = kani::any();
    kani::assume(bits <= 64);
    let m = mode_for(bits);
    assert!((1..=6).contains(&m));
    assert!(mode_bits(m) >= bits || m == 6);
    if m > 1 {
        assert!(mode_bits(m - 1) < bits);
    }
}

/// Device table entries: the fields read back; a DMA update keeps the
/// interrupt and IVHD bits; `V` is written last when set, first when
/// cleared.
#[kani::proof]
fn dtes_roundtrip() {
    let domid: u16 = kani::any();
    let mode: u8 = kani::any();
    let root: u64 = kani::any();
    kani::assume(mode < 8);
    let d = Dte::translated(domid, mode, root);
    assert!(d.domain_id() == domid && d.mode() == mode);
    assert!(d.root() == root & 0x000f_ffff_ffff_f000);
    assert!(d.is_valid() && d.translation_valid() && d.read() && d.write());
    let old = Dte([kani::any(), kani::any(), kani::any(), kani::any()]);
    let new = old.carry_into(d);
    assert!(new.persistent() == old.persistent());
    assert!(new.domain_id() == domid && new.mode() == mode);
    assert!(Dte::from_bytes(&new.to_bytes()) == new);
    assert!(d.upper_first(old));
    assert!(Dte::NONE.upper_first(old) == !old.is_valid());
}

/// IVHD DTE flags set exactly the pass and system-management bits, plus
/// `IW` for erratum 63.
#[kani::proof]
fn acpi_flags_set_only_their_bits() {
    let flags: u8 = kani::any();
    let d = Dte::blocked().with_acpi_flags(flags);
    assert!(d.0[3] == 0);
    assert!(d.0[1] & !(3 << 40) == 0);
    assert!(d.0[2] & !((7 << 56) | (3 << 62)) == 0);
    assert!(d.write() == (flags & 0x30 == 0x10));
    assert!(d.is_valid() && !d.translation_valid());
}

/// Event records: what is encoded decodes; type 0 is "not written".
#[kani::proof]
fn events_roundtrip() {
    let t: u8 = kani::any();
    let devid: u16 = kani::any();
    let pasid: u32 = kani::any();
    let flags: u16 = kani::any();
    let address: u64 = kani::any();
    kani::assume(t < 16 && pasid < 1 << 20 && flags < 1 << 12);
    let d = Event::encode(EventKind::from_raw(t), devid, pasid, flags, address);
    match Event::decode(d) {
        None => assert!(t == 0),
        Some(e) => {
            assert!(t != 0 && e.kind.raw() == t);
            assert!(
                e.devid == devid && e.pasid == pasid && e.flags == flags && e.address == address
            );
        }
    }
}

/// Command encodings: opcode, fields and bytes read back.
#[kani::proof]
fn commands_roundtrip() {
    let addr: u64 = kani::any();
    let data: u64 = kani::any();
    kani::assume(addr & !0x000f_ffff_ffff_fff8 == 0);
    let c = Cmd::completion_wait(addr, data);
    assert!(c.opcode() == 1 && c.stores());
    assert!(c.store_address() == addr && c.store_data() == data);
    assert!(Cmd::from_bytes(&c.to_bytes()) == c);
    let devid: u16 = kani::any();
    let d = Cmd::inv_dte(devid);
    assert!(d.opcode() == 2 && d.devid() == devid);
    let domid: u16 = kani::any();
    let pde: bool = kani::any();
    let p = Cmd::inv_iommu_pages(domid, 0, 0xfff, pde);
    assert!(p.opcode() == 3 && p.domid() == domid && p.pde() == pde);
}

/// The IVRS header check never panics, for any table of up to 52 bytes,
/// and accepts only tables whose length fits and whose bytes sum to 0.
#[kani::proof]
#[kani::unwind(54)]
fn ivrs_header_is_total() {
    let bytes: [u8; 52] = kani::any();
    let len: usize = kani::any();
    kani::assume(len <= 52);
    if let Ok(t) = Ivrs::parse(&bytes[..len]) {
        assert!(t.bytes().len() >= 48 && t.bytes().len() <= len);
        assert!(t.bytes().iter().fold(0u8, |s, b| s.wrapping_add(*b)) == 0);
    }
}

/// One step of the block walk, from any place in any 44 bytes of blocks,
/// never panics and gets at least four bytes further, or to the end after an
/// error (a zero or short length is one, not Linux's endless loop). So the
/// walk ends, after 11 blocks at most, whatever they are.
#[kani::proof]
#[kani::unwind(13)]
fn ivrs_block_walk_is_total() {
    let body: [u8; 44] = kani::any();
    let len: usize = kani::any();
    let at: usize = kani::any();
    kani::assume(len <= 44 && at <= len);
    let mut walk = Blocks::from_offset(&body[..len], at);
    match walk.next() {
        None => assert!(at == len && walk.offset() == at),
        Some(Ok(_)) => assert!(walk.offset() >= at + 4 && walk.offset() <= len),
        Some(Err(_)) => assert!(at < len && walk.offset() == len),
    }
}

/// The device-entry walk never panics and ends, for any 24 bytes (an
/// unknown variable-length type is an error, not Linux's endless loop).
#[kani::proof]
#[kani::unwind(8)]
fn ivhd_entry_walk_is_total() {
    let body: [u8; 24] = kani::any();
    let len: usize = kani::any();
    kani::assume(len <= 24);
    let mut n = 0usize;
    for e in Entries::from_bytes(&body[..len]) {
        n += 1;
        assert!(n <= 6);
        let _ = e;
    }
    if let Some(l) = entry_length(&body[..len]) {
        assert!(l >= 4);
    }
}

/// Log sizing and sequence comparison.
#[kani::proof]
fn log_arithmetic() {
    let len: usize = kani::any();
    match log_len_code(len) {
        None => assert!(len < 4096),
        Some(c) => {
            assert!((8..=15).contains(&c));
            assert!(16usize << c <= len);
            assert!(c == 15 || 16usize << (c + 1) > len);
        }
    }
    let seq: u64 = kani::any();
    let ahead: u64 = kani::any();
    kani::assume(ahead < 1 << 63);
    assert!(seq_done(seq.wrapping_add(ahead), seq));
    assert!(!seq_done(seq.wrapping_sub(1), seq));
}

/// Device table sizes: a power of two of at least 4 KiB holding every
/// entry, no more than twice what the entries need.
#[kani::proof]
fn device_table_sizes() {
    let last: u16 = kani::any();
    let force: bool = kani::any();
    let b = table_bytes(last, force);
    let need = (last as usize + 1) * 32;
    assert!(b.is_power_of_two() && b >= 4096 && b >= need);
    assert!(force || b <= 2 * need || b == 4096);
    assert!(!force || b == 2 << 20);
}

/// `iommu_init_flags()` changes only the fields it owns.
#[kani::proof]
fn init_flags_touch_only_their_fields() {
    let c: u64 = kani::any();
    let flags: u8 = kani::any();
    let eph: bool = kani::any();
    let owned: u64 = 0b1111_1110_0010 | (1 << 45);
    let n = init_flags(Control(c), flags, eph).0;
    assert!(n & !owned == c & !owned);
    assert!(n & (1 << 10) != 0 && (n >> 5) & 7 == 4);
    assert!((n >> 1) & 1 == u64::from(flags & 1));
}

/// The host IOVA width is in range for every EFR and `IVinfo` size.
#[kani::proof]
fn host_va_bits_in_range() {
    let efr: u64 = kani::any();
    let va: u8 = kani::any();
    let f = Features::new(efr);
    match f.host_va_bits(va) {
        None => assert!(f.hats() == 3),
        Some(b) => {
            assert!(b <= 64 && (va == 0 || b >= va.min(48)));
            assert!(b <= 48 + 9 * f.hats());
            assert!(va == 0 || b <= va);
        }
    }
}
