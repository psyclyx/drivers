//! Kani harnesses for the pure codecs and the erase selection.
//! Run with `scripts/kani.sh -p spi-nor`.

use crate::erase::{ERASE_TYPE_MAX, EraseMap, EraseType, Region};
use crate::opcode::{erase_3to4, program_3to4, read_3to4};
use crate::proto::{HWCAPS_READ_MASK, Hwcaps, ReadCmd, select_read};
use crate::sfdp::{
    BFPT_DWORD16_4B_ADDR_MODE_BRWR, FourByteMode, ParamHeader, Qer, SrOpcodes, density_bytes,
    erase_types,
};
use crate::smpt::{Detect, region_size};

/// Every 8-byte parameter header decodes and encodes back to itself.
#[kani::proof]
fn param_header_roundtrip() {
    let b: [u8; 8] = kani::any();
    let h = ParamHeader::decode(&b);
    assert_eq!(h.encode(), b);
    assert!(h.pointer < 1 << 24);
    assert!(h.end() <= (1 << 24) + 255 * 4);
}

/// The density never overflows: 2^n bits only for n ≤ 63, n + 1 bits
/// otherwise, both converted to bytes.
#[kani::proof]
fn density_is_total() {
    let d: u32 = kani::any();
    match density_bytes(d) {
        Ok(bytes) => {
            if d & (1 << 31) == 0 {
                assert_eq!(bytes, (u64::from(d) + 1) >> 3);
            } else {
                assert!(d & !(1 << 31) <= 63);
                assert_eq!(bytes, (1u64 << (d & !(1 << 31))) >> 3);
            }
        }
        Err(_) => assert!(d & (1 << 31) != 0 && d & !(1 << 31) > 63),
    }
}

/// The BFPT erase types sort ascending by size with their BFPT indices
/// kept, and the uniform mask names exactly the present types.
#[kani::proof]
fn erase_map_sorted_and_masked() {
    let (d8, d9): (u32, u32) = (kani::any(), kani::any());
    let raw = erase_types(d8, d9);
    let m = EraseMap::from_types(raw, 1 << 24);
    let mut present = 0u8;
    for i in 0..ERASE_TYPE_MAX {
        if i > 0 {
            assert!(m.types[i - 1].size <= m.types[i].size);
        }
        let t = m.types[i];
        if t.is_present() {
            assert!(t.size.is_power_of_two());
            assert_eq!(raw[t.idx as usize], t);
            present |= 1 << i;
        }
    }
    assert_eq!(m.uniform.erase_mask, present);
}

/// `find_best` on a uniform region returns the biggest allowed type that
/// fits the length and to which the address is aligned, and nothing only
/// when no type qualifies.
/// The map is built sorted (the sort has its own harness): four symbolic
/// types of 2^8..2^24 bytes in ascending order, each present or not.
#[kani::proof]
#[kani::unwind(5)]
fn find_best_is_the_largest_aligned_fit() {
    let mut m = EraseMap::EMPTY;
    let mut prev = 8u32;
    for i in 0..ERASE_TYPE_MAX {
        let e: u32 = kani::any();
        kani::assume(e >= prev && e <= 24);
        prev = e;
        if kani::any() {
            m.types[i] = EraseType::new(1 << e, i as u8, i as u8);
        }
    }
    let mask: u8 = kani::any();
    let addr: u32 = kani::any();
    let len: u32 = kani::any();
    let region = Region {
        offset: 0,
        size: 1 << 32,
        erase_mask: mask & 0xf,
        overlaid: false,
    };
    let fits = |i: usize| {
        let t = m.types[i];
        region.erase_mask & (1 << i) != 0
            && t.is_present()
            && u64::from(t.size) <= u64::from(len)
            && addr & t.size_mask() == 0
    };
    match m.find_best(&region, u64::from(addr), u64::from(len)) {
        Some(i) => {
            assert!(fits(i));
            for j in i + 1..ERASE_TYPE_MAX {
                assert!(!fits(j));
            }
        }
        None => {
            for j in 0..ERASE_TYPE_MAX {
                assert!(!fits(j));
            }
        }
    }
}

/// One planner step starts at the address, erases a non-empty aligned
/// block no longer than what is left, and leaves exactly the rest.
#[kani::proof]
fn plan_step_progresses() {
    let (d8, d9): (u32, u32) = (kani::any(), kani::any());
    let m = EraseMap::from_types(erase_types(d8, d9), 1 << 32);
    let addr: u32 = kani::any();
    let len: u32 = kani::any();
    kani::assume(len > 0 && u64::from(addr) + u64::from(len) <= 1 << 32);
    let mut plan = m.plan(u64::from(addr), u64::from(len));
    if let Some(Ok(s)) = plan.next() {
        assert_eq!(s.addr, u64::from(addr));
        assert!(s.size > 0 && s.size <= u64::from(len));
        assert_eq!(s.addr % s.size, 0);
        assert_eq!(plan.remaining(), u64::from(len) - s.size);
    }
}

/// Converting an opcode to its 4-byte form twice is converting once, and
/// the conversion only ever moves an opcode that has a 4-byte form.
#[kani::proof]
#[kani::unwind(12)]
fn conversions_are_idempotent() {
    let op: u8 = kani::any();
    assert_eq!(read_3to4(read_3to4(op)), read_3to4(op));
    assert_eq!(program_3to4(program_3to4(op)), program_3to4(op));
    assert_eq!(erase_3to4(erase_3to4(op)), erase_3to4(op));
}

/// `select_read` picks the highest shared read bit.
#[kani::proof]
fn select_read_is_the_fastest() {
    let mask: u32 = kani::any();
    match select_read(Hwcaps(mask)) {
        Some(b) => {
            assert!(b < 16 && mask & (1 << b) != 0);
            assert_eq!(mask & HWCAPS_READ_MASK & !((2 << b) - 1), 0);
        }
        None => assert_eq!(mask & HWCAPS_READ_MASK, 0),
    }
}

/// The BFPT read settings half-word splits into fields that fit, and a
/// sector map region is 256 bytes to 4 GiB.
#[kani::proof]
fn field_decodes_fit() {
    let half: u16 = kani::any();
    let r = ReadCmd::from_bfpt(half, crate::proto::Proto::P1_1_4);
    assert!(r.mode_clocks <= 7 && r.wait_states <= 31);
    assert_eq!(
        u16::from(r.opcode) << 8 | u16::from(r.mode_clocks) << 5 | u16::from(r.wait_states),
        half
    );
    let reg: u32 = kani::any();
    let s = region_size(reg);
    assert!((256..=1 << 32).contains(&s) && s % 256 == 0);
    let (d0, d1): (u32, u32) = (kani::any(), kani::any());
    let d = Detect::decode(d0, d1);
    assert!(d.dummy <= 0xf);
    assert_eq!(d.addr, d1);
}

/// Whatever the QER field says, the opcodes Linux derives pass its own
/// `WARN_ON` sanity check, and a QE bit is set in at most one register.
#[kani::proof]
fn qer_opcodes_are_consistent() {
    let d15: u32 = kani::any();
    let (o, qe) = SrOpcodes::for_qer(Qer::from_dword15(d15));
    assert!(o.is_consistent());
    assert!(qe[0] == 0 || qe[1] == 0);
    assert!(qe[0].count_ones() <= 1 && qe[1].count_ones() <= 1);
}

/// BRWR is reported only with both its enter and exit bits set.
#[kani::proof]
fn four_byte_mode_needs_both_bits() {
    let d16: u32 = kani::any();
    if FourByteMode::from_dword16(d16) == Some(FourByteMode::Brwr) {
        assert_eq!(
            d16 & BFPT_DWORD16_4B_ADDR_MODE_BRWR,
            BFPT_DWORD16_4B_ADDR_MODE_BRWR
        );
    }
}
