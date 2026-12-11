//! Kani harnesses for the pure codecs. Run with
//! `scripts/kani.sh -p intel-spi`.

use hw::bits::Bits;

use crate::ctrl::erase_mode;
use crate::quirks::Kind;
use crate::regs::{HsfstsCtl, INTEL_SPI_FIFO_SZ, SsfstsCtl, Vscc};
use crate::wire::cycle::{
    FCycle, Preop, block_len, fifo_word, hw_go, opcode_index, opmenu, preop_slot, sw_go,
    unfifo_word,
};
use crate::wire::desc::{Descriptor, Region};
use crate::wire::ops::{Dir, ERASE_64K_OPS, MemOp, match_op, matches};

fn any_cycle() -> FCycle {
    let v: u32 = kani::any();
    kani::assume(v <= 8);
    match FCycle::from_bits(v) {
        Some(c) => c,
        None => FCycle::Read,
    }
}

/// A block never exceeds the FIFO or what is left, never crosses a 4 KiB
/// boundary, and always makes progress.
#[kani::proof]
fn block_len_bounds() {
    let addr: u32 = kani::any();
    let remaining: usize = kani::any();
    kani::assume(remaining <= 1 << 24);
    let n = block_len(addr, remaining);
    assert!(n <= INTEL_SPI_FIFO_SZ && n <= remaining);
    assert!((addr as usize & 0xfff) + n <= 0x1000);
    assert!(remaining == 0 || n > 0);
    // And it takes all it can: a shorter block only at the FIFO, the
    // remainder or the boundary.
    assert!(n == INTEL_SPI_FIFO_SZ || n == remaining || (addr as usize & 0xfff) + n == 0x1000);
}

/// Packing bytes into `FDATA` dwords and unpacking them is the identity.
#[kani::proof]
fn fifo_roundtrip() {
    let data: [u8; 7] = kani::any();
    let mut back = [0u8; 7];
    for i in 0..2 {
        unfifo_word(&mut back, i, fifo_word(&data, i));
    }
    assert_eq!(back, data);
    // The pad past the end is 0xff.
    assert_eq!(fifo_word(&data, 1) >> 24, 0xff);
}

/// The hardware go word carries the cycle and count, sets `FGO`,
/// writes the status bits back as ones, and keeps `FSMIE`/`FLOCKDN`.
#[kani::proof]
fn hw_go_fields() {
    let cur = HsfstsCtl(kani::any());
    let cycle = any_cycle();
    let len: usize = kani::any();
    kani::assume(len >= 1 && len <= INTEL_SPI_FIFO_SZ);
    let ael: bool = kani::any();
    let v = hw_go(cur, cycle, len, ael);
    assert_eq!(v.get(HsfstsCtl::FCYCLE), cycle as u32);
    assert_eq!(FCycle::from_bits(v.get(HsfstsCtl::FCYCLE)), Some(cycle));
    if cycle.has_data() {
        assert_eq!(v.get(HsfstsCtl::FDBC) as usize, len - 1);
    } else {
        assert_eq!(v.get(HsfstsCtl::FDBC), 0);
    }
    assert!(v.is_set(HsfstsCtl::FGO) && v.is_set(HsfstsCtl::FCERR) && v.is_set(HsfstsCtl::FDONE));
    assert_eq!(v.is_set(HsfstsCtl::AEL), ael || cur.is_set(HsfstsCtl::AEL));
    assert_eq!(v.get(HsfstsCtl::FSMIE), cur.get(HsfstsCtl::FSMIE));
    assert_eq!(v.get(HsfstsCtl::FLOCKDN), cur.get(HsfstsCtl::FLOCKDN));
}

/// The software go word decodes back to its index, count and prefix.
#[kani::proof]
fn sw_go_fields() {
    let index: usize = kani::any();
    let len: usize = kani::any();
    kani::assume(index < 8 && len <= INTEL_SPI_FIFO_SZ);
    let a: u8 = kani::any();
    let atomic = match a % 3 {
        0 => None,
        1 => Some(Preop::First),
        _ => Some(Preop::Second),
    };
    let v = sw_go(index, len, atomic);
    assert_eq!(v.get(SsfstsCtl::COP) as usize, index);
    assert_eq!(v.is_set(SsfstsCtl::DS), len > 0);
    if len > 0 {
        assert_eq!(v.get(SsfstsCtl::DBC) as usize, len - 1);
    }
    assert_eq!(v.is_set(SsfstsCtl::ACS), atomic.is_some());
    assert_eq!(v.is_set(SsfstsCtl::SPOP), atomic == Some(Preop::Second));
    assert!(v.is_set(SsfstsCtl::SCGO) && !v.is_set(SsfstsCtl::FSMIE));
}

/// The opcode menu lookup returns the first slot holding the opcode, and
/// the prefix slot names the byte that matches.
#[kani::proof]
#[kani::unwind(9)]
fn opcode_lookups() {
    let (m0, m1): (u32, u32) = (kani::any(), kani::any());
    let o = opmenu(m0, m1);
    let op: u8 = kani::any();
    match opcode_index(&o, op) {
        Some(i) => {
            assert_eq!(o[i], op);
            for j in 0..i {
                assert_ne!(o[j], op);
            }
        }
        None => {
            for j in 0..8 {
                assert_ne!(o[j], op);
            }
        }
    }
    let preop: u16 = kani::any();
    match preop_slot(preop, op) {
        Some(Preop::First) => assert_eq!(preop as u8, op),
        Some(Preop::Second) => assert!(preop as u8 != op && (preop >> 8) as u8 == op),
        None => assert!(preop as u8 != op && (preop >> 8) as u8 != op),
    }
}

/// The descriptor decode accepts exactly C0DEN 0..=8 and NC 0..=1, with
/// a power-of-two first component of 512 KiB to 128 MiB.
#[kani::proof]
fn descriptor_decode() {
    let (flmap0, flcomp): (u32, u32) = (kani::any(), kani::any());
    match Descriptor::decode(flmap0, flcomp) {
        Ok(d) => {
            assert!(flcomp & 0xf <= 8 && (flmap0 >> 8) & 3 <= 1);
            assert!(d.chip0_size.is_power_of_two());
            assert!(d.chip0_size >= 512 << 10 && d.chip0_size <= 128 << 20);
            assert!(d.components == 1 || d.components == 2);
        }
        Err(_) => assert!(flcomp & 0xf > 8 || (flmap0 >> 8) & 3 > 1),
    }
    assert!(Descriptor::fcba(flmap0) < 0x1000 && Descriptor::fcba(flmap0) % 16 == 0);
}

/// A region in use spans whole 4 KiB blocks from its base through its
/// limit, and contains exactly those addresses.
#[kani::proof]
fn region_bounds() {
    let r = Region::decode(crate::regs::Freg(kani::any()));
    assert!(r.base < 1 << 15 && r.limit < 1 << 15);
    if r.in_use() {
        assert!(r.end() > r.start() && (r.end() - r.start()) % 4096 == 0);
    }
    let a: u32 = kani::any();
    let a = u64::from(a);
    if r.base <= r.limit {
        assert_eq!(r.contains(a), a >= r.start() && a < r.end());
    } else {
        assert!(!r.contains(a));
    }
}

/// `erase_mode`: erases need the software sequencer exactly when either
/// VSCC lacks an erase opcode; the 64 KiB cycle needs a generation that
/// has it and, on Broxton with the hardware sequencer, both 64 KiB opcodes.
#[kani::proof]
fn erase_mode_rules() {
    let (l, u) = (Vscc(kani::any()), Vscc(kani::any()));
    let k: u8 = kani::any();
    let kind = match k % 4 {
        0 => Kind::Byt,
        1 => Kind::Lpt,
        2 => Kind::Bxt,
        _ => Kind::Cnl,
    };
    let (sw, e64) = erase_mode(kind, l, u);
    assert_eq!(
        sw,
        l.get(Vscc::ERASE_OPCODE) == 0 || u.get(Vscc::ERASE_OPCODE) == 0
    );
    if e64 {
        assert!(matches!(kind, Kind::Bxt | Kind::Cnl));
    }
    if kind == Kind::Bxt && !sw {
        assert_eq!(
            e64,
            l.get(Vscc::ERASE_64K_OPCODE) != 0 && u.get(Vscc::ERASE_64K_OPCODE) != 0
        );
    }
}

/// The operation match returns the first row the request matches.
#[kani::proof]
#[kani::unwind(35)]
fn match_is_the_first_matching_row() {
    let d: u8 = kani::any();
    let op = MemOp {
        opcode: kani::any(),
        cmd_buswidth: kani::any(),
        addr_nbytes: kani::any(),
        dir: match d % 3 {
            0 => Dir::None,
            1 => Dir::In,
            _ => Dir::Out,
        },
        data_buswidth: kani::any(),
        dtr: kani::any(),
    };
    match match_op(ERASE_64K_OPS, &op) {
        Some(row) => {
            assert!(matches(&row.op, &op));
            assert_eq!(row.op.opcode, op.opcode);
            assert!(!op.dtr && op.cmd_buswidth == 1);
        }
        None => {
            for r in ERASE_64K_OPS {
                assert!(!matches(&r.op, &op));
            }
        }
    }
}
