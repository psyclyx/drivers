//! Kani bounded proofs.
//!
//! Compiled only under `cargo kani` (`cfg(kani)`).

use hw::Mmio;

use crate::caps::Caps;
use crate::regs::{SD_BASE, SD_STRIDE, caps, sd_base, spb};

/// A device whose every read returns anything at all.
struct AnyDevice;

impl Mmio for AnyDevice {
    fn read32(&self, _: usize) -> u32 {
        kani::any()
    }
    fn write32(&self, _: usize, _: u32) {}
    fn read16(&self, _: usize) -> u16 {
        kani::any()
    }
    fn write16(&self, _: usize, _: u16) {}
    fn read8(&self, _: usize) -> u8 {
        kani::any()
    }
    fn write8(&self, _: usize, _: u8) {}
}

/// Whatever the device answers, the capability walk ends within
/// `MAX_CAPS + 2` header reads (the unwinding bound is checked) and never
/// records a capability at offset 0 or beyond the 16-bit pointer range.
#[kani::proof]
#[kani::unwind(13)]
fn caps_walk_is_bounded() {
    let llch: u32 = kani::any();
    let c = Caps::walk(&AnyDevice, llch);
    for at in [c.pp, c.spib, c.drsm, c.gts, c.ml] {
        if let Some(at) = at {
            assert!(at != 0);
        }
    }
    assert!(caps::MAX_CAPS + 2 == 12);
}

/// `record` fills exactly the slot of a known id and ignores the rest.
#[kani::proof]
fn caps_record_one_slot() {
    let id: u32 = kani::any();
    let at: u16 = kani::any();
    let mut c = Caps::default();
    c.record(id, at);
    let set = [c.pp, c.spib, c.drsm, c.gts, c.ml]
        .iter()
        .filter(|s| s.is_some())
        .count();
    let known = matches!(id, caps::PP | caps::SPB | caps::DRSM | caps::GTS | caps::ML);
    assert!(set == usize::from(known));
    assert!(c.pp.is_none() || id == caps::PP);
    assert!(c.spib.is_none() || id == caps::SPB);
}

/// Stream descriptor blocks are disjoint and inside the 8-bit index range,
/// and per-stream SPIB registers never alias each other or the header.
#[kani::proof]
fn stream_offsets_disjoint() {
    let i: u8 = kani::any();
    let j: u8 = kani::any();
    kani::assume(i < j);
    assert!(sd_base(i) + SD_STRIDE <= sd_base(j));
    assert!(sd_base(i) >= SD_BASE);
    assert!(spb::spib(i).offset < spb::spib(j).offset);
    assert!(spb::spib(i).offset > spb::SPBFCCTL.offset);
}
