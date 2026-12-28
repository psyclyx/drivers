//! Log places and parameters stay inside their memory.
use crate::{log::Region, vendor::misc};

#[kani::proof]
fn marker_stays_in_its_buffer() {
    let marker: u32 = kani::any();
    let size: usize = kani::any();
    kani::assume(size >= 4 && size <= 0x10_0000);
    if let Some(r) = Region::from_marker(marker, size) {
        assert!(r.buffer < 2 && r.offset + r.len <= size);
    }
}
#[kani::proof]
fn ring_stays_in_the_buffer() {
    let (command, base): (u64, u32) = (kani::any(), kani::any());
    let size: usize = kani::any();
    kani::assume(size <= 0x10_0000);
    if let Some(r) = Region::from_ring(command, base, size) {
        assert!(r.buffer == 0 && r.len > 0 && r.offset + r.len <= size);
        assert_eq!(
            base as u64 + r.offset as u64,
            (command >> 32 << 8) & 0xffff_ffff
        );
    }
}
#[kani::proof]
#[kani::unwind(20)]
fn counter_map_keeps_bytes() {
    let mut map = [[misc::NO_COUNTER; misc::EVENTS]; 8];
    let (cpu, event): (usize, usize) = (kani::any(), kani::any());
    kani::assume(cpu < 8 && event < misc::EVENTS);
    map[cpu][event] = kani::any();
    let p = misc::counters(&map);
    let at = cpu * misc::EVENTS + event;
    assert_eq!(p.words()[at / 4].to_le_bytes()[at % 4], map[cpu][event]);
}
#[kani::proof]
fn hint_is_a_cpu() {
    let command: u64 = kani::any();
    assert_eq!(misc::hint(command).is_none(), command & 0xff == 0xff);
}
/// All entries of the system cache monitors are in memory that `fits`.
#[kani::proof]
fn system_cache_entries_fit() {
    let (parts, bytes): (u16, u16) = (kani::any(), kani::any());
    let version = kani::any();
    let Ok(c) = crate::vendor::mpam::SystemCache::any(version, parts.into()) else {
        return;
    };
    let i: u16 = kani::any();
    kani::assume(i < parts || c.sums() == Some(i.into()));
    if c.fits(bytes.into()) {
        assert!(c.end(i.into()) <= usize::from(bytes));
    }
}
