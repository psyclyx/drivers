//! Reservation bounds and checked CPU recipes.
use crate::{
    cpu::{Bank, Plan},
    wire::{self, PAGE},
};
use hw::BusAddr;
#[kani::proof]
fn payload_geometry() {
    let start = kani::any();
    let n = kani::any();
    if let Ok(end) = wire::advance(start, n) {
        assert!(end >= start + wire::HEADER);
        assert_eq!(end - start - wire::HEADER, n as usize);
        if let Ok(bytes) = wire::align(end) {
            assert!(bytes >= end && bytes - end < PAGE && bytes % PAGE == 0);
        }
    }
}
#[kani::proof]
fn reservation() {
    let addr = BusAddr(kani::any());
    let len = kani::any();
    if wire::address(addr, len).is_ok() {
        assert_ne!(addr.0, 0);
        assert_eq!(addr.0 % PAGE as u64, 0);
        assert!(addr.0 + len as u64 >= addr.0);
    }
}
#[kani::proof]
fn bank() {
    let start: u32 = kani::any();
    let size: u32 = kani::any();
    let offset: u32 = kani::any();
    let len: u32 = kani::any();
    if let Ok(b) = Bank::new(start, size)
        && b.read(offset, len).is_ok()
    {
        assert!((start + offset) % 4 == 0 && len > 0 && len % 4 == 0);
        assert!(offset + len <= size);
        assert!((start + offset).checked_add(len - 1).is_some());
    }
}
#[kani::proof]
#[kani::unwind(4)]
fn recipe() {
    let slots = kani::any();
    let cpus = kani::any();
    let bank = Bank::new(0, 16).unwrap();
    let op = bank.read(0, 4).unwrap();
    let ops = [op, bank.read(8, 8).unwrap()];
    let plan = Plan {
        cpus,
        slots,
        per_cpu: &ops,
        system: &ops,
    };
    if let Ok(layout) = plan.layout() {
        assert!(slots >= 2 && cpus > 0);
        assert_eq!(layout.system_word, 5 + 2 * slots);
        assert_eq!(layout.output, 4 * (layout.system_word + 4));
        assert_eq!(layout.end, layout.output + (cpus + 1) * 12);
    }
}

#[kani::proof]
fn minidump_header() {
    let slots: u16 = kani::any();
    let banner: usize = kani::any();
    if let Ok(l) = crate::mini::Layout::new(slots, banner) {
        let slots = usize::from(slots);
        assert!((l.capacity + 4) * 64 + 64 <= l.programs);
        assert!((l.capacity + 1) * 56 + l.programs <= l.strings);
        assert!(l.strings + 38 + l.capacity * 12 <= l.banner);
        assert!(l.banner + banner < l.header);
        assert!(l.header % 4 == 0 && l.bytes == l.elf + l.header);
        assert!((l.capacity + 1) * 40 <= l.elf);
    }
}
#[kani::proof]
#[kani::unwind(14)]
fn fallback() {
    let id: u32 = kani::any();
    let r = crate::mini::Name::client(id);
    assert_eq!(r.is_ok(), id <= 0x000f_ffff);
    if let Ok(name) = r {
        assert!((7..12).contains(&name.bytes().len()));
    }
}
