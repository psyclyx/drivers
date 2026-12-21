//! Physical pointer confinement, record movement and status properties.
use crate::wire::{self, BYTES, HEADER, INFO, LIMIT, LOADERS, Report, SLOT};
use hw::BusAddr;

#[kani::proof]
#[kani::unwind(8)]
fn handoff() {
    let base = BusAddr(kani::any());
    let n = kani::any();
    let irq = kani::any();
    if let Ok(frame) = wire::frame(base, n, irq) {
        assert_eq!(frame[0], 0x8200_0610);
        assert_eq!(frame[1], base.0);
        assert_eq!(frame[2], BYTES as u64);
        assert_eq!(frame[3], irq as u64);
        assert!(base.0 > 0 && base.0 % 4096 == 0 && irq != 0);
        assert!(base.0 + n as u64 <= 1u64 << 32);
    }
}
#[kani::proof]
fn record_bounds() {
    let base: u64 = kani::any();
    let pointer: u64 = kani::any();
    let length: u32 = kani::any();
    if let Ok(i) = wire::offset(base, pointer) {
        assert!(i >= INFO && i % 4 == 0 && i + HEADER < SLOT);
        assert_eq!(base + i as u64, pointer);
        if let Ok(next) = wire::advance(i, length) {
            let end = i + HEADER + length as usize;
            assert!(length <= LIMIT as u32 && end < SLOT);
            assert!(next >= end && next - end < 4 && next <= SLOT && next % 4 == 0);
        }
    }
}
#[kani::proof]
fn counts() {
    let read: u32 = kani::any();
    let write: u32 = kani::any();
    let wrap: u32 = kani::any();
    if let Ok(n) = wire::pending(read, write, wrap) {
        assert!(n as usize * HEADER <= SLOT - INFO);
        if n > 0 {
            let next = read.wrapping_add(1);
            let mark = if wrap == read { 0 } else { wrap };
            assert_eq!(wire::pending(next, write, mark), Ok(n - 1));
        }
    }
}
#[kani::proof]
fn replies() {
    let reply: u64 = kani::any();
    let i: u8 = kani::any();
    let result = Report::parse(reply);
    let w0 = reply as u32;
    assert_eq!(result.is_ok(), w0 == 0 || w0 >> 28 == 10);
    if let Ok(report) = result {
        assert_eq!(report.loader(i).is_some(), (i as usize) < LOADERS);
    }
}
