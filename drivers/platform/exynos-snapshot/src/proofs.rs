//! Reservation arithmetic and the GS firmware layout.
use crate::{
    events::{ALL, Array, Format},
    quick,
    wire::{self, Span},
};
use hw::BusAddr;
#[kani::proof]
fn reservation_arithmetic() {
    let addr: u64 = kani::any();
    let virt: u64 = kani::any();
    let bytes: usize = kani::any();
    if let Ok(s) = Span::new(BusAddr(addr), virt, bytes) {
        assert!(addr != 0 && virt != 0 && bytes > 0);
        assert_eq!((addr | virt | bytes as u64) & 4095, 0);
        assert!((bytes as u64) - 1 <= u64::MAX - addr);
        assert!((bytes as u64) - 1 <= u64::MAX - virt);
        assert!(s.overlaps(s));
    }
}
#[kani::proof]
fn alias_detection() {
    let left: u64 = kani::any();
    let right: u64 = kani::any();
    let a: usize = kani::any();
    let b: usize = kani::any();
    if let (Ok(x), Ok(y)) = (
        Span::new(BusAddr(left), left, a),
        Span::new(BusAddr(right), right, b),
    ) {
        assert_eq!(x.overlaps(y), y.overlaps(x));
        assert_eq!(
            x.overlaps(y),
            left <= right + (b as u64 - 1) && right <= left + (a as u64 - 1)
        );
    }
}
#[kani::proof]
#[kani::solver(kissat)]
fn record_offsets() {
    let a = Array {
        offset: kani::any(),
        lanes: kani::any(),
        depth: kani::any(),
        stride: kani::any(),
    };
    let lane = kani::any();
    let index = kani::any();
    if let Some(at) = a.address(lane, index) {
        assert!(index < a.depth && lane < a.lanes);
        assert!(at >= a.offset);
        let rel = at - a.offset;
        assert!(a.stride != 0 && at + usize::from(a.stride) > at);
        assert!(rel + usize::from(a.stride) <= a.bytes());
    }
}
#[kani::proof]
#[kani::unwind(16)]
fn event_partition() {
    let depth: u16 = kani::any();
    let domains: u8 = kani::any();
    if let Ok(f) = Format::new(depth, domains, ALL) {
        // 9 per-CPU tracks of (task+work+idle+4*irq+timer) and all global queues.
        let fixed =
            wire::CPUS * (48 + 24 + 32 + 4 * 40 + 40) + 80 + 40 + 32 + 40 + 56 + 48 + 32 + 288;
        assert_eq!(
            f.bytes(),
            fixed * usize::from(depth) + 48 * usize::from(domains) * usize::from(depth / 2)
        );
        assert!(f.bytes() <= 7 * 1024 * 1024);
    }
}
#[kani::proof]
fn context_fields() {
    let cpu: usize = kani::any();
    let n: usize = kani::any();
    if cpu < wire::CPUS && n <= wire::BLOCK {
        assert!(wire::SYSTEM + cpu * wire::BLOCK + n <= wire::CORE);
        assert!(wire::CORE + cpu * wire::BLOCK + n <= 0x3400);
        assert!(wire::PANIC + cpu * 4 + 4 <= wire::FLUSH);
        assert!(wire::LAST_PC + cpu * 8 + 8 <= wire::QD_ENTRY);
    }
}
#[kani::proof]
fn magic_and_policy() {
    let x: u32 = kani::any();
    if let Some(mode) = wire::policy(x) {
        assert_eq!(x, wire::MAGIC | u32::from(mode));
    } else {
        assert_ne!(x >> 16, 0xdb9);
    }
    let slot: usize = kani::any();
    if slot < quick::ENTRIES {
        assert!((slot + 1) * quick::ENTRY <= quick::SIZE);
        assert_eq!(wire::policy(wire::MAGIC | slot as u32), Some(slot as u16));
    }
}

#[kani::proof]
fn pending_affinity() {
    let stamp: u32 = kani::any();
    let stride: u8 = kani::any();
    let count: u8 = kani::any();
    if let Some(cpu) = crate::lockup::pending(stamp, stride, count) {
        assert!(stamp != 0 && stride != 0 && cpu < count);
        let cluster = stamp & 255;
        let index = (stamp >> 8) & 255;
        assert_eq!(u32::from(cpu), cluster * u32::from(stride) + index);
    }
}
#[kani::proof]
fn exclusive_marker() {
    let i: usize = kani::any();
    if i < wire::CPUS {
        let offset = crate::lockup::MARKERS + 8 * i;
        assert!(offset + 4 <= wire::STRING);
        assert_eq!(offset == wire::QD_ENTRY, i == 3);
        assert!(wire::LAST_PC + i * 8 + 8 <= crate::lockup::MARKERS);
    }
}
