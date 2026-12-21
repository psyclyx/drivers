//! Monitor selectors, DMA extents and counter allocation.
use crate::{
    Events, Mode, Other, Target,
    ctrl::valid_area,
    dump::{offset, stride},
    perf::slot,
    wire,
};
#[kani::proof]
fn memory() {
    let pa: u64 = kani::any();
    let bytes: usize = kani::any();
    let required: usize = kani::any();
    if valid_area(pa, bytes, required) {
        assert_ne!(pa, 0);
        assert_eq!(pa % 8, 0);
        assert!(bytes >= required);
        assert!(u128::from(pa) + bytes as u128 <= 1 << 32);
        assert_eq!(u64::from(pa as u32), pa);
        assert_eq!(bytes as u32 as usize, bytes);
    }
}
#[kani::proof]
fn row() {
    let mode = if kani::any() {
        Mode::Interval
    } else {
        Mode::Accumulator
    };
    let len: usize = kani::any();
    let i: usize = kani::any();
    if let Some(at) = offset(mode, len, i) {
        assert!(at >= 8 && at % 8 == 0);
        assert_eq!(at, 8 + i * stride(mode));
        assert!(at + stride(mode) <= len);
    }
}
#[kani::proof]
fn counters() {
    let used: u8 = kani::any();
    let wide: bool = kani::any();
    match slot(used, wide) {
        Some(i) => {
            assert!(i < 8 && used & (1 << i) == 0);
            if wide {
                assert!(i % 4 >= 2);
            } else if used & 0x33 != 0x33 {
                assert!(i % 4 < 2);
            }
        }
        None => assert!(used == 255 || wide && used & 0xcc == 0xcc),
    }
}
#[kani::proof]
fn signal() {
    let kind: u8 = kani::any();
    let mask: u8 = kani::any();
    let value: u8 = kani::any();
    let f = Other { kind, mask, value };
    if let Ok(raw) = f.pack() {
        assert!(raw < 1 << 15);
        assert_eq!(Other::unpack(raw), f);
    } else {
        assert!(kind >= 32 || mask >= 32 || value >= 32);
    }
}
#[kani::proof]
#[kani::unwind(9)]
fn events() {
    let row = Events {
        index: kani::any(),
        codes: kani::any(),
    };
    let [lo, hi] = row.pack();
    assert_eq!(Events::unpack(row.index, lo, hi), row);
}
#[kani::proof]
fn target() {
    let count: u8 = kani::any();
    let n: u8 = kani::any();
    let packed = Target::Ip(n).pack(count);
    assert_eq!(packed.is_ok(), count <= 128 && n < count);
    if let Ok(v) = packed {
        assert_eq!(v >> 10, u32::from(n));
        assert_eq!(v & wire::ALL, 0);
        assert!(v < 1 << 17);
    }
}
#[kani::proof]
fn notification() {
    let domain: u8 = kani::any();
    let on: bool = kani::any();
    let command = wire::power(domain, on);
    assert_eq!(command.is_ok(), domain < 32);
    if let Ok(frame) = command {
        assert_eq!(frame[0], 1);
        assert_eq!(frame[1] & 31, u32::from(domain));
        assert_eq!(frame[1] >> 6, u32::from(on));
    }
}
#[kani::proof]
fn timestamp() {
    let time: u64 = kani::any();
    let stop = wire::run(false, time);
    assert_eq!(time, u64::from(stop[2]) | u64::from(stop[3]) << 32);
    assert_eq!(stop[1] & wire::ON, 0);
}
