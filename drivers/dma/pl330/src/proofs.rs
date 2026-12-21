//! Resource masks and channel instruction bounds.
use crate::{
    Binding, Capabilities, Quirks, Thread, regs as r,
    wire::{Encoding, go, kill},
};
use hw::{AmbaId, BusAddr, Segment};
#[kani::proof]
fn capabilities_fit() {
    let cfg = r::Config(kani::any());
    let data = r::Data(kani::any());
    let caps = Capabilities::decode(AmbaId(r::ID), cfg, data, kani::any(), kani::any()).unwrap();
    assert!(caps.channels() > 0 && caps.channels() <= 8);
    assert!(caps.events() > 0 && caps.events() <= 32);
    assert!(caps.requests() <= 32);
    assert!(caps.width().is_power_of_two() && caps.depth() > 0 && caps.depth() <= 1024);
    assert_eq!(caps.channel_mask().count_ones(), u32::from(caps.channels()));
    if caps.requests() == 0 {
        assert_eq!(caps.request_mask(), 0);
    }
    let width: u8 = kani::any();
    let burst = caps.max_burst(width);
    assert!(burst <= 16);
    assert_eq!(burst == 0, !width.is_power_of_two() || width > caps.width());
}
#[kani::proof]
fn authorized_binding() {
    let cfg = r::Config(kani::any());
    let interrupt = kani::any();
    let request = kani::any();
    let caps = Capabilities::decode(AmbaId(r::ID), cfg, r::Data(3), interrupt, request).unwrap();
    let line = kani::any();
    let b = Binding {
        channel: kani::any(),
        event: kani::any(),
        request: Some(line),
    };
    if caps.check(b).is_ok() {
        assert!(b.channel < 8 && b.event < 32 && line < 32);
        if caps.nonsecure() {
            assert_ne!(interrupt & (1 << b.event), 0);
            assert_ne!(request & (1 << line), 0);
        }
    }
}
#[kani::proof]
fn debug_commands() {
    let id = kani::any::<u8>() & 7;
    let ns = kani::any();
    assert_eq!(
        go(id, ns).0,
        u32::from(id) << 24 | 0x00a0_0000 | u32::from(ns) << 17
    );
    assert_eq!(kill(Some(id)).0, 0x1_0001 | u32::from(id) << 8);
    assert_eq!(kill(None).0, 0x1_0000);
    let state: u32 = kani::any();
    if let Some(t) = Thread::decode(state) {
        assert_eq!(t as u32, state & 15);
    }
}
#[kani::proof]
#[kani::unwind(3)]
fn short_copy_size() {
    let caps =
        Capabilities::decode(AmbaId(0x0024_1330), r::Config(0), r::Data(15 << 20), 0, 0).unwrap();
    let encoding = Encoding {
        caps,
        binding: Binding {
            channel: 0,
            event: 0,
            request: None,
        },
        extended: false,
        quirks: Quirks::NONE,
    };
    let n = u32::from(kani::any::<u8>()) + 1;
    let t = dma::Transfer::Copy {
        source: Segment::new(BusAddr(0), n),
        destination: BusAddr(512),
    };
    let p = encoding.measure(t, 64).unwrap();
    assert!((24..=36).contains(&p.bytes));
    assert_eq!(p.read_high | p.write_high, 0);
    assert!(encoding.measure(t, p.bytes - 1).is_err());
}
