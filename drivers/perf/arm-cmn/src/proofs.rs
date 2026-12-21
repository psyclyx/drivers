//! Child and node bounds, selector packing, counter carry and watchpoints.
use crate::{Config, Direction, Event, Selector, Watchpoint, allocation, mesh, regs, wire};
#[kani::proof]
fn aperture() {
    let base: u32 = kani::any();
    let bytes: u32 = kani::any();
    let c = Config { bytes, root: 0 };
    if mesh::frame(c, base) {
        assert!(base <= 0x3fff_ffff && base % 16384 == 0);
        assert!(base + 0x3fff < bytes);
        assert!(base + 2 * regs::DTM_OFFSET + regs::DTM_PMEVCNT.offset as u32 + 8 <= bytes);
    }
    let a: u16 = kani::any();
    let n: u16 = kani::any();
    if n != 0 && mesh::valid_table(a, n) {
        assert!(a % 8 == 0);
        assert!(u32::from(a) + 8 * u32::from(n) <= arm_ci::SIZE);
    }
}
#[kani::proof]
fn split() {
    let id: u16 = kani::any();
    let ports: u8 = kani::any();
    let single: bool = kani::any();
    let (p, d) = wire::endpoint(id, ports, single);
    assert!(p < 8 && d < 4);
    let shift = if !single && ports > 3 { 1 } else { 2 };
    assert_eq!((p << shift) + d, id as u8 & if single { 31 } else { 7 });
    let multi: bool = kani::any();
    if let Some(mux) = wire::input(p, d, multi) {
        assert!(mux >= 0x10 && mux <= 0x6c);
        assert_eq!(mux & 15, d * 4);
        if multi {
            assert!(mux <= 0x2c);
        }
    } else {
        assert!(p >= 6);
    }
}
#[kani::proof]
fn routing() {
    let [lane, source, global] = kani::any::<[u8; 3]>();
    if let Some(v) = wire::pairing(lane, source, global) {
        assert!(lane < 4 && global < 8);
        assert_eq!(v & 0xff, 16 << lane);
        assert_eq!((v >> (16 + lane * 4)) & 15, u64::from(global));
        assert_eq!((v >> (32 + lane * 8)) as u8, source);
        let counter = regs::global(0, global).offset;
        assert!(counter >= 0x2000 && counter < 0x2040 && counter % 16 < 8 && counter % 4 == 0);
    } else {
        assert!(lane >= 4 || global >= 8);
    }
}
#[kani::proof]
fn overflow() {
    let previous = u64::from(kani::any::<u16>());
    let change: u64 = kani::any();
    kani::assume(change < (1 << 48) - 65536);
    let value = previous + change;
    let upper = regs::COUNTER_INIT.wrapping_add((value >> 16) as u32);
    let delta = (value & 65535).wrapping_sub(previous);
    assert_eq!(wire::carries(upper).wrapping_add(delta), change);
    let raw = (regs::CC_INIT + change) & ((1 << 40) - 1);
    assert_eq!(wire::cycles(raw), change & ((1 << 40) - 1));
}
#[kani::proof]
fn xp() {
    let [i, c, n] = kani::any::<[u8; 3]>();
    if let Some(s) = Selector::crosspoint(i, c, n) {
        assert!(s.valid());
        assert_eq!(s.event & 3, n);
        assert_eq!((s.event >> 2) & 7, i);
        assert_eq!(s.event >> 5, c);
    } else {
        assert!(i >= 8 || c >= 8 || n == 0 || n >= 4);
    }
}
#[kani::proof]
fn comparator() {
    let wp = Watchpoint {
        direction: if kani::any() {
            Direction::Up
        } else {
            Direction::Down
        },
        port: kani::any(),
        channel: kani::any(),
        second: kani::any(),
        combine: kani::any(),
        exclusive: kani::any(),
        value: 0,
        mask: 0,
    };
    assert!(wp.index() < 4);
    if let Some(cfg) = wp.config() {
        assert_eq!(cfg & 1 | ((cfg >> 16) & 6), u32::from(wp.port));
        assert_eq!((cfg >> 1) & 7, u32::from(wp.channel));
        assert_eq!(cfg & (1 << 9) != 0, wp.combine != 0 && !wp.second);
    } else {
        assert!(wp.combine >= 16 || wp.port >= 6 || wp.channel >= 8);
    }
    let peer = Watchpoint {
        second: !wp.second,
        combine: kani::any(),
        ..wp
    };
    let a = Event::Watch {
        watch: wp,
        node: None,
    };
    let b = Event::Watch {
        watch: peer,
        node: None,
    };
    assert!(!allocation::compatible(a, a, true));
    assert_eq!(
        allocation::compatible(a, b, true),
        wp.combine == peer.combine
    );
}
#[kani::proof]
fn perf_fields() {
    let cfg: u64 = kani::any();
    if let Ok(e) = Event::parse([cfg, 0, 0]) {
        match e {
            Event::Node { selector, node } => {
                assert_eq!(selector.kind.code(), cfg as u16);
                assert_eq!((cfg >> 16) & 2047, u64::from(selector.event));
                assert_eq!(selector.occupancy as u64, (cfg >> 27) & 15);
                assert_eq!(node.is_some(), cfg & (1 << 31) != 0);
                assert!(selector.valid());
            }
            Event::Watch { watch, .. } => {
                assert_eq!(cfg as u16, 0x7770);
                assert!(watch.config().is_some());
            }
            Event::Cycles(_) => assert_eq!(cfg, 3),
        }
    }
}
