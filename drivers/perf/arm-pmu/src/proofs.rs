//! Check ownership, bias, selectors and the complete direct register map.
use crate::{
    Detected, Event, Filter, Unit, Width,
    regs::{CPU_CYCLES, pmevcntr, pmevtyper},
    wire::event_bitmap,
};
fn caps(n: u8, long: bool, cycle: bool) -> Detected {
    Detected {
        unit: Unit::Core,
        version: if long { 6 } else { 4 },
        counters: n,
        cycle,
        long,
        common: 0,
        extended: 0,
        pmmir: 0,
        activity: 0,
        implementer: 0,
        id: 0,
    }
}
#[kani::proof]
fn disjoint() {
    let d = caps(kani::any(), kani::any(), kani::any());
    let used: u32 = kani::any();
    let event = Event {
        width: if kani::any() {
            Width::Long
        } else {
            Width::Native
        },
        ..Event::raw(kani::any())
    };
    let avoid: bool = kani::any();
    if let Ok(l) = d.allocate(used, event, avoid) {
        assert!(l.bits() != 0);
        assert_eq!(l.bits() & used, 0);
        assert_eq!(l.bits() & !d.mask(), 0);
        if l.index() == 31 {
            assert!(d.cycle && !avoid && event.code == CPU_CYCLES);
        } else {
            assert!(l.index() < d.counters);
        }
        if l.paired() {
            assert_eq!(l.low() % 2, 0);
            assert_eq!(l.index(), l.low() + 1);
            assert!(l.index() < 31);
        }
        if event.width == Width::Long {
            assert_eq!(l.mask(), u64::MAX);
        }
    }
}
#[kani::proof]
fn counts() {
    let wide: bool = kani::any();
    let event = Event {
        width: if kani::any() {
            Width::Short
        } else {
            Width::Native
        },
        ..Event::raw(1)
    };
    let l = caps(1, wide, false).allocate(0, event, false).unwrap();
    let previous: u64 = kani::any();
    let delta: u64 = kani::any();
    let raw = l.encode(previous.wrapping_add(delta));
    assert_eq!(l.delta(raw, l.encode(previous)), delta & l.mask());
    if !wide {
        assert_eq!(raw >> 32, 0);
    }
    if wide && event.width == Width::Short {
        assert_eq!(raw >> 32, u64::from(u32::MAX));
    }
}
#[kani::proof]
fn mapping() {
    let i: u8 = kani::any();
    if i >= 31 {
        assert!(pmevcntr(i).is_none());
        assert!(pmevtyper(i).is_none());
    } else {
        assert_eq!(pmevcntr(i).unwrap().encoding(), 0xdf40 + u16::from(i));
        assert_eq!(pmevtyper(i).unwrap().encoding(), 0xdf60 + u16::from(i));
    }
    let words: [u64; 2] = kani::any();
    let lo = event_bitmap(words, false);
    let hi = event_bitmap(words, true);
    assert_eq!(lo as u32, words[0] as u32);
    assert_eq!(lo >> 32, u64::from(words[1] as u32));
    assert_eq!(hi as u32, (words[0] >> 32) as u32);
    assert_eq!(hi >> 32, words[1] >> 32);
}
#[kani::proof]
fn selectors() {
    let e = Event {
        filter: Filter {
            user: kani::any(),
            kernel: kani::any(),
            hypervisor: kani::any(),
        },
        threshold: kani::any::<u16>() & 4095,
        control: kani::any::<u8>() & 7,
        ..Event::raw(kani::any())
    };
    let value = e.selector(Unit::Core);
    assert_eq!(value as u16, e.code);
    assert_eq!((value >> 32) & 4095, u64::from(e.threshold));
    assert_eq!(value >> 61, u64::from(e.control));
    assert_eq!(value & (1 << 31) == 0, e.filter.kernel);
    assert_eq!(value & (1 << 30) == 0, e.filter.user);
    assert_eq!(value & (1 << 27) != 0, e.filter.hypervisor);
    assert_eq!(e.selector(Unit::Dsu), u64::from(e.code));
}
