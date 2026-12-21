//! Arithmetic contracts at the address and interrupt boundaries.
use crate::{
    Aperture, Direction, History, MsiRange, Region,
    wire::{ATU_BASE, ATU_SIZE, REGIONS, group},
};
use hw::BusAddr;

#[kani::proof]
fn aperture_uses_an_inclusive_non_wrapping_end() {
    let a = Aperture {
        base: kani::any(),
        size: kani::any(),
    };
    if let Some(last) = a.end() {
        assert!(a.size != 0 && last >= a.base);
        assert_eq!(last - a.base, a.size - 1);
        assert!(a.contains(Aperture {
            base: last,
            size: 1
        }));
    } else {
        assert!(a.size == 0 || a.base > u64::MAX - (a.size - 1));
    }
}

#[kani::proof]
fn translated_intervals_round_trip() {
    let r = Region {
        base: kani::any(),
        target: kani::any(),
        size: kani::any(),
    };
    let address = kani::any();
    let length = kani::any();
    if let Some(mapped) = r.translate(address, length) {
        assert!(length != 0);
        assert!(r.destination().contains(Aperture {
            base: mapped,
            size: length
        }));
        assert_eq!(r.inverse().translate(mapped, length), Some(address));
    }
}

#[kani::proof]
fn inbound_and_outbound_banks_never_alias() {
    let i: u8 = kani::any();
    let j: u8 = kani::any();
    if let (Some(a), Some(b)) = (Direction::Outbound.offset(i), Direction::Inbound.offset(j)) {
        assert!(a >= ATU_BASE && b >= ATU_BASE);
        assert!(a + ATU_SIZE <= b || b + ATU_SIZE <= a);
        assert!(b + ATU_SIZE <= ATU_BASE + REGIONS * ATU_SIZE * 2);
    }
}

#[kani::proof]
#[kani::unwind(34)]
fn allocation_is_aligned_and_disjoint() {
    let used: u32 = kani::any();
    let count: u8 = kani::any();
    if let Some(i) = group(used, count) {
        assert!(count.is_power_of_two() && count <= 32);
        assert!(i.is_multiple_of(count));
        assert!(i + count <= 32);
        let run = MsiRange {
            first: i,
            count,
            generation: 0,
            owner: crate::wire::Root {
                port: crate::Port::Single,
                viewport: 0,
            },
            issued: kani::any(),
            target: BusAddr(0),
        };
        assert_eq!(run.mask() & used, 0);
        assert_eq!(run.mask().count_ones(), u32::from(count));
    }
}

#[kani::proof]
fn vectors_stay_in_one_bank() {
    let first: u8 = kani::any();
    let count: u8 = kani::any();
    let i: u8 = kani::any();
    kani::assume(count.is_power_of_two() && count <= 32 && first.is_multiple_of(count));
    let run = MsiRange {
        first,
        count,
        generation: 0,
        owner: crate::wire::Root {
            port: crate::Port::Single,
            viewport: 0,
        },
        issued: kani::any(),
        target: BusAddr(kani::any()),
    };
    let issued: u64 = kani::any();
    assert_eq!(run.visible(issued) != 0, run.issued <= issued);
    assert_eq!(run.visible(issued) & !run.mask(), 0);
    if let Some(message) = run.message(i) {
        assert_eq!(message.data / 32, u32::from(run.bank()));
        assert!(message.data <= 255);
        assert_eq!(message.address, run.target.0);
        assert!(run.mask() & (1 << (message.data % 32)) != 0);
    } else {
        assert!(i >= count);
    }
}
#[kani::proof]
fn history_fields_do_not_leak() {
    let raw: u32 = kani::any();
    let entry = History::decode(raw);
    assert!(entry.substate < 8 && entry.dstate < 8 && entry.link.0 < 64);
    let recovered = (u32::from(entry.link.0) << 16)
        | (u32::from(entry.dstate) << 8)
        | u32::from(entry.substate);
    assert_eq!(recovered, raw & 0x003f_0707);
    assert!(!entry.link.stable() || entry.link.up());
}
