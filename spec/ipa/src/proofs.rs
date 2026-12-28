//! Wire invariants.
use crate::{
    Ip, MAX_TAG, Table,
    command::{Bank, Location, Lookup, Region, Update},
    nat::{Flow, size},
    rule::{self, Attributes, Pointer},
    stats,
    status::{Format, Opcode, Packet, Status},
};
use hw::BusAddr;
#[kani::proof]
fn local_and_system_bounds() {
    let r = Region {
        system: BusAddr(kani::any()),
        local: kani::any(),
        size: kani::any(),
    };
    if r.valid() {
        assert!(r.size != 0);
        assert!(r.system.0 + u64::from(r.size) > r.system.0);
        assert!(u32::from(r.local) + u32::from(r.size) <= 65536);
    }
}
#[kani::proof]
fn pointer_roundtrip() {
    let p = if kani::any() {
        Pointer::Local(kani::any())
    } else {
        Pointer::System(BusAddr(kani::any()))
    };
    if let Ok(w) = p.encode() {
        assert_eq!(Pointer::decode(w), Ok(p));
    }
}
#[kani::proof]
fn action_and_counter_do_not_overlap() {
    let t = if kani::any() {
        Table::Filter(Ip::V4)
    } else {
        Table::Route(Ip::V6)
    };
    let word: u64 = kani::any();
    if let Ok(a) = Attributes::decode(t, word) {
        assert_eq!(a.encode(word as u16), Ok(word));
        assert_eq!(a.counter & 63, (word >> 58) as u8);
        assert_eq!(a.counter >> 6, ((word >> 42) & 3) as u8);
        assert_eq!(a.id, ((word >> 48) & 1023) as u16);
    }
}
#[kani::proof]
fn sparse_offsets() {
    let m: u32 = kani::any();
    let id: u8 = kani::any();
    let n = stats::index(m, id);
    assert_eq!(n.map(|i| 8 * (i + 1)), rule::filter_offset(m, id));
    if let Some(i) = n {
        assert!(id < 32);
        assert!(i <= id as usize);
        assert!(i < m.count_ones() as usize);
    }
}
#[kani::proof]
fn nat_control() {
    let w: u64 = kani::any();
    let f = Flow::read(w);
    assert_eq!(f.word(), Some(w & !((1 << 30) - 1)));
}
#[kani::proof]
fn table_updates_fit_one_bank() {
    let l = Lookup {
        table: kani::any(),
        entries: kani::any(),
        collisions: kani::any(),
        base: Location::local(0),
        extra: Location::local(0),
    };
    let Ok(bank) = Bank::parse(kani::any()) else {
        return;
    };
    if let Ok(update) = Update::new(l, bank, kani::any(), kani::any(), kani::any()) {
        assert!(update.offset + 2 <= size(l, bank));
        assert!(update.offset.is_multiple_of(2));
    }
}
#[kani::proof]
fn tag_and_summary() {
    let src: u8 = kani::any();
    let dst: u8 = kani::any();
    let n = u16::from_le_bytes(kani::any());
    let tag: u64 = kani::any();
    if let Ok(p) = Packet::new(src, dst, n, Some(tag)) {
        assert!(tag <= MAX_TAG && src < 32 && dst < 32);
        let s = Status::Packet(Opcode::Packet, p);
        assert_eq!(s.tag(), Some((src, tag)));
        assert_eq!(s.length(dst), n);
        assert!(!s.deliver(dst));
    }
}
#[kani::proof]
fn record_span() {
    let dst: u8 = kani::any();
    let n: u16 = kani::any();
    let f = Format {
        endpoint: kani::any(),
        alignment: kani::any(),
        trailer: kani::any(),
    };
    let Ok(p) = Packet::new(0, dst, n, None) else {
        return;
    };
    if let Ok((used, total)) = f.span(Status::Packet(Opcode::Packet, p)) {
        assert_eq!(used, if dst == f.endpoint { usize::from(n) } else { 0 });
        assert!(used + 32 <= total);
        assert!(total <= 65576);
        assert!(used != 0 || total == 32);
    }
}
#[kani::proof]
fn counter_offsets() {
    let id: u8 = kani::any();
    if let Some(offset) = stats::Counter::offset(id) {
        assert_ne!(id, 0);
        assert_eq!(offset + 16, usize::from(id) * 16);
    } else {
        assert_eq!(id, 0);
    }
}
#[kani::proof]
fn v5_rule_header_is_canonical() {
    let t = if kani::any() {
        Table::Filter(Ip::V4)
    } else {
        Table::Route(Ip::V6)
    };
    let word: u64 = kani::any();
    if let Ok((a, close)) = rule::v5::decode(t, word) {
        assert_eq!(rule::v5::encode(a, close, word as u16), Ok(word));
        assert_eq!(a.priority, ((word >> 32) & 255) as u16);
        assert_eq!(a.id, ((word >> 42) & 1023) as u16);
        assert_eq!(close, word & (1 << 41) != 0);
        assert_eq!(word & (1 << 40), 0);
    }
}
#[kani::proof]
#[kani::unwind(5)]
fn v5_status_keeps_endpoints_and_tag() {
    let src: u8 = kani::any();
    let dst: u8 = kani::any();
    let n: u16 = kani::any();
    let tag: u64 = kani::any();
    if let Ok(p) = crate::status::v5::Packet::new(src, dst, n, Some(tag)) {
        assert!(tag < 1 << 36);
        let common = p.common();
        assert_eq!(common.is_ok(), src < 32 && dst < 32);
        if let Ok(c) = common {
            let s = Status::Packet(Opcode::Packet, c);
            assert_eq!(s.tag(), Some((src, tag)));
            assert_eq!(s.length(dst), n);
        }
    }
}
