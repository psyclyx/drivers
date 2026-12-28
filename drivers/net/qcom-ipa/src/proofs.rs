//! Register fields, local address bounds and command argument proofs.
use crate::{
    Area, Detected, Limit, Partition, Pipe, Version,
    endpoint::{self, Aggregation, Header, Length},
    monitor::{Report, Value},
    regs,
    statistics::Plan,
    tables::Key,
    uc::Request,
};
use ipa::{Ip, Table};

#[kani::proof]
fn sram_bounds() {
    let part = Partition::new(Area::Modem, kani::any(), kani::any(), 0);
    let base: u16 = kani::any();
    let offset: u16 = kani::any();
    let size: u16 = kani::any();
    let at = part.address(base, offset, size);
    let start = u32::from(base) + u32::from(part.offset) + u32::from(offset);
    assert_eq!(
        at.is_some(),
        size != 0
            && u32::from(size) + u32::from(offset) <= u32::from(part.size)
            && start + u32::from(size) <= 65536
    );
    if let Some(addr) = at {
        assert_eq!(u32::from(addr), start);
    }
}
#[kani::proof]
fn disjoint_endpoints() {
    let flavor: u32 = kani::any();
    let shared: u32 = kani::any();
    let mapped: u32 = kani::any();
    if let Some(caps) = Detected::decode(kani::any(), flavor, shared, mapped) {
        assert!(caps.tx != 0 && caps.rx != 0);
        assert_eq!(caps.tx & caps.rx, 0);
        assert_eq!(caps.tx.count_ones(), (flavor >> 8) & 31);
        assert_eq!(caps.rx.count_ones(), (flavor >> 16) & 31);
        assert_eq!(caps.rx.trailing_zeros(), (flavor >> 24) & 15);
        assert!(caps.bytes != 0 && caps.bytes + u32::from(caps.base) <= mapped.min(65536));
        let id: u8 = kani::any();
        assert!(!caps.supports(id, true) || !caps.supports(id, false));
    }
}
#[kani::proof]
fn disjoint_endpoints_v5() {
    let flavor: u32 = kani::any();
    let shared: u32 = kani::any();
    let mapped: u32 = kani::any();
    if let Some(caps) = Detected::decode_v5(kani::any(), flavor, shared, mapped) {
        let receive = u64::from(caps.rx) | u64::from(caps.rx_high) << 32;
        assert!(caps.tx != 0 && receive != 0);
        assert_eq!(u64::from(caps.tx) & receive, 0);
        assert_eq!(caps.tx.count_ones(), (flavor >> 8) & 255);
        assert_eq!(receive.count_ones(), (flavor >> 16) & 255);
        assert_eq!(receive.trailing_zeros(), flavor >> 24);
        assert!(receive >> regs::v5::PIPES == 0);
        assert!(caps.bytes != 0 && caps.bytes + u32::from(caps.base) <= mapped.min(65536));
        let id: u8 = kani::any();
        assert!(!caps.supports(id, true) || !caps.supports(id, false));
        assert!(!caps.supports(id, true) && !caps.supports(id, false) || id < regs::v5::PIPES);
    }
}
/// Every endpoint register of either generation is inside the aperture and
/// belongs to one endpoint.
#[kani::proof]
fn endpoint_registers() {
    let version = if kani::any() {
        Version::V5_5
    } else {
        Version::V4_11
    };
    let row = version.row();
    let id: u8 = kani::any();
    let other: u8 = kani::any();
    kani::assume(id < version.endpoints() && other < version.endpoints());
    let first = row.endpoint(row.ENDP_INIT_CTRL, id).offset;
    let last = row.endpoint(row.ENDP_STATUS, id).offset;
    assert!(first < last && last + 4 <= version.aperture());
    if other > id {
        assert!(last < row.endpoint(row.ENDP_INIT_CTRL, other).offset);
    }
}
#[kani::proof]
fn endpoint_bits() {
    let id: u8 = kani::any();
    kani::assume(id < regs::v5::PIPES);
    let pipe = Pipe::remote(id, 0, 1, false);
    assert_eq!(pipe.wide(), 1 << id);
    assert_eq!(pipe.bit(), pipe.wide() as u32);
}
#[kani::proof]
fn filter_offsets() {
    let mask: u32 = kani::any();
    let index: u8 = kani::any();
    let key = Key {
        table: Table::Filter(Ip::V4),
        index,
        hashed: kani::any(),
    };
    if let Ok(offset) = key.offset(mask, 0) {
        assert!(index < 32 && mask & (1 << index) != 0);
        assert!(offset >= 8 && u32::from(offset) <= mask.count_ones() * 8);
        assert_eq!(offset & 7, 0);
    }
}
#[kani::proof]
fn route_offsets() {
    let slots: u8 = kani::any();
    let index: u8 = kani::any();
    let key = Key {
        table: Table::Route(Ip::V6),
        index,
        hashed: kani::any(),
    };
    if let Ok(offset) = key.offset(0, slots) {
        assert!(slots <= 32 && index < slots);
        assert_eq!(offset, 8 * u16::from(index));
    }
}
#[kani::proof]
fn header_offsets() {
    let offset: u8 = kani::any();
    let length: u8 = kani::any();
    let h = Header {
        length,
        metadata: Some(offset),
        packet: Some(offset),
        size: Some(Length::Total(offset)),
        constant: kani::any(),
        alignment: kani::any(),
        ..Header::NONE
    };
    if let Ok([a, b]) = h.words() {
        assert!(u16::from(offset) + 2 <= u16::from(length));
        assert_eq!(a & 63 | ((a >> 22) & 0xc0), u32::from(length));
        assert_eq!(((a >> 7) & 63) | ((a >> 24) & 0xc0), u32::from(offset));
        assert_eq!(((a >> 20) & 63) | ((b >> 12) & 0xc0), u32::from(offset));
        assert_eq!(((a >> 13) & 63) | ((b >> 14) & 0xc0), u32::from(h.constant));
        assert_eq!(((b >> 4) & 63) | ((b >> 10) & 0xc0), u32::from(offset));
        assert_eq!((b >> 10) & 15, u32::from(h.alignment));
    }
}
#[kani::proof]
fn timer_quantization() {
    let us: u32 = kani::any();
    let result = endpoint::timer(us);
    assert_eq!(result.is_some(), us < 31500);
    if let Some((ticks, slow)) = result {
        assert!(ticks < 32);
        assert_eq!(ticks == 0, us == 0);
        assert_eq!(slow, us >= 3150);
        let unit = if slow { 1000 } else { 100 };
        let actual = u32::from(ticks) * unit;
        assert!(actual.abs_diff(us) < unit);
        if us >= 100 {
            assert!(actual.abs_diff(us) <= unit / 2);
        }
    }
}
#[kani::proof]
fn soft_aggregate() {
    let capacity: u16 = kani::any();
    let reserve: u16 = kani::any();
    if let Ok(policy) = Aggregation::receive(capacity, Some(reserve), 0) {
        let word = regs::Aggr(policy.word().unwrap());
        assert_eq!(word.get(regs::Aggr::HARD), 0);
        assert!(reserve > 0);
        let minimum = word.get(regs::Aggr::LIMIT) * 1024 + u32::from(reserve);
        assert_eq!(policy.capacity().map(u32::from), Some(minimum));
        assert!(minimum <= u32::from(capacity) && u32::from(capacity) - minimum < 1024);
    }
}
#[kani::proof]
fn resource_encoding() {
    let limit = Limit {
        min: kani::any(),
        max: kani::any(),
    };
    if let Some(word) = limit.word() {
        assert!(limit.min <= limit.max);
        assert_eq!(word & 63, u32::from(limit.min));
        assert_eq!((word >> 8) & 63, u32::from(limit.max));
        assert_eq!(word & !0x3f3f, 0);
    }
}
#[kani::proof]
fn quota_size() {
    let mask: u32 = kani::any();
    let plan = Plan::Quota(mask);
    if let Ok((start, size)) = plan.transfer() {
        assert_eq!(start, 0);
        assert!(mask != 0 && size <= 768);
        assert_eq!(usize::from(size), plan.bytes());
    }
}
#[kani::proof]
fn uc_channel_arguments() {
    let channel: u8 = kani::any();
    let ee: u8 = kani::any();
    let pipe = Pipe::remote(kani::any(), channel, ee, true);
    let actions: u8 = kani::any();
    let samples: u8 = kani::any();
    let empty = Request::empty(pipe);
    let add = Request::add(pipe, actions, samples);
    assert_eq!(empty.argument as u8, ee);
    assert_eq!(empty.argument >> 8, u64::from(channel));
    assert_eq!(add.argument as u8, channel);
    assert_eq!((add.argument >> 8) as u8, ee);
    assert_eq!((add.argument >> 16) as u8, actions);
    assert_eq!(add.argument >> 24, u64::from(samples));
}
#[kani::proof]
#[kani::unwind(17)]
fn firmware_events() {
    let bytes: [u8; 16] = kani::any();
    let report = Report::read(&bytes);
    assert_eq!(report.protocol, bytes[0]);
    let raw = match report.value {
        Value::Bandwidth(_, x) => {
            assert_eq!(bytes[2], 0);
            x
        }
        Value::Quota(_, x) => {
            assert_eq!(bytes[2], 1);
            x
        }
        Value::Blocked(ch, ee, x) | Value::Recovered(ch, ee, x) => {
            assert_eq!(ch, bytes[4]);
            assert_eq!(ee, bytes[5]);
            assert!(bytes[2] == 2 || bytes[2] == 3);
            x
        }
        Value::Other(op, _, x) => {
            assert!(op > 3);
            assert_eq!(op, bytes[2]);
            x
        }
    };
    assert_eq!(raw as u8, bytes[8]);
    assert_eq!((raw >> 56) as u8, bytes[15]);
}

#[kani::proof]
fn independent_smp2p_signal_words() {
    use crate::modem::signals::{Clock, Lines};
    let lines = Lines {
        valid: kani::any(),
        ready: kani::any(),
        enabled: kani::any(),
        query: kani::any(),
    };
    if let Ok(mut clock) = Clock::new(lines) {
        let edges: u32 = kani::any();
        clock.latch(edges);
        assert_eq!(clock.other(), edges & !lines.mask());
        assert_eq!(clock.other(), 0);
        assert_eq!((lines.valid | lines.enabled).count_ones(), 2);
        assert_eq!(lines.mask().count_ones(), 1 + u32::from(lines.ready != 0));
        assert_eq!(lines.query & lines.ready, 0);
    }
}
