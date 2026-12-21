//! Bounded protocol, relocation and vote invariants.

use crate::{
    Access, Bandwidth, Demand, Field, Opp, Policy, Revision, Status, Stream, Traffic, Work, cache,
    session::resolve,
};
use hw::{BusAddr, Segment};
use video::{Arena, Direction, Rate, Size, Span};

fn revision() -> Revision {
    match kani::any::<u8>() {
        0 => Revision::Ocean,
        1 => Revision::WaveA0,
        _ => Revision::Wave,
    }
}

#[kani::proof]
fn irq_clear_keeps_live_dma_state() {
    let raw: u32 = kani::any();
    let s = Status(raw);
    let rev = revision();
    let ack = s.ack(rev);
    assert_eq!(ack & 0x7c, 0);
    assert_eq!(ack & Status::PENDING, raw & Status::PENDING);
    assert_eq!(s.disable(rev), ack & !1);
    assert_eq!(s.idle(), raw & 0x18_0001 == 0);
    assert_eq!(s.check().is_ok(), raw & 0x67c == 0x50);
    if let Some(id) = s.overflow_id() {
        assert_eq!(u32::from(id), (raw >> 23) & 255);
        assert_ne!(raw & 0x600, 0);
    }
    if !matches!(rev, Revision::Ocean) {
        assert_eq!(ack & 0x60_0002, 0);
    }
}

#[kani::proof]
fn public_words_are_protected() {
    let i: u16 = kani::any();
    let mask: u32 = kani::any();
    let data: u32 = kani::any();
    let f = Field::Value(mask);
    let p = Field::address(Access::Both, mask);
    assert_eq!(f.check(i, data).is_ok(), data & mask == data);
    assert_eq!(p.check(i, data).is_ok(), data == 0);
    if matches!(i, 0 | 1 | 7 | 8) {
        assert!(f.validate(i).is_err());
    }
    if f.validate(2).is_ok() {
        assert_eq!(mask & Status::OWNED, 0);
    }
    if p.validate(i).is_ok() {
        assert!(i > 3 && i != 7 && i != 8 && mask.is_power_of_two());
    }
}

#[kani::proof]
fn relocation_never_truncates_or_escapes() {
    let base = BusAddr(kani::any());
    let len: u32 = kani::any();
    let s = Span::new(kani::any(), kani::any());
    let a: u32 = kani::any();
    if let Ok(area) = Arena::new(Segment::new(base, len))
        && let Ok(addr) = resolve(area, s, a)
    {
        assert_ne!(addr, 0);
        assert_ne!(s.len, 0);
        assert!(a.is_power_of_two());
        assert_eq!(addr & (a - 1), 0);
        assert_eq!(u64::from(addr), base.0 + u64::from(s.offset));
        let end = u64::from(addr) + u64::from(s.len);
        assert!(end <= base.0 + u64::from(len) && end <= 1 << 32);
    }
}

#[kani::proof]
fn image_mode_matches_revision() {
    let rev = revision();
    let stat: u32 = kani::any();
    let depth: u32 = kani::any();
    let mut image = [0u32; 10];
    image[2] = stat;
    image[3] = depth;
    if let Ok(w) = Work::parse(rev, &image) {
        assert_eq!(stat & Status::OWNED, 0);
        assert_eq!(u32::from(w.coding), (stat >> 21) & 3);
        let ocean = matches!(rev, Revision::Ocean);
        assert_eq!(w.direction == Direction::Decode, ocean || stat & 2 != 0);
        assert_eq!(
            w.high_depth,
            depth & (1 << if ocean { 17 } else { 21 }) != 0
        );
    }
}

#[kani::proof]
fn cache_stream_membership() {
    let i: u8 = kani::any();
    kani::assume(i < 128);
    let bit = 1u128 << i;
    assert_eq!(
        bit & cache::READ_DECODE != 0,
        matches!(i, 2 | 3 | 5 | 6 | 19..=26)
    );
    assert_eq!(
        bit & cache::READ_ENCODE != 0,
        matches!(i, 1 | 2 | 3 | 6 | 21 | 26)
    );
    assert_eq!(bit & cache::WRITE_DECODE != 0, i == 3);
}

#[kani::proof]
fn demand_weighting_uses_wide_arithmetic() {
    let s = Size {
        width: kani::any(),
        height: kani::any(),
    };
    let rate = Rate::new(60, 1).unwrap();
    let stream = Stream::new(s, rate);
    let work = Work {
        direction: Direction::Decode,
        high_depth: kani::any(),
        coding: 0,
    };
    let mut demand = Demand::default();
    let loads = demand.add(stream, work);
    assert_eq!(loads.is_ok(), s.width != 0 && s.height != 0);
    if loads.is_ok() {
        let p = u64::from(s.width) * u64::from(s.height) * 60 / 1024;
        assert_eq!(demand.loads()[0], p);
        assert_eq!(demand.loads()[1], p << u8::from(work.high_depth));
    }
}

#[kani::proof]
#[kani::unwind(6)]
fn clamped_frequency_and_traffic() {
    let rev = revision();
    let bw = Bandwidth {
        read: 7,
        write: 8,
        peak: 20,
    };
    let table = [Traffic::common(64000, bw)];
    let opp = [
        Opp {
            units: 8000,
            khz: 100_000,
        },
        Opp {
            units: 64000,
            khz: 200_000,
        },
    ];
    let policy = Policy::new(rev, &opp, &table, 80_000).unwrap();
    let s = Size {
        width: 1024,
        height: kani::any(),
    };
    let stream = Stream::new(s, Rate::new(1, 1).unwrap());
    let work = Work {
        direction: Direction::Decode,
        high_depth: kani::any(),
        coding: 0,
    };
    let mut demand = Demand::default();
    if demand.add(stream, work).is_ok() {
        let vote = policy.vote(demand);
        let high = match rev {
            Revision::Ocean => false,
            _ => work.high_depth,
        };
        let heavy = u32::from(s.height) << u32::from(high) > 8000;
        assert_eq!(vote.bandwidth.read, bw.read);
        assert_eq!(
            vote.khz,
            if heavy {
                rev.clock_limit().min(200_000)
            } else {
                100_000
            }
        );
    }
}

#[kani::proof]
#[kani::unwind(9)]
fn padding_query_preserves_the_allocation_and_signed_size() {
    use crate::{Access, security::request};
    use hw::{BusAddr, Segment};
    use video::{Arena, Span};
    let base: u32 = kani::any();
    let bytes: u32 = kani::any();
    let span = Span::new(kani::any(), kani::any());
    let access = match kani::any::<u8>() {
        0 => Access::Read,
        1 => Access::Write,
        _ => Access::Both,
    };
    if let Ok(area) = Arena::new(Segment::new(BusAddr(u64::from(base)), bytes)) {
        let valid = access != Access::Write
            && base != 0
            && span.len != 0
            && span.len <= i32::MAX as u32
            && u64::from(span.len) + u64::from(span.offset) <= u64::from(bytes);
        let result = request(area, access, span);
        assert_eq!(result.is_ok(), valid);
        if let Ok(r) = result {
            assert_eq!(r[0], 0x8200_211e);
            assert_eq!(r[1], u64::from(base));
            assert_eq!(r[2], u64::from(span.offset));
            assert_eq!(r[3], u64::from(span.len));
            assert_eq!(r[4] | r[5] | r[6] | r[7], 0);
        }
    }
}

#[kani::proof]
fn componentwise_decimal_bandwidth_conversion() {
    let bw = Bandwidth {
        read: kani::any(),
        write: kani::any(),
        peak: kani::any(),
    };
    let flow = bw.traffic();
    assert_eq!(flow.read, u64::from(bw.read) * 1000);
    assert_eq!(flow.write, u64::from(bw.write) * 1000);
    assert_eq!(flow.peak, u64::from(bw.peak) * 1000);
    assert_eq!(flow.rt, 0);
}
