//! Resource masks and channel instruction bounds.
use crate::{
    Binding, Capabilities, Quirks, Result, Thread, Unsupported, regs as r,
    wire::{Burst, Encoding, Writer, go, kill, nest},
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
fn memory(id: u32, width: u8) -> Encoding {
    let data = r::Data(15 << 20 | width.trailing_zeros());
    Encoding {
        caps: Capabilities::decode(AmbaId(id), r::Config(0), data, 0, 0).unwrap(),
        binding: Binding {
            channel: 0,
            event: 0,
            request: None,
        },
        extended: false,
        quirks: Quirks::NONE,
    }
}

/// A copy uses the widest beat of the bus that divides both addresses and
/// the length, whatever they are.
#[kani::proof]
#[kani::unwind(9)]
fn copy_beat() {
    let (source, destination, len) = (kani::any(), kani::any(), kani::any());
    let all = source | destination | u64::from(len);
    for shift in 0..8 {
        let e = memory(r::ID, 1 << shift);
        let beat = e.beat(Segment::new(BusAddr(source), len), BusAddr(destination));
        assert!(beat.is_power_of_two() && beat <= e.caps.width());
        assert_eq!(all & u64::from(beat - 1), 0);
        assert!(beat == e.caps.width() || all & u64::from(beat) != 0);
    }
}

/// The beat of a copy that is aligned to the bus, by `copy_beat`. A known
/// width keeps an unknown divisor out of the proof below.
fn bus_beat(e: Encoding, source: Segment, destination: BusAddr) -> u8 {
    let all = source.addr.0 | destination.0 | u64::from(source.len);
    assert_eq!(all & u64::from(e.caps.width() - 1), 0);
    e.caps.width()
}

/// Stands in for the loops of 256 passes, and so shows that a short copy
/// uses neither. Without it their bodies are explored all the same.
fn no_nest(_: Burst, _: &mut Writer<impl FnMut(usize, &[u8])>, _: Encoding, _: u32) -> Result<u32> {
    unreachable!()
}
fn no_full(_: Burst, _: &mut Writer<impl FnMut(usize, &[u8])>, _: Encoding, _: u32) -> Result<()> {
    unreachable!()
}

/// Every copy of up to 256 beats has a program of exactly this size in any
/// slot that has room for it, and none in a smaller one. Here with one
/// barrier variant on a narrow bus, next with the other one on a wide bus.
#[kani::proof]
#[kani::unwind(3)]
#[kani::stub(Encoding::beat, bus_beat)]
#[kani::stub(Burst::nested, no_nest)]
#[kani::stub(Burst::full, no_full)]
fn short_copy_size_narrow() {
    short_copy(memory(0x0024_1330, 1), 2);
}

#[kani::proof]
#[kani::unwind(3)]
#[kani::stub(Encoding::beat, bus_beat)]
#[kani::stub(Burst::nested, no_nest)]
#[kani::stub(Burst::full, no_full)]
fn short_copy_size_wide() {
    short_copy(memory(0x0004_1330, 8), 4);
}

fn short_copy(e: Encoding, encode: usize) {
    let beats = u32::from(kani::any::<u8>()) + 1;
    let t = dma::Transfer::Copy {
        source: Segment::new(BusAddr(0), beats * u32::from(e.caps.width())),
        destination: BusAddr(4096),
    };
    // Two addresses, a control word and a burst, in a loop if there are more,
    // the same for the beats left, the signal and the end.
    let bursts = match beats / 16 {
        0 => 0,
        1 => 6 + encode,
        _ => 6 + 2 + encode + 2,
    };
    let left = if beats % 16 == 0 { 0 } else { 6 + encode };
    let size = 12 + bursts + left + 3 + 1;
    let room = kani::any();
    match e.measure(t, room) {
        Ok(p) => {
            assert!(p.bytes == size && size <= room);
            assert_eq!(p.read_high | p.write_high, 0);
        }
        Err(e) => assert!(e == Unsupported::Capacity.into() && room < size),
    }
}

/// One pair of loops of a long copy, for any number of bursts left: it moves
/// some and no more than there are, and leaves less than one pass of the
/// outer loop unless the jump reaches no further.
#[kani::proof]
fn long_copy_step() {
    let n: u32 = kani::any();
    kani::assume(n >= 512);
    let (outer, unroll) = nest(n);
    assert!((1..=256).contains(&outer) && (1..=35).contains(&unroll));
    let pass = outer * 256;
    assert!(pass * unroll <= n);
    assert!(unroll == 35 || n - pass * unroll < pass);
}
