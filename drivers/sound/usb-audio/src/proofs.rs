//! Kani bounded proofs for the pure functions (run with
//! `scripts/kani.sh -p halos-usb-audio`).
//!
//! Symbolic widths are bounded with `kani::assume` before any arithmetic
//! and every harness with a loop carries an explicit unwind bound.

use usb::wire::ch9::{DescriptorHeader, EndpointDescriptor, Speed};

use crate::clock::{Action, Answer, ClockEntity, ClockGraph, Walk, WalkPolicy};
use crate::format::{
    PcmFormats, RawEndpoint, UsbId, datainterval, select_sync, syncinterval, type_i_formats,
};
use crate::packet::{MAX_FRAME_BYTES, MAX_PACKET_BYTES, MAX_RATE, PacketSizer, SizerParams};
use crate::stream::Fifo;
use crate::wire::Uac;
use crate::wire::ac::{ClockMultiplier, ClockSelector, ClockSource, HeaderV1, MAX_PINS};
use crate::wire::feedback::{decode, full_speed_rate, high_speed_rate};
use crate::wire::request::{ClassRequest, Target, v2_get_cur, v2_get_range, v2_set_cur};
use crate::wire::stream::{RateRange, rates_v1, rates_v2};

fn any_speed() -> Speed {
    if kani::any() {
        Speed::Full
    } else {
        Speed::High
    }
}

/// Bounded sizing parameters: what `snd_usb_endpoint_set_params` can be
/// handed.
fn any_params() -> SizerParams {
    let rate: u32 = kani::any();
    let datainterval: u8 = kani::any();
    let maxpacksize: u32 = kani::any();
    let frame_bytes: u32 = kani::any();
    kani::assume(rate >= 1 && rate <= MAX_RATE);
    kani::assume(datainterval <= 3);
    kani::assume(maxpacksize <= MAX_PACKET_BYTES);
    kani::assume(frame_bytes >= 1 && frame_bytes <= MAX_FRAME_BYTES);
    let speed = any_speed();
    SizerParams {
        speed,
        rate,
        datainterval: if speed == Speed::Full {
            0
        } else {
            datainterval
        },
        maxpacksize,
        frame_bytes,
        fill_max: kani::any(),
        synced: kani::any(),
    }
}

/// The Q16.16 conversions are Linux's formulas without overflow over the
/// whole accepted rate range.
#[kani::proof]
fn q16_rates_no_overflow() {
    let rate: u32 = kani::any();
    kani::assume(rate <= MAX_RATE);
    assert_eq!(full_speed_rate(rate), ((rate << 13) + 62) / 125);
    assert_eq!(high_speed_rate(rate), ((rate << 10) + 62) / 125);
    assert!(full_speed_rate(rate) < 1 << 26);
}

/// Feedback decode keeps 24 or 28 bits and never yields zero.
#[kani::proof]
fn feedback_decode_total() {
    let b: [u8; 4] = kani::any();
    let len: u32 = kani::any();
    if let Some(f) = decode(b, len) {
        assert!(len >= 3 && f != 0);
        assert!(f < if len == 3 { 1 << 24 } else { 1 << 28 });
    }
}

/// `snd_usb_endpoint_set_params` never overflows, and accepted
/// parameters give packets that fit wMaxPacketSize.
#[kani::proof]
fn sizer_new_sound() {
    let p = any_params();
    if let Ok(s) = PacketSizer::new(p) {
        assert!(s.packsize[0] <= s.packsize[1]);
        assert!(s.packsize[1] * p.frame_bytes <= p.maxpacksize);
        assert!(s.maxframesize * p.frame_bytes <= p.maxpacksize);
        assert!(s.sample_rem < s.pps);
        assert!(s.freqn <= s.freqmax || s.maxframesize < s.packsize[1] + 1);
        assert!(s.curpacksize <= MAX_PACKET_BYTES);
    }
}

/// One step of either accumulator from any reachable phase, with any
/// accepted feedback, never overflows and never exceeds wMaxPacketSize;
/// the unsynced accumulator stays below `pps`.
#[kani::proof]
fn sizer_step_bounded() {
    let p = any_params();
    let Ok(mut s) = PacketSizer::new(p) else {
        return;
    };
    let phase: u32 = kani::any();
    let accum: u32 = kani::any();
    let freqm: u32 = kani::any();
    kani::assume(phase <= 0xffff_ffff);
    kani::assume(accum < s.pps);
    kani::assume(freqm >= s.freqn - s.freqn / 8 && freqm <= s.freqmax);
    s.phase = phase;
    s.sample_accum = accum;
    s.freqm = freqm;
    let avail: u32 = kani::any();
    if let Some(f) = s.next_frames(avail) {
        assert!(f <= avail || s.fill_max);
        assert!(f * p.frame_bytes <= p.maxpacksize);
        assert!(s.sample_accum < s.pps);
    }
}

/// `snd_usb_handle_sync_urb`'s explicit case: any decoded value, from any
/// detection state, leaves `freqm` inside the accepted window and never
/// overflows (the shift loops are bounded).
#[kani::proof]
#[kani::unwind(34)]
fn feedback_window_kept() {
    let p = any_params();
    let Ok(mut s) = PacketSizer::new(p) else {
        return;
    };
    let shift: i8 = kani::any();
    kani::assume(shift >= -31 && shift <= 31);
    s.freqshift = if kani::any() { Some(shift) } else { None };
    let f: u32 = kani::any();
    kani::assume(f < 1 << 28);
    let before = s.freqm;
    let took = s.feedback(f);
    if took {
        assert!(s.freqm >= s.freqn - s.freqn / 8 && s.freqm <= s.freqmax);
    } else {
        assert_eq!(s.freqm, before);
    }
}

fn check_range(res: u32) {
    let r = RateRange {
        min: kani::any(),
        max: kani::any(),
        res,
    };
    let n = r.count();
    let x: u32 = kani::any();
    let _ = r.contains(x);
    if n > 0 {
        assert!(r.contains(r.last()));
        assert!(r.contains(r.min));
        assert!(r.last() <= r.max);
    }
}

/// Sub-range arithmetic is total and `last()` is a member, for a single
/// rate, a continuous step and two power-of-two steps (symbolic
/// bounds and probe; a symbolic divisor makes CBMC bit-blast a 32-bit
/// division, so arbitrary steps are the proptests' `rates_v2_matches_linux_loop`).
#[kani::proof]
fn rate_range_total() {
    check_range(0);
    check_range(1);
    check_range(8);
    check_range(1024);
}

/// The UAC1 rate table parser is total on a short descriptor.
#[kani::proof]
#[kani::unwind(6)]
fn rates_v1_total() {
    let b: [u8; 16] = kani::any();
    let off: usize = kani::any();
    kani::assume(off <= 12);
    if let Some(s) = rates_v1(&b[..], off) {
        assert!(!s.is_empty());
        assert!(s.continuous || s.min() <= s.max());
    }
}

/// The UAC2 range-block parser is total and capped on a one-sub-range
/// reply of any length with any count and bounds (the step is fixed at
/// 1024 for the reason given at `rate_range_total`).
#[kani::proof]
#[kani::unwind(2)]
fn rates_v2_total() {
    let mut b: [u8; 14] = kani::any();
    b[10..14].copy_from_slice(&1024u32.to_le_bytes());
    let len: usize = kani::any();
    kani::assume(len <= 14);
    let s = rates_v2(&b[..], len);
    assert!(s.count() <= crate::wire::stream::MAX_NR_RATES);
}

/// Clock entity and header parsers are total and respect their lengths.
#[kani::proof]
#[kani::unwind(9)]
fn ac_parsers_total() {
    let b: [u8; 14] = kani::any();
    let n: usize = kani::any();
    kani::assume(n <= 14);
    let v = &b[..n];
    if let Some(s) = ClockSelector::parse(v) {
        assert!(7 + usize::from(s.nr_in_pins) <= n);
        let pin: u8 = kani::any();
        if let Some(src) = s.source(pin) {
            assert!(pin >= 1 && usize::from(pin) <= MAX_PINS);
            assert_eq!(src, b[4 + usize::from(pin)]);
        }
    }
    if let Some(h) = HeaderV1::parse(v) {
        assert!(8 + usize::from(h.in_collection) <= n);
    }
    if let Some(c) = ClockSource::parse(v) {
        assert_eq!(ClockSource::parse(&c.to_bytes()), Some(c));
    }
    if let Some(m) = ClockMultiplier::parse(v) {
        assert_eq!(ClockMultiplier::parse(&m.to_bytes()), Some(m));
    }
}

/// Every UAC2 entity request decodes back to its fields.
#[kani::proof]
fn requests_roundtrip() {
    let ctrl_if: u8 = kani::any();
    let entity: u8 = kani::any();
    let cs: u8 = kani::any();
    let len: u16 = kani::any();
    for (s, is_in) in [
        (v2_get_cur(ctrl_if, entity, cs, len), true),
        (v2_set_cur(ctrl_if, entity, cs, len), false),
        (v2_get_range(ctrl_if, entity, cs, len), true),
    ] {
        let d = ClassRequest::decode(s).unwrap();
        assert_eq!(
            d.target,
            Target::Entity {
                interface: ctrl_if,
                entity
            }
        );
        assert_eq!((d.is_in, d.control, d.length), (is_in, cs, len));
    }
}

/// `parse_audio_format_i_type` is total and maps PCM slot sizes as Linux.
#[kani::proof]
fn type_i_formats_total() {
    let format: u32 = kani::any();
    let sb: u8 = kani::any();
    let sw: u8 = kani::any();
    let v1: bool = kani::any();
    let uac = if v1 { Uac::V1 } else { Uac::V2 };
    let (f, raw) = type_i_formats(uac, format, sb, sw, UsbId::new(kani::any(), kani::any()));
    if uac == Uac::V1 && format == 1 && sb == 2 && sw != 24 {
        assert!(f.contains(PcmFormats::S16_LE));
    }
    if raw {
        assert!(f.contains(PcmFormats::SPECIAL));
    }
}

/// Interval decisions stay in their ranges.
#[kani::proof]
fn intervals_bounded() {
    let speed = any_speed();
    let b: u8 = kani::any();
    assert!(datainterval(speed, b) <= 3);
    let s = syncinterval(speed, kani::any(), kani::any(), b);
    assert!(s <= 15);
}

/// The generic sync-endpoint selection is total and only returns an
/// isochronous second endpoint.
#[kani::proof]
fn select_sync_total() {
    let d = EndpointDescriptor {
        address: kani::any(),
        attributes: kani::any(),
        max_packet_size: kani::any(),
        interval: kani::any(),
    };
    let s = EndpointDescriptor {
        address: kani::any(),
        attributes: kani::any(),
        max_packet_size: kani::any(),
        interval: kani::any(),
    };
    let rd = RawEndpoint {
        length: kani::any(),
        refresh: kani::any(),
        synch_address: kani::any(),
    };
    let rs = RawEndpoint {
        length: kani::any(),
        refresh: kani::any(),
        synch_address: kani::any(),
    };
    if let Ok(Some(info)) = select_sync((&d, rd), Some((&s, rs)), any_speed()) {
        assert_eq!(info.attributes & 3, 1);
        assert_eq!(info.endpoint, s.address);
    }
}

/// The in-flight FIFO is a bounded queue: length tracks pushes and pops,
/// and items come out in order.
#[kani::proof]
#[kani::unwind(5)]
fn fifo_in_order() {
    let mut f: Fifo<u8, 3> = Fifo::new(0);
    let a: u8 = kani::any();
    let b: u8 = kani::any();
    assert!(f.push(a));
    assert!(f.push(b));
    let _ = f.pop();
    let c: u8 = kani::any();
    assert!(f.push(c));
    assert!(f.push(a));
    assert!(!f.push(b));
    assert_eq!(f.pop(), Some(b));
    assert_eq!(f.pop(), Some(c));
    assert_eq!(f.pop(), Some(a));
    assert_eq!(f.pop(), None);
}

fn any_entity(id_bound: u8) -> ClockEntity {
    let id: u8 = kani::any();
    kani::assume(id < id_bound);
    let ctl: u8 = kani::any();
    match kani::any::<u8>() % 3 {
        0 => ClockEntity::Source(ClockSource {
            clock_id: id,
            attributes: kani::any(),
            controls: ctl,
            assoc_terminal: 0,
            name: 0,
        }),
        1 => {
            let n: u8 = kani::any();
            kani::assume(n >= 1 && n <= 2);
            let mut sources = [0u8; MAX_PINS];
            sources[0] = kani::any();
            sources[1] = kani::any();
            kani::assume(sources[0] < id_bound && sources[1] < id_bound);
            ClockEntity::Selector(ClockSelector {
                clock_id: id,
                nr_in_pins: n,
                sources,
                controls: ctl,
                name: 0,
            })
        }
        _ => {
            let src: u8 = kani::any();
            kani::assume(src < id_bound);
            ClockEntity::Multiplier(ClockMultiplier {
                clock_id: id,
                source_id: src,
                controls: ctl,
                name: 0,
            })
        }
    }
}

/// A walk may start at any id: its first state is one the proofs below
/// start from.
#[kani::proof]
#[kani::unwind(10)]
fn clock_walk_first_step() {
    let walk = Walk::new(kani::any(), any_policy());
    assert!(walk.is_valid(&any_graph(), 0) && walk.depth() == 0);
}

/// One turn of the walk, from any state it can be in: it asks only about
/// entities of the graph, succeeds only with one of its sources, and leaves
/// such a state again. With the next proof that holds for walks of any
/// length. That they end is `clock::tests::walk_total_and_sound`.
#[kani::proof]
#[kani::unwind(10)]
fn clock_walk_turn() {
    let g = any_graph();
    let mut w = Walk::any(&g, any_policy());
    match w.checked_turn(&g) {
        None | Some(Action::Done(Err(_))) => {}
        Some(Action::Done(Ok(id))) => assert!(g.source(id).is_some()),
        Some(Action::GetSelector { selector } | Action::SetSelector { selector, .. }) => {
            assert!(g.selector(selector).is_some());
        }
        Some(Action::CheckValid { source }) => assert!(g.source(source).is_some()),
    }
}

/// Any answer, fitting the question or not, leaves a state the walk can be
/// in.
#[kani::proof]
#[kani::unwind(10)]
fn clock_walk_answer() {
    let g = any_graph();
    let mut w = Walk::any(&g, any_policy());
    w.checked_absorb(
        &g,
        match kani::any::<u8>() {
            0 => Answer::Start,
            1 => Answer::Selector(kani::any()),
            2 => Answer::Set(kani::any()),
            _ => Answer::Valid(kani::any()),
        },
    );
}

/// Two entities of any kind, with ids and inputs that may name each other,
/// themselves or nothing.
fn any_graph() -> ClockGraph {
    let mut g = ClockGraph::new();
    g.push(any_entity(3));
    g.push(any_entity(3));
    g
}

fn any_policy() -> WalkPolicy {
    WalkPolicy {
        validate: kani::any(),
        autoclock: kani::any(),
        skip_selector: kani::any(),
        single_rate: kani::any(),
        terminal_clock: kani::any(),
    }
}

/// What the class-descriptor walks do with each header is total, for every
/// header in any 12 bytes that the core's walk may yield (`halos-usb` proves
/// that walk, in `descriptor_headers_in_range`): `cs_interface` keeps only
/// CS_INTERFACE descriptors of the subtype asked for, and `raw_endpoint`
/// reports only an endpoint descriptor that has all its standard fields.
#[kani::proof]
fn descriptor_walks_total() {
    let b: [u8; 12] = kani::any();
    let h = DescriptorHeader {
        offset: kani::any(),
        len: kani::any(),
        kind: kani::any(),
    };
    kani::assume(h.len >= 2 && h.offset < b.len() && h.range().end <= b.len());
    kani::assume(h.kind == b[h.offset + 1]);
    let subtype: u8 = kani::any();
    if crate::wire::is_cs_interface(&b[..], &h, subtype) {
        assert!(h.len >= 3);
        assert_eq!(h.kind, crate::wire::DT_CS_INTERFACE);
        assert_eq!(b[h.offset + 2], subtype);
    }
    let address: u8 = kani::any();
    if let Some(r) = crate::function::endpoint_at(&b[..], &h, address) {
        assert!(r.length >= 7 && r.length == h.len);
        assert_eq!(b[h.offset + 2], address);
        assert!(r.length > 7 || r.refresh == 0);
        assert!(r.length > 8 || r.synch_address == 0);
    }
}
