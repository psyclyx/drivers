//! Kani bounded proofs for the pure functions (run with `scripts/kani.sh -p halos-xhci`).
//!
//! Each harness exhausts every input of its bit width rather than sampling
//! like the proptests. Symbolic widths are bounded before any arithmetic.

use crate::ring::RingIndex;
use crate::wire::context::{
    EndpointContext, EpState, EpType, InputControlContext, SlotContext, SlotState, StreamContext,
    dci, stream_sizing,
};
use crate::wire::td::{
    Chunks, TD_SIZE_MAX, count_trbs, isoch_burst, isoch_packets, len_to_boundary, td_size,
};
use crate::wire::trb::{Command, CompletionCode, Trb, TrbType};
use crate::wire::usb::SetupPacket;

/// Modular Frame IDs cannot make an expired or oversized schedule legal.
#[kani::proof]
fn isoch_service_bounds() {
    let window = crate::wire::IsochWindow::new(kani::any(), kani::any());
    let frame: u16 = kani::any();
    let interval: u8 = kani::any();
    let count: usize = kani::any();
    let accepted = window.contains_batch(frame, interval, count);
    assert_eq!(window.contains(frame), window.contains_batch(frame, 0, 1));
    assert!(window.contains(window.first()) && window.contains(window.last()));
    assert!(!window.contains(window.current()));
    if accepted {
        assert!(interval <= 15);
        assert!(count > 0 && count <= 896 * 8);
        let delta = usize::from(frame.wrapping_sub(window.current()) & 2047);
        assert!(delta * 8 >= 8 + usize::from(window.threshold()));
        assert!(delta * 8 + ((count - 1) << interval) < 896 * 8);
    }
}

/// Configure Endpoint keeps every active DCI and returns the smallest
/// inclusive upper bound, including the DCI 31 and add+drop cases.
#[kani::proof]
fn context_entries_include_retained_endpoints() {
    let current: u8 = kani::any();
    let add: u32 = kani::any();
    let drop: u32 = kani::any();
    let d: u8 = kani::any();
    kani::assume((1..=31).contains(&d));
    let entries = InputControlContext::entries_after(current, add, drop);
    assert!((1..=31).contains(&entries));
    let kept = |i: u8| add & (1 << i) != 0 || (i <= current && drop & (1 << i) == 0);
    assert!(entries == 1 || kept(entries));
    assert!(d <= entries || !kept(d));
}

/// Max packet sizes used by the TD Size proofs: a concrete divisor keeps
/// CBMC's encoding of the division tractable; the values are the ones USB
/// endpoints actually have (plus 1, the degenerate "no alignment" case).
fn any_max_packet() -> u16 {
    let idx: u8 = kani::any();
    kani::assume(idx < 6);
    match idx {
        0 => 1,
        1 => 8,
        2 => 64,
        3 => 512,
        4 => 1024,
        _ => 1023,
    }
}

/// TD Size is always at most 31 and zero on the last TRB (spec 4.11.2.4).
#[kani::proof]
fn td_size_bounded_and_zero_on_last() {
    let version: u16 = kani::any();
    let mtk: bool = kani::any();
    let transferred: u32 = kani::any();
    let trb_len: u32 = kani::any();
    let total: u32 = kani::any();
    let maxp = any_max_packet();
    let more: bool = kani::any();
    kani::assume(trb_len <= 0x1ffff);
    let s = td_size(version, mtk, transferred, trb_len, total, maxp, more);
    assert!(u32::from(s) <= TD_SIZE_MAX);
    if !more && (version >= 0x100 || mtk) {
        assert_eq!(s, 0);
    }
}

/// On 1.0+ hosts TD Size equals the spec formula whenever the inputs are
/// consistent (transferred + trb_len <= total).
#[kani::proof]
fn td_size_matches_formula() {
    let transferred: u32 = kani::any();
    let trb_len: u32 = kani::any();
    let total: u32 = kani::any();
    let maxp = any_max_packet();
    kani::assume(total <= 0x00ff_ffff && trb_len <= total && transferred <= total - trb_len);
    let s = u32::from(td_size(
        0x100,
        false,
        transferred,
        trb_len,
        total,
        maxp,
        true,
    ));
    if trb_len == total || (transferred == 0 && trb_len == 0) {
        assert_eq!(s, 0);
    } else {
        let m = u32::from(maxp);
        let packets = total.div_ceil(m);
        let done = (transferred + trb_len) / m;
        assert_eq!(s, (packets - done.min(packets)).min(31));
    }
}

/// Check full-width payload addresses against the controller's DMA
/// aperture, including the final address and a zero-length packet.
#[kani::proof]
fn data_stage_fits_controller() {
    let addr: u64 = kani::any();
    let len: u32 = kani::any();
    let ac64: bool = kani::any();
    let bytes = if ac64 { 1u128 << 64 } else { 1u128 << 32 };
    assert_eq!(
        crate::wire::td::payload_fits(addr, len, ac64),
        len == 0 || u128::from(addr) + u128::from(len) <= bytes
    );
}

/// `len_to_boundary` lands exactly on the next 64 KiB boundary.
#[kani::proof]
fn len_to_boundary_hits_boundary() {
    let addr: u64 = kani::any();
    kani::assume(addr < u64::MAX - 0x1_0000);
    let l = len_to_boundary(addr);
    assert!(l >= 1 && l <= 0x1_0000);
    assert_eq!((addr + u64::from(l)) & 0xffff, 0);
}

/// `count_trbs` is at least one and never undercounts the 64 KiB pieces.
#[kani::proof]
fn count_trbs_sound() {
    let addr: u64 = kani::any();
    let len: u32 = kani::any();
    let n = count_trbs(addr, u64::from(len));
    assert!(n >= 1);
    // Each piece moves at most 64 KiB.
    assert!(u64::from(n) * 0x1_0000 >= u64::from(len));
}

/// Every chunk respects the boundary and the max length, and the chunks
/// sum to the buffer. Bounded to small buffers so the loop unwinds.
#[kani::proof]
#[kani::unwind(6)]
fn chunks_cover_and_do_not_cross() {
    let addr: u64 = kani::any();
    let len: u32 = kani::any();
    let max_len: u32 = kani::any();
    kani::assume(addr < u64::MAX - 0x0004_0000);
    kani::assume(len <= 0x0003_0000 && max_len >= 0x1_0000);
    let mut it = Chunks::new(addr, len, max_len);
    let mut expect = addr;
    let mut sum: u64 = 0;
    let mut i = 0;
    while let Some((a, l)) = it.next() {
        assert_eq!(a, expect);
        assert!(l <= 0x1_0000);
        if l > 0 {
            assert_eq!(a >> 16, (a + u64::from(l) - 1) >> 16);
        }
        expect += u64::from(l);
        sum += u64::from(l);
        i += 1;
        assert!(i <= 5);
    }
    assert_eq!(sum, u64::from(len));
}

/// A TRB survives a trip through bytes.
#[kani::proof]
fn trb_bytes_roundtrip() {
    let dw0: u32 = kani::any();
    let dw1: u32 = kani::any();
    let dw2: u32 = kani::any();
    let dw3: u32 = kani::any();
    let t = Trb::new(dw0, dw1, dw2, dw3);
    assert_eq!(Trb::from_bytes(&t.to_bytes()), t);
    assert_eq!(Trb::from_parts(t.parameter(), t.status(), t.control()), t);
    assert_eq!(t.with_cycle(true).cycle(), true);
    assert_eq!(t.with_cycle(false).cycle(), false);
    assert_eq!(t.with_chain(true).chain(), true);
    assert_eq!(t.with_cycle(!t.cycle()).with_cycle(t.cycle()), t);
}

/// Completion codes and TRB types encode to the byte they decoded from.
#[kani::proof]
fn code_and_type_roundtrip() {
    let v: u8 = kani::any();
    assert_eq!(CompletionCode::from_raw(v).raw(), v);
    if let Some(t) = TrbType::from_raw(v) {
        assert_eq!(t as u8, v);
        assert_eq!((t.control() >> 10) as u8, v);
    } else {
        assert!(v == 0 || (26..32).contains(&v) || v >= 40);
    }
}

/// Setup packets round-trip through their 8 bytes.
#[kani::proof]
fn setup_packet_roundtrip() {
    let request_type: u8 = kani::any();
    let request: u8 = kani::any();
    let value: u16 = kani::any();
    let index: u16 = kani::any();
    let length: u16 = kani::any();
    let s = SetupPacket {
        request_type,
        request,
        value,
        index,
        length,
    };
    assert_eq!(SetupPacket::from_bytes(&s.to_bytes()), s);
}

/// Every endpoint command round-trips; the slot and endpoint IDs survive.
#[kani::proof]
fn endpoint_commands_roundtrip() {
    let slot_id: u8 = kani::any();
    let ep_id: u8 = kani::any();
    let flag: bool = kani::any();
    let which: u8 = kani::any();
    kani::assume(ep_id < 32 && which < 4);
    let cmd = match which {
        0 => Command::ResetEndpoint {
            slot_id,
            ep_id,
            transfer_state_preserve: flag,
        },
        1 => Command::StopEndpoint {
            slot_id,
            ep_id,
            suspend: flag,
        },
        2 => Command::DisableSlot { slot_id },
        _ => Command::ResetDevice { slot_id },
    };
    let cycle: bool = kani::any();
    let t = cmd.encode(cycle);
    assert_eq!(t.cycle(), cycle);
    assert_eq!(Command::decode(&t), Some(cmd));
}

/// Slot context fields survive encode/decode at every value.
#[kani::proof]
fn slot_context_roundtrip() {
    let route_string: u32 = kani::any();
    let speed: u8 = kani::any();
    let context_entries: u8 = kani::any();
    let root_hub_port: u8 = kani::any();
    let max_exit_latency: u16 = kani::any();
    let interrupter_target: u16 = kani::any();
    let usb_device_address: u8 = kani::any();
    let state: u8 = kani::any();
    kani::assume(route_string < (1 << 20) && speed < 16 && context_entries < 32);
    kani::assume(interrupter_target < 1024 && state < 32);
    let s = SlotContext {
        route_string,
        speed,
        mtt: kani::any(),
        hub: kani::any(),
        context_entries,
        max_exit_latency,
        root_hub_port,
        num_ports: kani::any(),
        tt_hub_slot_id: kani::any(),
        tt_port_number: kani::any(),
        ttt: 0,
        interrupter_target,
        usb_device_address,
        slot_state: SlotState::from_raw(state),
    };
    assert_eq!(SlotContext::from_bytes(&s.to_bytes()), s);
}

/// Endpoint context fields survive encode/decode at every value.
#[kani::proof]
fn endpoint_context_roundtrip() {
    let state: u8 = kani::any();
    let ty: u8 = kani::any();
    let max_pstreams: u8 = kani::any();
    let mult: u8 = kani::any();
    let cerr: u8 = kani::any();
    let dequeue_pointer: u64 = kani::any();
    kani::assume(state < 8 && ty < 8 && max_pstreams < 32 && mult < 4 && cerr < 4);
    let e = EndpointContext {
        ep_state: EpState::from_raw(state),
        mult,
        max_pstreams,
        lsa: kani::any(),
        interval: kani::any(),
        max_esit_payload_hi: kani::any(),
        cerr,
        ep_type: EpType::from_raw(ty),
        hid: kani::any(),
        max_burst_size: kani::any(),
        max_packet_size: kani::any(),
        dequeue_pointer: dequeue_pointer & !0xf,
        dcs: kani::any(),
        average_trb_length: kani::any(),
        max_esit_payload_lo: kani::any(),
    };
    assert_eq!(EndpointContext::from_bytes(&e.to_bytes()), e);
}

/// DCI arithmetic: in range, invertible, EP0 is 1 (spec 4.5.1).
#[kani::proof]
fn dci_in_range() {
    let n: u8 = kani::any();
    let dir_in: bool = kani::any();
    kani::assume(n < 16);
    let d = dci(n, dir_in);
    assert!(d >= 1 && d <= 31);
    if n == 0 {
        assert_eq!(d, 1);
    } else {
        assert_eq!(d / 2, n);
        assert_eq!(d % 2 == 1, dir_in);
    }
    let flag = InputControlContext::ep_flag(d);
    assert_eq!(flag.count_ones(), 1);
    assert!(InputControlContext::last_valid_endpoint(flag) == d);
}

/// Ring index invariants: push never lands on a link, free + used is the
/// capacity minus one, and the enqueue stays off links. The segment
/// length is concrete (a symbolic divisor is what makes CBMC slow); the
/// two values cover the degenerate one-payload-slot segment and a normal
/// one, and the segment count is symbolic.
fn ring_index_push_invariants_for(per_segment: u32) {
    let segments: u32 = kani::any();
    kani::assume(segments >= 1 && segments <= 3);
    let mut r = RingIndex::new(segments, per_segment);
    let steps: u8 = kani::any();
    kani::assume(steps <= 3);
    let mut i = 0;
    while i < steps {
        let free = r.free();
        let before_cycle = r.cycle();
        match r.push() {
            Some((slot, link)) => {
                assert!(free > 0);
                assert!(!r.is_link(slot));
                assert!(!r.is_link(r.enqueue()));
                assert_eq!(r.free(), free - 1);
                match link {
                    Some(l) => {
                        assert!(r.is_link(l));
                        assert_eq!(r.cycle() != before_cycle, r.is_toggle_link(l));
                    }
                    None => assert_eq!(r.cycle(), before_cycle),
                }
            }
            None => assert_eq!(free, 0),
        }
        assert_eq!(r.free() + r.used(), r.capacity() - 1);
        i += 1;
    }
}

#[kani::proof]
#[kani::unwind(4)]
fn ring_index_push_invariants_two_per_segment() {
    ring_index_push_invariants_for(2);
}

#[kani::proof]
#[kani::unwind(4)]
fn ring_index_push_invariants_four_per_segment() {
    ring_index_push_invariants_for(4);
}

/// `distance` counts non-link slots walking forward, for every pair of
/// indices on rings of up to three 4-TRB segments.
#[kani::proof]
#[kani::unwind(13)]
fn ring_index_distance_matches_walk() {
    let segments: u32 = kani::any();
    let per_segment: u32 = 4;
    kani::assume(segments >= 1 && segments <= 3);
    let r = RingIndex::new(segments, per_segment);
    let total = r.total();
    let from: u32 = kani::any();
    let to: u32 = kani::any();
    kani::assume(from < total && to < total);
    let mut i = from;
    let mut n = 0;
    let mut guard = 0;
    while i != to {
        if !r.is_link(i) {
            n += 1;
        }
        i = if i + 1 == total { 0 } else { i + 1 };
        guard += 1;
        assert!(guard <= 12);
    }
    assert_eq!(r.distance(from, to), n);
}

/// TBC/TLBPC stay in their fields and, at SuperSpeed with at most four
/// bursts, describe exactly the TD's packets (spec 4.11.2.3).
#[kani::proof]
fn isoch_burst_fields_describe_the_td() {
    let version: u16 = kani::any();
    let ss: bool = kani::any();
    let max_burst: u8 = kani::any();
    let packets: u32 = kani::any();
    kani::assume(max_burst < 16 && packets >= 1 && packets <= 64);
    let (tbc, tlbpc) = isoch_burst(version, ss, max_burst, packets);
    assert!(tbc <= 3 && tlbpc <= 15);
    if version < 0x100 {
        assert!(tbc == 0 && tlbpc == 0);
    } else if ss {
        let per = u32::from(max_burst) + 1;
        if packets.div_ceil(per) <= 4 {
            assert_eq!(u32::from(tbc) * per + u32::from(tlbpc) + 1, packets);
        }
    } else if packets <= 16 {
        assert!(tbc == 0 && u32::from(tlbpc) + 1 == packets);
    }
}

/// `isoch_packets` covers the buffer with the fewest packets, at least one.
#[kani::proof]
fn isoch_packets_cover_the_buffer() {
    let len: u32 = kani::any();
    let maxp = any_max_packet();
    kani::assume(len <= 0x1_ffff);
    let n = isoch_packets(len, maxp);
    let m = u32::from(maxp);
    assert!(n >= 1 && n * m >= len);
    assert!(len == 0 || (n - 1) * m < len);
}

/// The stream array is a power of two the host supports, holds every
/// stream plus the reserved entry 0, and MaxPStreams encodes its size.
#[kani::proof]
fn stream_sizing_is_consistent() {
    let req: u16 = kani::any();
    let comp_exp: u8 = kani::any();
    let host_exp: u8 = kani::any();
    kani::assume(comp_exp <= 16 && host_exp <= 15);
    let comp = if comp_exp == 0 { 0 } else { 1u32 << comp_exp };
    let host = 1u32 << (host_exp + 1);
    if let Some(s) = stream_sizing(req, comp, host) {
        assert!(s.streams >= 1);
        assert!(u32::from(s.streams) <= u32::from(req) && u32::from(s.streams) <= comp);
        assert!(s.entries.is_power_of_two() && s.entries <= host);
        assert!(u32::from(s.streams) < s.entries);
        assert!(s.max_pstreams <= 15 && s.entries == 1u32 << (s.max_pstreams + 1));
    } else {
        assert!(host < 4 || req == 0 || comp == 0);
    }
}

/// A Stream Context survives encode/decode.
#[kani::proof]
fn stream_context_roundtrip() {
    let s = StreamContext {
        dequeue: kani::any::<u64>() & !0xf,
        dcs: kani::any(),
        sct: kani::any::<u8>() & 7,
        stopped_edtla: kani::any::<u32>() & 0xff_ffff,
    };
    assert_eq!(StreamContext::from_bytes(&s.to_bytes()), s);
}

#[kani::proof]
fn wake_controls_only() {
    use crate::{Portsc, power::wake_bits};
    let raw: u32 = kani::any();
    let enable: bool = kani::any();
    let v = wake_bits(Portsc(raw), enable);
    let wake = 7u32 << 25;
    assert_eq!(v.0 & !wake, raw & (Portsc::RO | Portsc::RWS) & !wake);
    assert_eq!(v.is_set(Portsc::WCE), enable && raw & 1 == 0);
    assert_eq!(v.is_set(Portsc::WDE), enable && raw & 1 != 0);
    assert_eq!(v.is_set(Portsc::WOE), enable);
    assert_eq!(v.0 & (Portsc::RW1CS | Portsc::RW1S), 0);
}

#[kani::proof]
fn hird_threshold_and_saturation() {
    use crate::lpm::Usb2Lpm;
    let delay: u16 = kani::any();
    let plan = Usb2Lpm::LINUX.plan(1, false, delay).unwrap();
    let h = u32::from(plan.hird());
    assert!(h <= 15);
    assert!(h == 15 || 50 + 75 * h >= u32::from(delay));
    assert!(h == 0 || 50 + 75 * (h - 1) < u32::from(delay));
}

#[kani::proof]
#[kani::unwind(2)]
fn link_timeout_and_maximum_exit() {
    use crate::{
        Quirks,
        lpm::{Latency, Usb3Lpm},
    };
    let mel: u32 = kani::any();
    let sel: u32 = kani::any();
    let p = Usb3Lpm {
        u1: Some(Latency { mel, sel, pel: 0 }),
        ..Usb3Lpm::default()
    }
    .plan(Quirks::LPM_SUPPORT, 2, []);
    assert_eq!(p.u2(), 0);
    if mel > 65_535_000 || sel > 255_000 {
        assert_eq!(p.u1(), 0);
        assert_eq!(p.max_exit_latency(), 0);
    } else {
        assert_eq!(u32::from(p.max_exit_latency()), mel.div_ceil(1000));
        if sel > 127_000 {
            assert_eq!(p.u1(), 255);
        } else {
            assert_eq!(u32::from(p.u1()), sel.max(1).div_ceil(1000));
        }
    }
}

#[kani::proof]
fn changed_port_never_retains_old_slot() {
    use crate::regs::Portsc;
    let v = Portsc(kani::any());
    if v.retains_slot() {
        assert!(v.is_set(Portsc::CCS) && v.is_set(Portsc::PED));
        assert!(!v.is_set(Portsc::CSC) && !v.is_set(Portsc::CAS));
        assert!(!v.is_set(Portsc::PR) && !v.is_set(Portsc::WPR));
        assert!(!v.is_set(Portsc::PRC) && !v.is_set(Portsc::WRC));
        assert!(!v.is_set(Portsc::OCA));
    }
    assert!(!v.with(Portsc::CSC, 1).retains_slot());
}

/// A reset request emits exactly one strobe and no acknowledge bits.
/// The completion path acknowledges only observed changes on idle ports.
#[kani::proof]
fn port_reset_writes() {
    use crate::Portsc;
    let raw: u32 = kani::any();
    let usb3: bool = kani::any();
    let status = Portsc(raw);
    let active = raw & ((1 << 4) | (1 << 31)) != 0;
    let changes = raw & ((1 << 21) | if usb3 { 1 << 19 } else { 0 });
    let neutral = raw & (Portsc::RO | Portsc::RWS);
    let request = status.reset_request(usb3);
    assert_eq!(request.is_some(), !active);
    if let Some(v) = request {
        assert_eq!(v.0, neutral | if usb3 { 1 << 31 } else { 1 << 4 });
        assert_eq!(v.0 & Portsc::RW1CS, 0);
    }
    let ack = status.reset_ack(usb3);
    assert_eq!(ack.is_some(), !active && changes != 0);
    if let Some(v) = ack {
        assert_eq!(v.0, neutral | changes);
        assert!(!v.resetting());
    }
}
