//! Kani bounded proofs for the pure functions (run with
//! `scripts/kani.sh -p pure-uvc`).
//!
//! Symbolic widths are bounded with `kani::assume` before any arithmetic
//! and every harness with a loop carries an explicit unwind bound.

use usb::wire::ch9::{EndpointDescriptor, Speed};

use crate::function::status_interval;
use crate::negotiate::{
    UVC_MAX_PACKETS, closest_frame, estimate_bandwidth, packets_per_urb, select_altsetting,
    size_distance, try_frame_interval,
};
use crate::quirks::UvcQuirks;
use crate::streaming::{AltSetting, Frame, uncompressed_size};
use crate::video::{Event, FrameBuffer, Reassembler, ReassemblyParams};
use crate::wire::payload::{self, MAX_HEADER, Scr};
use crate::wire::probe::{SIZE_10, SIZE_11, SIZE_15, StreamingControl, ctrl_size};
use crate::wire::request::{ClassRequest, Query, setup};
use crate::wire::status;
use crate::wire::vs::{FrameDesc, StreamHeader};
use crate::wire::{Bitmap, vc};

fn any_speed() -> Speed {
    match kani::any::<u8>() % 4 {
        0 => Speed::Full,
        1 => Speed::High,
        2 => Speed::Super,
        _ => Speed::SuperPlus,
    }
}

/// The payload header decoder is total, honours Linux's sanity check and
/// reads timestamps only when the payload and the header hold them.
#[kani::proof]
fn payload_decode_total() {
    let b: [u8; MAX_HEADER] = kani::any();
    let n: usize = kani::any();
    let len: usize = kani::any();
    kani::assume(n <= MAX_HEADER && len <= 4096);
    if let Some(h) = payload::decode(&b[..n], len) {
        assert!(h.len >= 2 && usize::from(h.len) <= len);
        let need = payload::timestamps_size(h.flags);
        if h.pts.is_some() || h.scr.is_some() {
            assert!(len >= need && usize::from(h.len) >= need && n >= need);
        }
    }
}

/// Encoding a header and decoding it gives the timestamps back.
#[kani::proof]
fn payload_roundtrip() {
    let flags: u8 = kani::any();
    let pts: Option<u32> = if kani::any() { Some(kani::any()) } else { None };
    let scr = if kani::any() {
        Some(Scr {
            stc: kani::any(),
            sof: kani::any(),
        })
    } else {
        None
    };
    let mut b = [0u8; MAX_HEADER];
    let n = payload::encode(flags, pts, scr, &mut b);
    let h = payload::decode(&b[..n], n).unwrap();
    assert!(usize::from(h.len) == n && h.pts == pts && h.scr == scr);
    assert!(h.fid() == flags & 1);
}

/// Status packets: total on any bytes and length.
#[kani::proof]
fn status_decode_total() {
    let b: [u8; status::SIZE] = kani::any();
    let len: usize = kani::any();
    kani::assume(len <= 64);
    match status::decode(&b, len) {
        None => assert!(len == 0),
        Some(status::Status::Control { value_len, .. }) => {
            assert!(len >= 6 && usize::from(value_len) == len.min(status::SIZE) - 5);
        }
        Some(_) => {}
    }
}

/// The probe/commit block round-trips at its largest size, and each size
/// writes exactly its bytes.
#[kani::proof]
fn probe_control_roundtrip() {
    let c = StreamingControl {
        hint: kani::any(),
        format_index: kani::any(),
        frame_index: kani::any(),
        frame_interval: kani::any(),
        key_frame_rate: kani::any(),
        p_frame_rate: kani::any(),
        comp_quality: kani::any(),
        comp_window_size: kani::any(),
        delay: kani::any(),
        max_video_frame_size: kani::any(),
        max_payload_transfer_size: kani::any(),
        clock_frequency: kani::any(),
        framing_info: kani::any(),
        preferred_version: kani::any(),
        min_version: kani::any(),
        max_version: kani::any(),
        usage: kani::any(),
        bit_depth_luma: kani::any(),
        settings: kani::any(),
        max_ref_frames_plus1: kani::any(),
        rate_control_modes: kani::any(),
        layout_per_stream: kani::any(),
    };
    let mut b = [0u8; SIZE_15];
    assert!(c.encode(SIZE_15, &mut b) == SIZE_15);
    assert!(StreamingControl::decode(&b[..], SIZE_15, 0) == c);
}

/// The probe size follows `bcdUVC`, and the 1.0 and 1.1 forms write
/// nothing past their size.
#[kani::proof]
#[kani::unwind(50)]
fn probe_control_sizes() {
    let ver: u16 = kani::any();
    let size = ctrl_size(ver);
    assert!(size == SIZE_10 || size == SIZE_11 || size == SIZE_15);
    assert!((size == SIZE_10) == (ver < 0x0110) && (size == SIZE_15) == (ver >= 0x0150));
    let c = StreamingControl {
        clock_frequency: kani::any(),
        max_version: kani::any(),
        usage: kani::any(),
        layout_per_stream: kani::any(),
        ..StreamingControl::default()
    };
    let mut b = [0u8; SIZE_15];
    c.encode(SIZE_10, &mut b);
    assert!(b[SIZE_10..].iter().all(|&x| x == 0));
    c.encode(SIZE_11, &mut b);
    assert!(b[SIZE_11..].iter().all(|&x| x == 0));
}

/// Every request built decodes to itself.
#[kani::proof]
fn request_roundtrip() {
    let q = Query::ALL[usize::from(kani::any::<u8>() % 8)];
    let (unit, intf, cs, len) = (kani::any(), kani::any(), kani::any(), kani::any());
    let r = ClassRequest::decode(setup(q, unit, intf, cs, len)).unwrap();
    assert!(
        r.query == q
            && r.unit == unit
            && r.interface == intf
            && r.selector == cs
            && r.length == len
    );
}

/// `uvc_try_frame_interval` over discrete lists of up to four intervals:
/// the result is one of them.
#[kani::proof]
#[kani::unwind(6)]
fn try_interval_discrete_in_list() {
    let n: u8 = kani::any();
    kani::assume(n >= 1 && n <= 4);
    let iv: [u32; 4] = kani::any();
    let f = Frame::new(1, 1, 1, n, &iv[..usize::from(n)]);
    let got = try_frame_interval(&f, kani::any());
    assert!(iv[..usize::from(n)].contains(&got));
}

/// The continuous case stays within `[min, max]` for a request in range
/// (bounded widths: the wrapping arithmetic is Linux's, and only a
/// request below `min` wraps).
#[kani::proof]
fn try_interval_continuous_in_range() {
    let (min, span, want): (u32, u32, u32) = (kani::any(), kani::any(), kani::any());
    kani::assume(min <= 1 << 20 && span <= 1 << 20);
    let step: u32 = [1, 3, 1000, 166_667][usize::from(kani::any::<u8>() % 4)];
    let max = min + span;
    kani::assume(want >= min && want <= max);
    let f = Frame::new(1, 1, 1, 0, &[min, max, step]);
    let got = try_frame_interval(&f, want);
    assert!(got >= min && got <= max);
}

/// Of three frames at any distances, the nearest is chosen, and the first
/// of equals. The distance itself is proved below; here it is any number
/// that depends on the frame's size.
#[kani::proof]
#[kani::unwind(5)]
#[kani::stub(size_distance, any_distance)]
fn closest_frame_minimal() {
    let mut fr = [Frame::new(1, 0, 0, 1, &[1]); 3];
    for f in &mut fr {
        (f.width, f.height) = (kani::any(), kani::any());
    }
    let d = |i: usize| any_distance((fr[i].width, fr[i].height), (0, 0));
    let i = closest_frame(&fr, 0, 0).unwrap();
    for j in 0..3 {
        assert!(d(i) < d(j) || (d(i) == d(j) && i <= j));
    }
}

fn any_distance(size: (u16, u16), _: (u16, u16)) -> u64 {
    u64::from(size.0) << 16 | u64::from(size.1)
}

/// For any two sizes the distance does not overflow, and it is zero for
/// equal sizes only (or empty ones).
#[kani::proof]
fn size_distance_total() {
    let (a, b): ((u16, u16), (u16, u16)) = (kani::any(), kani::any());
    let empty = |s: (u16, u16)| s.0 == 0 || s.1 == 0;
    assert_eq!(size_distance(a, b) == 0, a == b || (empty(a) && empty(b)));
}

/// The altsetting chosen is the smallest that carries the bandwidth.
#[kani::proof]
#[kani::unwind(6)]
fn altsetting_smallest_sufficient() {
    let ps: [u32; 4] = kani::any();
    let bw: u32 = kani::any();
    let alts = ps.map(|psize| AltSetting {
        alt: 1,
        endpoint: EndpointDescriptor::default(),
        companion: None,
        psize,
    });
    let need = bw.max(1);
    match select_altsetting(&alts, bw) {
        Some(a) => {
            assert!(a.psize >= need);
            assert!(ps.iter().all(|&p| p < need || p >= a.psize));
        }
        None => assert!(ps.iter().all(|&p| p < need)),
    }
}

/// URB sizing: at most 32 packets, enough for the size or the cap, never
/// one to spare, and 0 only for an empty size or packet.
#[kani::proof]
#[kani::solver(kissat)]
#[kani::stub(u32::div_ceil, div_ceil)]
fn packets_per_urb_bounds() {
    let (size, psize): (u32, u32) = (kani::any(), kani::any());
    let n = packets_per_urb(size, psize);
    assert!(n <= UVC_MAX_PACKETS);
    if size == 0 || psize == 0 {
        assert!(n == 0);
    } else {
        assert!(n >= 1);
        let bytes = u64::from(n) * u64::from(psize);
        assert!(n == UVC_MAX_PACKETS || bytes >= u64::from(size));
        assert!(bytes < u64::from(size) + u64::from(psize));
    }
}

/// The FIX_BANDWIDTH estimate never panics and is at least 1024; the
/// uncompressed size never overflows.
#[kani::proof]
fn bandwidth_and_size_total() {
    let b = estimate_bandwidth(
        kani::any(),
        kani::any(),
        kani::any(),
        kani::any(),
        kani::any(),
        any_speed(),
    );
    assert!(b >= 1024);
    let _ = uncompressed_size(kani::any(), kani::any(), kani::any());
    let q = if kani::any() {
        UvcQuirks::STATUS_INTERVAL
    } else {
        UvcQuirks::NONE
    };
    let i: u8 = kani::any();
    let s = status_interval(any_speed(), i, q);
    assert!(s <= i);
}

/// One isochronous packet into a one-buffer queue: no panic, at most
/// four events, copies inside the buffer and after the header.
#[kani::proof]
#[kani::unwind(5)]
fn reassembler_packet_bounded() {
    let p = ReassemblyParams {
        no_fid: kani::any(),
        mjpeg_no_eof: kani::any(),
        compressed: kani::any(),
        max_frame_size: kani::any(),
        nodrop: kani::any(),
        max_payload: 0,
    };
    let mut r: Reassembler<2> = Reassembler::new(p);
    let blen: u32 = kani::any();
    kani::assume(blen <= 4096);
    let _ = r.queue(FrameBuffer { id: 9, len: blen });
    // A first packet to give the state some history.
    let h0: [u8; 2] = kani::any();
    let len0: u32 = kani::any();
    kani::assume(len0 <= 4096);
    let _ = r.isoch(kani::any(), &h0, kani::any(), len0, 0);
    let h: [u8; 2] = kani::any();
    let len: u32 = kani::any();
    kani::assume(len <= 4096);
    let ev = r.isoch(kani::any(), &h, kani::any(), len, 100);
    assert!(ev.as_slice().len() <= 4);
    for e in ev.as_slice() {
        if let Event::Copy {
            offset,
            src,
            len: n,
            ..
        } = *e
        {
            assert!(offset + n <= blen && src >= 102 && n <= len);
        }
    }
}

/// Bitmap operations stay inside the bytes kept.
#[kani::proof]
#[kani::unwind(10)]
fn bitmap_ops_bounded() {
    let bytes: [u8; 8] = kani::any();
    let n: usize = kani::any();
    kani::assume(n <= 8);
    let mut m = Bitmap::from_bytes(&bytes[..n]);
    let bit: usize = kani::any();
    kani::assume(bit < 128);
    let before = m.test(bit);
    m.clear(bit);
    assert!(!m.test(bit));
    assert!(m.weight() <= 64);
    if bit >= 8 * n {
        assert!(!before);
    }
}

/// The VideoControl parsers are total over any 20 bytes and any version.
#[kani::proof]
#[kani::unwind(10)]
fn vc_parsers_total() {
    let b: [u8; 20] = kani::any();
    let n: usize = kani::any();
    kani::assume(n <= 20);
    let _ = vc::parse(&b[..n], kani::any());
}

/// The Logitech extension unit parser is total over any 28 bytes.
#[kani::proof]
#[kani::unwind(10)]
fn vc_logitech_total() {
    let b: [u8; 28] = kani::any();
    let n: usize = kani::any();
    kani::assume(n <= 28);
    let _ = vc::ExtensionUnit::parse_logitech(&b[..n]);
}

/// The frame parser is total over any 34 bytes and keeps Linux's length
/// rule.
#[kani::proof]
#[kani::unwind(14)]
fn vs_frame_total() {
    let b: [u8; 34] = kani::any();
    let n: usize = kani::any();
    kani::assume(n <= 34);
    if let Ok(f) = FrameDesc::parse(&b[..n]) {
        assert!(n >= 26 + 4 * usize::from(f.declared));
    }
}

/// The stream header parser is total over any 17 bytes.
#[kani::proof]
#[kani::unwind(10)]
fn vs_header_total() {
    let b: [u8; 17] = kani::any();
    let n: usize = kani::any();
    kani::assume(n <= 17);
    let _ = StreamHeader::parse(&b[..n]);
}

/// `u32::div_ceil` by its definition, as [`hw::stubs::div_ceil`] is for
/// `u64`: the one `q` whose multiple of `d` lies in `n..n + d`.
fn div_ceil(n: u32, d: u32) -> u32 {
    assert!(d != 0);
    let (n, d) = (u64::from(n), u64::from(d));
    let q: u32 = kani::any();
    let multiple = u64::from(q) * d;
    kani::assume(multiple >= n && multiple - n < d);
    q
}
