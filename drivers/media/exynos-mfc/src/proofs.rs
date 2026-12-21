//! Symbolic checks of wire domains, DMA containment and packed fields.
use crate::{
    Command, Counts, Features, Firmware, Format, Minimum, Pixel, Reason, Roi, StaticHdr, Stream,
    Surface,
    encoder::{Gop, Qp, Slices, quantizers},
    hdr,
    memory::motion_bytes,
    nal, wire,
};
use hw::{BusAddr, Segment};
use video::{Arena, Codec, Direction, Size, Span};

#[kani::proof]
fn sbwc_decoder_limits_match_signaled_hdr() {
    let coded = Size {
        width: kani::any(),
        height: kani::any(),
    };
    let bound = Size {
        width: kani::any(),
        height: kani::any(),
    };
    let limited: bool = kani::any();
    let exclude_hdr10: bool = kani::any();
    let ten: bool = kani::any();
    let signal: u32 = kani::any();
    let limits = crate::SbwcLimits {
        maximum: limited.then_some(bound),
        exclude_hdr10,
    };
    let permitted = limits.allows(coded, ten, crate::Color::decode(signal, false));
    let inside = coded.width <= bound.width && coded.height <= bound.height;
    let hdr = signal & 0x2100_0000 == 0x2100_0000
        && signal >> 16 & 255 == 9
        && matches!(signal >> 8 & 255, 6 | 16 | 18)
        && matches!(signal & 255, 9 | 10);
    assert_eq!(
        permitted,
        (!limited || inside) && !(exclude_hdr10 && ten && hdr)
    );
}

#[kani::proof]
fn codec_ids_round_trip() {
    let id: u16 = kani::any();
    if let Some(mode) = wire::mode(id) {
        assert_eq!(wire::codec_id(mode), Ok(id));
        let context = wire::context_bytes(mode).unwrap();
        assert!(context > 0 && context.is_multiple_of(4096));
    }
}

#[kani::proof]
fn command_and_reply_namespaces() {
    let raw: u32 = kani::any();
    if let Some(c) = Command::from_raw(raw) {
        let flush: bool = kani::any();
        let word = c.word(flush);
        assert_eq!(word & 0xffff, raw);
        assert_eq!(word >> 16, u32::from(flush));
        assert!(!c.accepts(Reason::Error));
        assert!(!c.accepts(Reason::Firmware));
        assert_eq!(c.accepts(Reason::QueueDone), c == Command::StartQueue);
        assert_eq!(c.accepts(Reason::QueueStopped), c == Command::StopQueue);
    }
}

#[kani::proof]
#[kani::unwind(4)]
fn all_feature_floors_apply() {
    let image = Firmware {
        ip: kani::any(),
        build: kani::any(),
    };
    let available = Features(kani::any());
    let a = Features(kani::any());
    let b = Features(kani::any());
    let x: u32 = kani::any();
    let y: u32 = kani::any();
    let active = available.supported(image, &[(a, x), (b, y)]);
    assert!(available.contains(active));
    let masked = if x > image.date() { a.0 } else { 0 } | if y > image.date() { b.0 } else { 0 };
    assert_eq!(active.0, available.0 & !masked);
}

#[kani::proof]
fn queue_positions_are_bounded_across_wrap() {
    let c = Counts {
        posted: kani::any(),
        retired: kani::any(),
    };
    let produced: u32 = kani::any();
    if let Some(n) = c.available(produced) {
        assert!(n <= nal::SLOTS);
        assert_eq!(c.retired.wrapping_add(n), produced);
        assert_eq!(n + c.posted.wrapping_sub(produced), c.outstanding());
        assert!(c.offset() + nal::ENTRY <= nal::SIZE as usize);
        assert_eq!(c.offset() % nal::ENTRY, 0);
    }
}

fn slot() -> Segment {
    Segment::new(BusAddr(kani::any()), kani::any())
}

#[kani::proof]
fn decoder_read_ahead_within_input() {
    let s = slot();
    let p = Span::new(kani::any(), kani::any());
    if let Ok(c) = Stream::input(s, p) {
        assert_eq!(u64::from(c.base), s.addr.0);
        assert!(c.base > 0 && c.bytes > 0);
        assert_eq!(c.offset, p.offset);
        assert_eq!(c.bytes, p.len);
        assert!(c.size >= p.offset + p.len && c.size <= s.len);
        assert!(u64::from(c.base) + u64::from(c.size) <= 1 << 32);
    }
}

#[kani::proof]
fn firmware_cannot_expand_output_slot() {
    let s = slot();
    if let Ok(c) = Stream::output(s, kani::any()) {
        assert_eq!(u64::from(c.base), s.addr.0);
        assert_eq!(c.base % 16, 0);
        assert_eq!(c.size % 512, 0);
        let returned: u32 = kani::any();
        if let Ok(p) = c.payload(returned) {
            assert!(p.fits(s.len));
            assert_eq!(p.offset, c.offset);
            assert_eq!(p.len, returned);
            assert!(u64::from(c.base) + u64::from(p.offset + p.len) <= 1 << 32);
        }
    }
}

#[kani::proof]
fn metadata_pointer_cannot_escape_arena() {
    let Ok(arena) = Arena::new(slot()) else {
        return;
    };
    let address: u32 = kani::any();
    let bytes: u32 = kani::any();
    if let Ok(span) = hdr::record(arena, address, bytes) {
        let s = arena.resolve(span).unwrap();
        assert_eq!(s.addr.0, u64::from(address));
        assert_eq!(address % 4, 0);
        assert_eq!(s.len, bytes);
        assert!(bytes >= 8 && bytes <= 1024);
        assert!(s.end() <= arena.segment().end());
    }
}

#[kani::proof]
#[kani::unwind(14)]
fn separate_split_planes() {
    let format = Format::new(Pixel::S10b420, 64);
    let size = Size {
        width: 641,
        height: 479,
    };
    let layout = Surface::new(size, format, Direction::Decode, Minimum::default()).unwrap();
    let s = slot();
    if let Ok(a) = layout.addresses(s) {
        let p = layout.planes();
        assert_eq!(u64::from(a.data[0]), s.addr.0);
        assert_eq!(a.data[0] + p[0].bytes, a.auxiliary[0]);
        assert_eq!(a.auxiliary[0] + p[0].aux_bytes, a.data[1]);
        assert_eq!(a.data[1] + p[1].bytes, a.auxiliary[1]);
        assert!(u64::from(a.auxiliary[1]) + u64::from(p[1].aux_bytes) <= s.end());
        assert_eq!(a.data[2], 0);
    }
}

#[kani::proof]
fn gop_fields_do_not_overlap() {
    let g = Gop {
        period: kani::any(),
        b: kani::any(),
        anchors: kani::any(),
    };
    let hierarchical: bool = kani::any();
    if let Ok([lo, hi]) = g.words(hierarchical) {
        assert!(hi < 1 << 14 && lo < 1 << 20);
        assert_eq!((lo >> 16) & 3, u32::from(g.b));
        assert_eq!(lo >> 19, u32::from(!hierarchical));
        let frames = (lo & 0xffff) | (hi << 16);
        let scale = if g.anchors { 1 + u32::from(g.b) } else { 1 };
        assert_eq!(frames, g.period * scale);
    }
}

#[kani::proof]
fn slice_rows_fit_visible_blocks() {
    let size = Size {
        width: kani::any(),
        height: kani::any(),
    };
    let rows: u16 = kani::any();
    if let Ok([mode, n, bits]) = Slices::Rows(rows).words(size) {
        assert_eq!(mode, 1);
        assert_eq!(bits, 0);
        assert!(n > 0 && n <= size.blocks(16).unwrap());
        assert_eq!(n, u32::from(rows) * u32::from(size.width).div_ceil(16));
    }
}

#[kani::proof]
#[kani::unwind(4)]
fn signed_hevc_quantizers_are_isolated() {
    let q = Qp {
        min: kani::any(),
        value: kani::any(),
        max: kani::any(),
    };
    let dynamic: i16 = kani::any();
    if let Ok([i, pb, fixed]) = quantizers(Codec::Hevc, [q; 3], dynamic) {
        assert!(q.min >= -12 && q.max <= 51 && q.min <= q.value && q.value <= q.max);
        assert_eq!(i16::from(i.to_le_bytes()[0] as i8), q.min);
        assert_eq!(i16::from(i.to_le_bytes()[1] as i8), q.max);
        assert_eq!(pb, i | (i << 16));
        assert_eq!(i16::from(fixed.to_le_bytes()[0] as i8), q.value);
        assert_eq!(i16::from(fixed.to_le_bytes()[3] as i8), dynamic);
    }
}

#[kani::proof]
fn avc_motion_storage_is_aligned() {
    let size = Size {
        width: kani::any(),
        height: kani::any(),
    };
    if let Ok(n) = motion_bytes(Codec::H264, size) {
        assert!(n >= 1024);
        assert_eq!(n % 128, 0);
    }
    if let Ok(n) = Roi::bytes(Codec::H264, size) {
        assert!(n > 0);
        assert_eq!(n % 32, 0);
    }
}

#[kani::proof]
fn static_hdr_word_order() {
    let h = StaticHdr {
        max_content: kani::any(),
        max_average: kani::any(),
        max_luminance: kani::any(),
        min_luminance: kani::any(),
        white: kani::any(),
        primaries: kani::any(),
    };
    let w = h.words();
    assert_eq!(w[0] >> 16, u32::from(h.max_content));
    assert_eq!(w[0] & 0xffff, u32::from(h.max_average));
    assert_eq!(StaticHdr::from_words(w), h);
}

#[kani::proof]
fn watchdog_cycles_do_not_wrap() {
    let khz: u32 = kani::any();
    if let Ok(cycles) = wire::frame_timeout(khz) {
        assert!(cycles > 0);
        assert_eq!(cycles, if khz == 0 { 200_000_000 } else { khz * 250 });
    }
}

#[kani::proof]
#[kani::unwind(7)]
fn physical_grants_exact() {
    let internal: u8 = kani::any();
    let read: u8 = kani::any();
    let write: u8 = kani::any();
    let p = crate::Partitions {
        internal,
        references: Some(read),
        pictures: Some(write),
    };
    let result = p.mask();
    assert_eq!(result.is_ok(), internal < 64 && read < 64 && write < 64);
    if let Ok(mask) = result {
        let i: u8 = kani::any();
        kani::assume(i < 64);
        assert_eq!(
            (mask >> i) & 1 != 0,
            i == internal || i == read || i == write
        );
    }
}

#[kani::proof]
#[kani::unwind(27)]
fn av1_grain_counts() {
    let w: [u32; 44] = kani::any();
    let result = crate::FilmGrain::decode(&w);
    assert_eq!(
        result.is_ok(),
        w[1] & 15 <= 14 && w[9] & 15 <= 10 && w[15] & 15 <= 10
    );
    if let Ok(f) = result {
        assert_eq!(f.luma.count(), (w[1] & 15) as usize);
        assert_eq!(f.cb.curve.count(), (w[9] & 15) as usize);
        assert_eq!(f.cr.curve.count(), (w[15] & 15) as usize);
        assert_eq!(f.luma.position[13], (w[4] >> 16) as u8);
        assert_eq!(f.cb.coefficients[24], w[34] as u8);
        assert_eq!(f.cr.coefficients[24], w[41] as u8);
        assert!(f.cb.offset < 512 && f.cr.offset < 512);
        assert!((8..=11).contains(&f.scaling));
        assert!((6..=9).contains(&f.shift));
    }
}

#[kani::proof]
fn protected_boot_contract() {
    use crate::security::{Core, Security};
    let security = Security {
        core: if kani::any() {
            Core::First
        } else {
            Core::Second
        },
        firmware_iova: kani::any(),
    };
    let features = crate::Features(kani::any());
    let address: u64 = kani::any();
    let split: bool = kani::any();
    assert!(matches!(security.core.id(), 0 | 23));
    assert_eq!(
        security.check(address, split, features).is_ok(),
        split && address == u64::from(security.firmware_iova) && features.0 & 1 != 0
    );
}

#[kani::proof]
fn protected_release_requires_both_acknowledgements() {
    use crate::security::Status;
    use smccc::exynos::media::State;
    let state = |word: u8| match word {
        0 => State::Free,
        1 => State::Held,
        _ => State::Uncertain,
    };
    let firmware: u8 = kani::any();
    let engine: u8 = kani::any();
    let active: bool = kani::any();
    let status = Status {
        firmware: state(firmware),
        engine: state(engine),
        active,
    };
    assert_eq!(status.released(), firmware == 0 && engine == 0 && !active);
}

#[kani::proof]
fn protected_metadata_bit_is_independent_of_feed() {
    use crate::{Features, Feed, submit::control};
    let feed = match kani::any::<u8>() {
        0 => Feed::Hardware,
        1 => Feed::Display,
        2 => Feed::Gdc,
        _ => Feed::Memory,
    };
    let features = Features(kani::any());
    let normal = control(feed, false, features);
    let secure = control(feed, true, features);
    assert_eq!(normal & !6, 0);
    assert_eq!(
        normal ^ secure,
        if features.0 & (1 << 15) != 0 { 16 } else { 0 }
    );
}
