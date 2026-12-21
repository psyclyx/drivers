//! Symbolic bounds for wire fields, rings, allocations and power policy.
use crate::{
    Control, Demand, Encoder, Group, Metadata, Nal, Operation, Phase, Pixel, Policy, PortPlan,
    Quantizers, Rotation, Setup, Ubwc,
    transport::{self, Queue, WORDS},
};
use hw::{BusAddr, Segment};
use vidc_hfi::{Buffer, Flush};
use video::{Arena, Codec, Rate, Size};

#[kani::proof]
fn ring_consumer_cannot_cross_the_producer() {
    let previous: u32 = kani::any();
    let current: u32 = kani::any();
    let committed: u32 = kani::any();
    let checked = transport::advanced(previous, current, committed);
    if previous >= WORDS || current >= WORDS || committed >= WORDS {
        assert!(checked.is_err());
        return;
    }
    let limit = if committed >= previous {
        committed
    } else {
        WORDS + committed
    };
    let moved = if current >= previous {
        current
    } else {
        WORDS + current
    };
    assert_eq!(checked.is_ok(), moved <= limit);
    if let Ok(pos) = checked {
        assert_eq!(pos, current);
    }
}
#[kani::proof]
fn shared_memory_layout() {
    let q = match kani::any::<u8>() {
        0 => Queue::Command,
        1 => Queue::Message,
        _ => Queue::Debug,
    };
    let index: u32 = kani::any();
    kani::assume(index < WORDS);
    let at = q.data() + 4 * index as usize;
    assert!(q.header() >= transport::DIRECTORY);
    assert!(q.header() + transport::HEADER <= transport::TABLE);
    assert!(at >= transport::TABLE && at + 4 <= transport::QDSS);
    assert!(transport::QDSS + transport::PAGE <= transport::SFR);
    assert!(transport::SFR + transport::PAGE <= transport::SHARED);
    assert_eq!(at % 4, 0);
}
#[kani::proof]
fn quantization_fields_are_independent() {
    let q = Quantizers {
        i: kani::any(),
        p: kani::any(),
        b: kani::any(),
    };
    let packed = q.pack();
    assert_eq!(packed.is_some(), q.i <= 51 && q.p <= 51 && q.b <= 51);
    if let Some(word) = packed {
        assert_eq!(word.to_le_bytes(), [q.i, q.p, q.b, 0]);
        let payload = q.payload().unwrap();
        assert_eq!(payload, [word, 255, 7, 0, 0, 0]);
    }
}
#[kani::proof]
fn control_wire_discriminants() {
    let n: u32 = kani::any();
    if let Some(c) = Control::from_raw(n) {
        assert_eq!(c as u32, n);
    }
    if let Some(r) = Rotation::from_raw(n) {
        assert_eq!(r as u32, n);
        assert_eq!(r.swaps(), n == 2 || n == 4);
    }
    if let Some(v) = Nal::from_raw(n) {
        assert_eq!(v as u32, n);
        assert!(n.is_power_of_two());
    }
}
#[kani::proof]
#[kani::unwind(7)]
fn ubwc_overrides_are_scoped() {
    let a = Ubwc {
        channels: kani::any(),
        mal: kani::any(),
        bank_bit: kani::any(),
        swizzle: kani::any(),
        spread: kani::any(),
    };
    let words = a.words();
    assert_eq!(words[0] | words[1] | words[8] | words[9], 0);
    assert_eq!(words[2] & !31, 0);
    for (i, v) in [a.channels, a.mal, a.bank_bit, a.swizzle, a.spread]
        .into_iter()
        .enumerate()
    {
        assert_eq!(words[2] & (1 << i) != 0, v.is_some());
        assert_eq!(words[3 + i], v.unwrap_or(0));
    }
}
#[kani::proof]
fn input_and_output_metadata_masks() {
    let raw: u32 = kani::any();
    let m = Metadata(raw);
    assert_eq!(m.input(), raw & 0x10_0380 != 0);
    assert_eq!(m.output(), raw & !0x10_0380 != 0);
}
#[kani::proof]
fn sequence_reports_preserve_partial_signal() {
    use crate::session::Signal;
    use vidc_hfi::Sequence;
    let codec = if kani::any() {
        Codec::Hevc
    } else {
        Codec::H264
    };
    let picture: bool = kani::any();
    let colour: u32 = kani::any();
    let a = Sequence {
        progressive: Some(picture),
        ..Sequence::default()
    };
    let b = Sequence {
        colour: Some(colour),
        ..Sequence::default()
    };
    let initial = Signal::default();
    let after = initial.updated(codec, &a).updated(codec, &b);
    assert_eq!(after, initial.updated(codec, &b).updated(codec, &a));
    assert_eq!(after, after.updated(codec, &Sequence::default()));
    assert_eq!(
        after != initial,
        !picture || (codec == Codec::Hevc && colour == 9)
    );
}

#[kani::proof]
fn phase_boundaries() {
    let phase = match kani::any::<u8>() {
        0 => Phase::Attached,
        1 => Phase::Open,
        2 => Phase::Ready,
        3 => Phase::Loaded,
        4 => Phase::Running,
        5 => Phase::Paused,
        6 => Phase::Changed,
        7 => Phase::Flushed,
        8 => Phase::Prepared,
        9 => Phase::Stopped,
        10 => Phase::Released,
        11 => Phase::Closed,
        _ => Phase::Failed,
    };
    assert_eq!(Operation::Open.permits(phase), phase == Phase::Attached);
    assert!(!(Operation::Pause.permits(phase) && Operation::Resume.permits(phase)));
    assert_eq!(Operation::Refresh.permits(phase), phase == Phase::Flushed);
    if Operation::Flush(Flush::Input).permits(phase) {
        assert!(Operation::Flush(Flush::All).permits(phase));
    }
    if Operation::End.permits(phase) {
        assert!(Operation::Abort.permits(phase));
        assert!(!Operation::Start.permits(phase));
    }
}
#[kani::proof]
fn encoder_output_always_fits_the_mapping_type() {
    let width: u16 = kani::any();
    let height: u16 = kani::any();
    kani::assume((128..=1920).contains(&width));
    kani::assume((128..=1920).contains(&height));
    let mut e = Encoder::new(1000000);
    e.control = match kani::any::<u8>() {
        0 => Control::Quality,
        1 => Control::Off,
        _ => Control::Variable,
    };
    let bytes = e.output_bytes(Size { width, height });
    assert!(bytes > 0 && bytes <= 1920 * 1920 * 6 + 4095 && bytes.is_multiple_of(4096));
}
#[kani::proof]
fn client_pool_bounds() {
    let base: u32 = kani::any();
    let bytes: u32 = kani::any();
    let Ok(arena) = Arena::new(Segment::new(BusAddr(u64::from(base)), bytes)) else {
        return;
    };
    let shift: u8 = kani::any();
    kani::assume((12..=16).contains(&shift));
    let plan = PortPlan {
        count: kani::any(),
        alignment: 1 << shift,
        bytes: kani::any(),
        metadata: Group::empty(Buffer::ExtraOutput),
    };
    let i: u8 = kani::any();
    if let Ok(span) = plan.slot(arena, i) {
        let segment = arena.resolve(span).unwrap();
        assert!(i < plan.count && span.len == plan.bytes);
        assert!(segment.addr.is_aligned(u64::from(plan.alignment)));
        assert!(segment.end() <= arena.segment().end());
    }
}
#[kani::proof]
#[kani::unwind(6)]
fn policy_selects_smallest_sufficient_clock() {
    let p = Policy {
        rates: &[20, 80, 100],
        peak: 500,
    };
    let d = Demand {
        cycles: kani::any(),
        blocks: kani::any(),
        bandwidth: kani::any(),
        frame: kani::any(),
    };
    let answer = p.select(d);
    assert_eq!(
        answer.is_ok(),
        d.cycles <= 100 && d.blocks <= 489600 && d.frame <= 65280 && d.bandwidth <= 500
    );
    if let Ok(v) = answer {
        assert_eq!(v.bandwidth, d.bandwidth);
        assert_eq!(
            v.hz,
            if d.cycles <= 20 {
                20
            } else if d.cycles <= 80 {
                80
            } else {
                100
            }
        );
    }
}
#[kani::proof]
fn aggregate_demand_is_lossless() {
    let a = Demand {
        cycles: kani::any(),
        blocks: kani::any(),
        bandwidth: kani::any(),
        frame: kani::any(),
    };
    let b = Demand {
        cycles: kani::any(),
        blocks: kani::any(),
        bandwidth: kani::any(),
        frame: kani::any(),
    };
    let result = a.combine(b);
    if let Ok(total) = result {
        assert_eq!(total.cycles - a.cycles, b.cycles);
        assert_eq!(total.bandwidth - a.bandwidth, b.bandwidth);
        assert_eq!(total.blocks - a.blocks, b.blocks);
        assert_eq!(total.frame - a.frame, b.frame);
    } else {
        assert!(
            a.cycles > u64::MAX - b.cycles
                || a.bandwidth > u64::MAX - b.bandwidth
                || a.blocks > u64::MAX - b.blocks
                || a.frame > u32::MAX - b.frame
        );
    }
}
#[kani::proof]
#[kani::unwind(5)]
fn decoded_packet_limit_is_page_bounded() {
    let mut s = Setup::decoder(
        Codec::H264,
        Size {
            width: 128,
            height: 128,
        },
        Pixel::Nv12Ubwc,
        Rate::new(30, 1).unwrap(),
    );
    let limit: u32 = kani::any();
    s.settings = crate::Settings::Decode(crate::Decoder {
        input_limit: limit,
        ..crate::Decoder::default()
    });
    let [input, output] = s.capacities().unwrap();
    assert!(input > 0 && input.is_multiple_of(4096) && output > 0);
    let desired = if limit == 0 {
        6_266_880
    } else {
        limit.min(6_266_880)
    };
    assert!(input >= desired && input - desired < 4096);
}

#[kani::proof]
#[kani::unwind(3)]
fn private_allocations_avoid_retained_references() {
    use video::Span;
    let base = 4096;
    let arena = Arena::new(Segment::new(BusAddr(u64::from(base)), 1 << 20)).unwrap();
    let old = Span::new(kani::any(), kani::any());
    kani::assume(old.len > 0 && old.fits(arena.bytes()));
    let n: u32 = kani::any();
    kani::assume(n > 0 && n <= arena.bytes());
    let result = crate::retained::reserve(arena.cursor(), base, n, 4096, |candidate| {
        candidate.overlaps(old).then_some(old)
    });
    if let Ok((cursor, seg)) = result {
        let offset = arena.offset(seg.addr.0 as u32).unwrap();
        assert!(!Span::new(offset, n).overlaps(old));
        assert!(seg.addr.is_aligned(4096));
        assert_eq!(cursor.used(), offset + n);
        assert_eq!(
            offset,
            if old.offset >= n {
                0
            } else {
                (old.offset + old.len).next_multiple_of(4096)
            }
        );
    } else {
        assert!(old.offset < n);
        assert!(arena.bytes() - (old.offset + old.len).next_multiple_of(4096) < n);
    }
}

#[kani::proof]
fn roi_rows_cover_right_and_bottom_edges() {
    let size = Size {
        width: kani::any(),
        height: kani::any(),
    };
    let wide: bool = kani::any();
    let edge = if wide { 32 } else { 16 };
    let codec = if wide { Codec::Hevc } else { Codec::H264 };
    let bytes = crate::metadata::map_bytes(size, codec);
    let (padded, rows) = crate::metadata::map_layout(size, codec);
    let row = size.width.div_ceil(edge) as u32;
    assert!(padded >= row && padded < row + 8);
    assert!(padded.is_multiple_of(8));
    assert!(rows * edge as u32 >= size.height as u32);
    assert!(rows * (edge as u32) < (size.height as u32 + edge as u32));
    assert!(bytes.is_multiple_of(16));
    assert_eq!(bytes, padded * rows * 2);
}
#[kani::proof]
fn mixed_depth_requires_wider_surface() {
    let y: u8 = kani::any();
    let c: u8 = kani::any();
    kani::assume((8..=10).contains(&y) && (8..=10).contains(&c));
    let deep = y != 8 || c != 8;
    assert_eq!(crate::session::depth_fits(Pixel::Tp10Ubwc, [y, c]), deep);
    assert_eq!(crate::session::depth_fits(Pixel::Nv12, [y, c]), !deep);
}

#[kani::proof]
fn protected_classes_match_hfi_roles() {
    use crate::Class;
    let decode: bool = kani::any();
    let raw: u32 = kani::any();
    let Some(buffer) = Buffer::from_raw(raw) else {
        return;
    };
    let actual = Class::for_buffer(buffer, decode);
    let expected = match (buffer, decode) {
        (Buffer::Input | Buffer::Persist, true)
        | (Buffer::Output | Buffer::Output2, false)
        | (Buffer::Scratch, _) => 9,
        (Buffer::Output | Buffer::Output2, true)
        | (Buffer::Input, false)
        | (Buffer::Scratch2, _) => 10,
        (Buffer::Persist, false) | (Buffer::Scratch1 | Buffer::Persist1, _) => 11,
        (Buffer::ExtraInput | Buffer::ExtraOutput | Buffer::ExtraOutput2, _) => 0,
        (Buffer::Recon, _) => {
            assert!(actual.is_err());
            return;
        }
    };
    assert_eq!(actual.unwrap().map_or(0, Class::vmid), expected);
}

#[kani::proof]
#[kani::unwind(6)]
fn cp_apertures_exclude_ordinary_and_keep_the_nonpixel_exception() {
    use crate::{ContextBanks, Work};
    fn bank() -> Arena {
        let address: u32 = kani::any();
        let size: u32 = kani::any();
        let area = Arena::new(Segment::new(BusAddr(u64::from(address)), size));
        kani::assume(area.is_ok());
        area.unwrap()
    }
    let normal = bank();
    let secure = Work {
        bitstream: bank(),
        pixel: bank(),
        nonpixel: bank(),
    };
    if let Ok(banks) = ContextBanks::new(normal, secure) {
        assert!(!secure.pixel.overlaps(secure.bitstream));
        assert!(!secure.nonpixel.overlaps(secure.bitstream));
        assert!(!secure.nonpixel.overlaps(secure.pixel));
        for area in secure.areas() {
            assert!(!area.overlaps(normal));
            assert!(area.segment().end() <= normal.segment().addr.0);
            assert!(area.segment().addr.is_aligned(4096) && area.bytes().is_multiple_of(4096));
        }
        let request = banks.protection().request();
        let words = request.words();
        assert_eq!(words[0], 0);
        assert_eq!(words[1], normal.segment().addr.0);
        assert_eq!(words[2], secure.nonpixel.segment().addr.0);
        assert_eq!(words[3], u64::from(secure.nonpixel.bytes()));
    }
}

#[kani::proof]
#[kani::unwind(5)]
fn registration_checks_the_whole_frame_iova_in_the_selected_bank() {
    use crate::{ContextBanks, Work};
    let pool = |base| Arena::new(Segment::new(BusAddr(base), 0x100_0000)).unwrap();
    let normal = pool(0x8000_0000);
    let secure = Work {
        bitstream: pool(0x600_0000),
        pixel: pool(0x400_0000),
        nonpixel: pool(0x200_0000),
    };
    let banks = ContextBanks::new(normal, secure).unwrap();
    let addr: u32 = kani::any();
    let bytes: u32 = kani::any();
    let area = Arena::new(Segment::new(BusAddr(u64::from(addr)), bytes));
    let Ok(area) = area else { return };
    let decode: bool = kani::any();
    let (input, output) = if decode {
        (secure.bitstream, secure.pixel)
    } else {
        (secure.pixel, secure.bitstream)
    };
    let expected = |bank: Arena| {
        bank.base() <= addr && u64::from(addr) + u64::from(bytes) <= bank.segment().end()
    };
    assert_eq!(
        banks
            .session([normal, area, output], Some(secure), decode)
            .is_ok(),
        expected(input)
    );
    assert_eq!(
        banks
            .session([normal, input, area], Some(secure), decode)
            .is_ok(),
        expected(output)
    );
    assert_eq!(
        banks
            .session([area, input, output], Some(secure), decode)
            .is_ok(),
        expected(normal)
    );
}
