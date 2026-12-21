//! Native field ranges, latches, crop compensation and optical metadata.
use super::{
    Chip, Defect, Gain, Isocell, Orientation,
    control::{Origin, degrees},
    gain::STAGES,
};
fn chip() -> Chip {
    match kani::any::<u8>() {
        0 => Chip::Imx471,
        1 => Chip::Imx858,
        2 => Chip::Ov13b10,
        3 => Chip::Ov02b10,
        4 => Chip::Gc02m1b,
        5 => Chip::S5kgnk,
        6 => Chip::Imx858Linear,
        _ => Chip::Isocell(Isocell::S5KJN5),
    }
}
#[kani::proof]
fn sensor_defect_bit_alignment() {
    let data: u32 = kani::any();
    let i: usize = kani::any();
    let point = Defect::decode(i, data.to_be_bytes());
    assert!(point.x < 8192 && point.y < 4096);
    assert!(point.packed() == ((data << (i % 8)) >> 7));
}
#[kani::proof]
fn sensor_orientation_crop() {
    let origin = Origin {
        format: kani::any(),
        horizontal_offset: kani::any(),
        vertical_offset: kani::any(),
    };
    let o = Orientation {
        horizontal: kani::any(),
        vertical: kani::any(),
    };
    if let Ok([format, x, y]) = origin.apply(o) {
        assert!(x >= origin.horizontal_offset && y <= origin.vertical_offset);
        assert!(x - origin.horizontal_offset == u8::from(o.horizontal));
        assert!(origin.vertical_offset - y == u8::from(o.vertical));
        assert!(format & !0x38 == origin.format & !0x38);
        if o.horizontal {
            assert!(format & 8 == 0);
        }
        if o.vertical {
            assert!(format & 0x30 == 0x30);
        }
    } else {
        assert!(
            o.horizontal && origin.horizontal_offset == 255
                || o.vertical && origin.vertical_offset == 0
        );
    }
}
#[kani::proof]
fn sensor_temperature_bounds() {
    let v: u8 = kani::any();
    let t = degrees(v);
    assert!((-30..=97).contains(&t));
    if v <= 96 || v >= 227 {
        assert!(t.to_ne_bytes()[0] == v);
    }
}
#[kani::proof]
fn sensor_stream_enable_and_release() {
    let c = chip();
    let (page, g) = c.stream();
    assert!(g.enable.reg == g.release.reg);
    assert!(g.enable.value != 0 && g.release.value == 0);
    assert!(g.enable.value <= g.enable.reg.width.mask());
    if c == Chip::S5kgnk {
        assert!(g.enable.reg == super::word(0x100));
        assert!(g.enable.value == 256 && c.hold().is_none() && !c.counter());
    }
    if let Some(p) = page {
        assert!(p.reg.offset != g.enable.reg.offset);
        assert!(p.reg.offset <= c.address().mask());
        assert!(p.value <= p.reg.width.mask());
    }
    if let Some(hold) = c.hold() {
        assert!(hold.enable.reg == hold.release.reg);
        assert!(hold.enable.reg != g.enable.reg);
    }
}
#[kani::proof]
fn sensor_gnk_gain_fields() {
    let gain = Gain {
        analog: kani::any(),
        digital: kani::any(),
    };
    let encoded = gain.encode(Chip::S5kgnk);
    assert_eq!(
        encoded.is_ok(),
        (1024..=32768).contains(&gain.analog) && gain.digital == 1024
    );
    if let Ok(codes) = encoded {
        assert!((32..=1024).contains(&codes.analog));
        assert!(codes.digital == 0);
        assert!(gain.analog - u32::from(codes.analog) * 32 < 32);
    }
}

#[kani::proof]
fn sensor_sony_gain_fields() {
    let c = match kani::any::<u8>() {
        0 => Chip::Imx471,
        1 => Chip::Imx858Linear,
        _ => Chip::Imx858,
    };
    let gain = Gain {
        analog: kani::any(),
        digital: kani::any(),
    };
    if let Ok(codes) = gain.encode(c) {
        if c == Chip::Imx858Linear {
            assert!(codes.digital == 0 && gain.digital == 1024);
        } else {
            assert!(codes.digital >= 256 && codes.digital <= 4096);
        }
        assert!(codes.analog < 1024);
        if c != Chip::Imx858 {
            assert!(codes.analog <= 960);
        }
    }
}
#[kani::proof]
fn sensor_ov_gain_fields() {
    let c = if kani::any() {
        Chip::Ov13b10
    } else {
        Chip::Ov02b10
    };
    let gain = Gain {
        analog: kani::any(),
        digital: kani::any(),
    };
    if let Ok(codes) = gain.encode(c) {
        if c == Chip::Ov13b10 {
            assert!(codes.analog & 1 == 0);
            assert!(codes.analog >= 256 && codes.analog <= 3968);
            assert!(codes.digital >= 1024 && codes.digital < 4096);
        } else {
            assert!(codes.analog >= 16 && codes.analog <= 240);
            assert!(codes.digital == 0);
        }
    }
}
#[kani::proof]
#[kani::unwind(17)]
fn sensor_galaxy_stage() {
    let gain = Gain {
        analog: kani::any(),
        digital: 1024,
    };
    if let Ok(codes) = gain.encode(Chip::Gc02m1b) {
        let i = usize::from(codes.analog);
        assert!(i < 16);
        assert!(u32::from(STAGES[i]) <= gain.analog);
        if i < 15 {
            assert!(u32::from(STAGES[i + 1]) > gain.analog);
        }
        assert!(codes.digital >= 1024 && codes.digital < 2048);
    }
}

#[kani::proof]
fn sensor_gc_each_split_byte_is_safe() {
    let previous: u16 = kani::any();
    let target: u16 = kani::any();
    let initial: u16 = kani::any();
    let requested: u16 = kani::any();
    kani::assume((20..=16383).contains(&previous));
    kani::assume((20..=16383).contains(&target));
    kani::assume((4..=previous - 16).contains(&initial));
    kani::assume((4..=target - 16).contains(&requested));
    let mut period = previous;
    let mut shutter = initial;
    let mut n = 0u8;
    super::plan::gc_timing(previous, target, requested, |reg, value| {
        let dest = if reg >= 0x41 {
            &mut period
        } else {
            &mut shutter
        };
        if matches!(reg, 3 | 0x41) {
            *dest = (*dest & 255) | (u16::from(value) << 8);
        } else {
            assert!(matches!(reg, 4 | 0x42));
            *dest = (*dest & 0xff00) | u16::from(value);
        }
        assert!(period >= previous.min(target) && period <= 16383);
        assert!(shutter >= 4 && shutter <= period - 16);
        n += 1;
        Ok(())
    })
    .unwrap();
    assert!(period == target && shutter == requested);
    assert!(n <= 8);
}

#[kani::proof]
#[kani::unwind(8)]
fn sensor_shift_rounds_up_without_truncation() {
    let lines: u32 = kani::any();
    let max = 0xfffc - 48;
    match super::exposure::shifted(lines) {
        Ok((coarse, shift)) => {
            assert!(shift <= 7);
            assert!((4..=max).contains(&u32::from(coarse)));
            let effective = u32::from(coarse) << shift;
            assert!(effective >= lines && effective - lines < 1 << shift);
            assert!((shift != 0) == (lines > max));
            if shift > 1 {
                assert!(lines > (max - 1) << (shift - 1));
            }
        }
        Err(_) => assert!(!(4..=max << 7).contains(&lines)),
    }
}

#[kani::proof]
fn sensor_fdol_readout_and_frame_margin() {
    let minimum = kani::any();
    let readout = kani::any();
    let long = kani::any();
    let short = kani::any();
    let last = kani::any();
    if let Ok((frame, a, b)) = super::exposure::dual(minimum, readout, long, short, last) {
        assert!((frame | a | b) & 3 == 0);
        let total = u32::from(frame) * 2;
        let l = u32::from(a) * 2;
        let s = u32::from(b) * 2;
        assert!(total >= u32::from(minimum) && total <= 0xfffc);
        assert!(l >= s && s >= 8);
        assert!(l >= u32::from(long) && l - u32::from(long) < 8);
        assert!(s >= u32::from(short) && s - u32::from(short) < 8);
        assert!(total >= l + s + 192 && total >= l + u32::from(last) + 192);
        assert!(total >= u32::from(readout) + 48 + u32::from(last).saturating_sub(s));
    }
}

#[kani::proof]
fn sensor_reset_deadlines() {
    use hw::time::Instant;
    let at: u64 = kani::any();
    let read: u128 = kani::any();
    let stream: u128 = kani::any();
    let window = super::timing::window(Instant::from_nanos(at), read, stream);
    let fits = |ns: u128| u64::try_from(ns).ok().and_then(|n| at.checked_add(n));
    assert_eq!(
        window.is_ok(),
        fits(read).is_some() && fits(stream).is_some()
    );
    if let Ok((first, enable)) = window {
        assert!(first <= enable);
        assert_eq!(u128::from(first.as_nanos() - at), read);
        assert_eq!(u128::from(enable.as_nanos() - at), read.max(stream));
    }
}

#[kani::proof]
fn sensor_primary_covers_active_pixels() {
    use csi2::{Lanes, Link, Phy, Raw};
    let lanes = Lanes::new(Phy::Cphy, &[0, 1, 2]).unwrap();
    let depth = match kani::any::<u8>() {
        0 => Raw::Bits10,
        1 => Raw::Bits12,
        _ => Raw::Bits14,
    };
    let mode = super::Mode {
        width: kani::any(),
        height: kani::any(),
        depth,
        link: Link::new(lanes, 1).unwrap(),
        clock_hz: 1,
        line_clocks: 1,
        minimum_frame: 1,
    };
    let columns: u16 = kani::any();
    let rows: u16 = kani::any();
    if let Ok(delivery) = mode.delivered(0, columns, rows, false) {
        assert!(mode.width > 0 && mode.height > 0);
        assert!(columns >= mode.width && rows >= mode.height);
        assert_eq!(delivery.rows, rows);
        assert_eq!(depth.pixels(delivery.word_count), Some(u32::from(columns)));
        assert!(mode.covers(delivery));
    }
}

#[kani::proof]
fn sensor_native_sony_code() {
    let c = if kani::any() {
        Chip::Imx858Linear
    } else {
        Chip::Imx471
    };
    let code: u16 = kani::any();
    if let Ok(gain) = Gain::from_sony_code(c, code) {
        assert!(code <= 960);
        assert!(gain.digital == 1024);
        assert!((1024..=16 * 1024).contains(&gain.analog));
        let value = gain.encode(c).unwrap();
        assert_eq!(value.analog, code);
    }
}
