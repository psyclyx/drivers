//! Pablo wire invariants.
use super::{Paths, wire::*};
use hw::BusAddr;

fn addressing() -> Addressing {
    if kani::any() {
        Addressing::Bits36
    } else {
        Addressing::Bits32
    }
}
#[kani::proof]
fn checked_dma_roundtrip() {
    let addr = BusAddr(kani::any());
    let format = addressing();
    let valid = addr.0 != 0
        && addr.0.is_multiple_of(16)
        && addr.0
            < match format {
                Addressing::Bits32 => 1 << 32,
                Addressing::Bits36 => 1 << 36,
            };
    let word = format.encode(addr);
    assert_eq!(word.is_ok(), valid);
    if let Ok(word) = word {
        assert_eq!(format.decode(word), addr);
    }
}

#[kani::proof]
fn arena_ends_representable() {
    let addr = BusAddr(kani::any());
    let format = addressing();
    let bytes: usize = kani::any();
    let base: u32 = kani::any();
    if let Ok(l) = Layout::new(format, base, addr, bytes) {
        assert!(l.capacity() > 0 && l.capacity() <= MAX_HEADERS);
        assert!(l.bytes() <= bytes);
        let last = addr.0 + l.bytes() as u64 - 1;
        assert!(
            last < match format {
                Addressing::Bits32 => 1 << 32,
                Addressing::Bits36 => 1 << 36,
            }
        );
        assert!(l.payload().is_multiple_of(16));
        assert!(base.checked_add(0xfffc).is_some());
    }
}

#[kani::proof]
fn valid_headers_roundtrip() {
    let mode = match kani::any::<u8>() {
        0 => Mode::Increment,
        1 => Mode::Repeat,
        _ => Mode::Pairs,
    };
    let header = Header {
        frame: kani::any(),
        mode,
        payload: kani::any(),
        register: kani::any(),
        words: kani::any(),
    };
    if let Ok(raw) = header.encode() {
        assert!(header.words > 0 && header.words <= 16);
        assert_eq!(raw[3].count_ones(), u32::from(header.words));
        assert_eq!(Header::decode(raw).unwrap(), header);
    }
}
#[kani::proof]
fn accepted_headers_canonical() {
    let raw = [kani::any(), kani::any(), kani::any(), kani::any()];
    if let Ok(decoded) = Header::decode(raw) {
        assert_eq!(decoded.encode().unwrap(), raw);
        assert!(decoded.mode != Mode::Pairs || decoded.words.is_multiple_of(2));
    }
}
#[kani::proof]
fn queue_entry_fields_disjoint() {
    let cmd = Command {
        address: kani::any(),
        headers: kani::any(),
        frame: kani::any(),
        groups: kani::any(),
        index: kani::any(),
    };
    if let Ok(words) = cmd.encode() {
        assert_eq!(Command::decode(words).unwrap(), cmd);
        assert_eq!(words[1] >> 16, u32::from(cmd.frame));
        assert_eq!(words[2] >> 8, u32::from(cmd.index));
    }
}
#[kani::proof]
fn burst_has_one_start_and_end() {
    let n: u8 = kani::any();
    let i: u8 = kani::any();
    let mask: u8 = kani::any();
    if let Ok(g) = groups(mask, i, n) {
        assert!(i < n && n <= 16);
        if n > 1 {
            assert_eq!(g & 1 != 0, i == 0);
            assert_eq!(g & 2 != 0, i == n - 1);
        } else {
            assert_eq!(g, mask);
        }
    }
}
#[kani::proof]
fn program_never_targets_common_banks() {
    let offset: usize = kani::any();
    let words: usize = kani::any();
    if region(offset, words).is_ok() {
        assert!(offset.is_multiple_of(4));
        assert!(words > 0);
        let end = offset + words * 4;
        assert!(offset >= 0x200 && end <= 0x300 || offset >= 0x1000 && end <= 0x10000);
    }
}
#[kani::proof]
fn path_bits_disjoint() {
    let paths = Paths {
        input: [kani::any(), kani::any()],
        output: [kani::any(), kani::any()],
        synchronize: kani::any(),
    };
    let [a, b, c, d] = paths.encode().to_le_bytes();
    assert_eq!(
        [a, b, c, d],
        [
            u8::from(paths.input[0]),
            u8::from(paths.input[1]),
            u8::from(paths.output[0]),
            u8::from(paths.output[1])
        ]
    );
}

#[kani::proof]
fn image_words_roundtrip() {
    use crate::dma::Channel;
    use hw::Reg;
    let width = addressing();
    let base = Reg::new(kani::any());
    if let Ok(channel) = Channel::new(base, width) {
        let address = BusAddr(kani::any());
        let slot: u8 = kani::any();
        let plane: u8 = kani::any();
        let header: bool = kani::any();
        let pair = channel.fields(header, plane, slot, address);
        let wide = width == Addressing::Bits36;
        let valid = slot < (if wide { 8 } else { 16 })
            && plane < (if header { 2 } else { 3 })
            && address.0 < (if wide { 1 << 36 } else { 1 << 32 });
        assert_eq!(pair.is_ok(), valid);
        if let Ok(((reg, upper), lower)) = pair {
            let first = base.offset + (if header { 0x110 } else { 0x50 }) + usize::from(plane) * 64;
            assert_eq!(reg.offset, first + usize::from(slot) * 4);
            assert!(reg.offset < 0x10000);
            assert_eq!(lower.is_some(), wide);
            if let Some((lsb, value)) = lower {
                assert!(lsb.offset < first + 64 && lsb.offset == reg.offset + 32);
                assert!(lsb.offset < 0x10000 && value <= 15);
                assert_eq!(address.0, (u64::from(upper) << 4) | u64::from(value));
            } else {
                assert_eq!(address.0, u64::from(upper));
            }
        }
    }
}
#[kani::proof]
fn yuv_field_is_disjoint() {
    use crate::dma::Yuv;
    let slot: u32 = kani::any();
    let yuv = Yuv::from_raw(slot);
    assert_eq!(yuv.is_some(), matches!(slot,0..=9|16..=21|32..=37|48..=53));
    if let Some(y) = yuv {
        assert_eq!(y.field() >> 8, slot);
        assert_eq!(y.field() & !0x3f00, 0);
        assert!(y.vertical() <= y.horizontal() && y.horizontal() <= 2);
    }
}

#[kani::proof]
fn detail_plane_is_bounded() {
    let a = kani::any::<[u32; 2]>();
    let b = kani::any::<[u32; 2]>();
    if let Some(shape) = crate::detail::Detail::new(a, b) {
        assert!(shape.pitch() >= b[0] && shape.pitch() <= 8192);
        assert_eq!(shape.pitch() & 15, 0);
        assert!(shape.high()[1] < 16384);
        assert!(shape.bytes() > 0 && shape.bytes() < 1 << 27);
    }
}
