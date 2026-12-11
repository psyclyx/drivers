//! Explicit feedback values (USB 2.0 5.12.4.2; UAC1 3.7.2.2) and the
//! Q16.16 nominal rates `sound/usb/endpoint.c` compares them with.
//!
//! A full-speed device reports samples per frame in 10.14 fixed point in 3
//! bytes; a high-speed device samples per microframe in 16.16 in 4 bytes.
//! Many devices get this wrong, which is why the driver detects the
//! format from the first value (see `crate::packet::Feedback`). Here is
//! only the byte-level decode and the conversions.

/// `get_usb_full_speed_rate`: `rate / 1000` samples per frame in Q16.16,
/// rounded (`((rate << 13) + 62) / 125`). Linux computes in 32 bits and
/// overflows above about 524 kHz; this one saturates instead.
#[inline]
#[must_use]
pub const fn full_speed_rate(rate: u32) -> u32 {
    let v = ((rate as u64) << 13).saturating_add(62) / 125;
    if v > u32::MAX as u64 {
        u32::MAX
    } else {
        v as u32
    }
}

/// `get_usb_high_speed_rate`: `rate / 8000` samples per microframe in
/// Q16.16, rounded (`((rate << 10) + 62) / 125`).
#[inline]
#[must_use]
pub const fn high_speed_rate(rate: u32) -> u32 {
    let v = ((rate as u64) << 10).saturating_add(62) / 125;
    if v > u32::MAX as u64 {
        u32::MAX
    } else {
        v as u32
    }
}

/// The raw feedback value of a sync packet of `len` bytes
/// (`snd_usb_handle_sync_urb`): fewer than 3 bytes is no value; 3 bytes
/// keep 24 bits, 4 or more keep 28; zero is no value.
#[inline]
#[must_use]
pub const fn decode(bytes: [u8; 4], len: u32) -> Option<u32> {
    if len < 3 {
        return None;
    }
    let mut f = u32::from_le_bytes(bytes);
    f &= if len == 3 { 0x00ff_ffff } else { 0x0fff_ffff };
    if f == 0 { None } else { Some(f) }
}

/// A full-speed feedback value for `rate` Hz: 10.14 samples per frame in
/// 3 bytes (what a correct device sends).
#[must_use]
pub const fn encode_full_speed(rate_milli_hz: u64) -> [u8; 3] {
    // samples/frame = rate / 1000; in 10.14: rate * 2^14 / 1000, and the
    // rate is given in mHz for sub-hertz drift.
    let v = (rate_milli_hz << 14) / 1_000_000;
    [v as u8, (v >> 8) as u8, (v >> 16) as u8]
}

/// A high-speed feedback value: 16.16 samples per microframe in 4 bytes.
#[must_use]
pub const fn encode_high_speed(rate_milli_hz: u64) -> [u8; 4] {
    let v = (rate_milli_hz << 16) / 8_000_000;
    (v as u32).to_le_bytes()
}

#[cfg(test)]
mod tests {
    use super::*;
    use proptest::prelude::*;

    #[test]
    fn linux_values() {
        // 48 kHz: 48 samples per frame = 0x30_0000 in Q16.16, 6 per
        // microframe = 0x6_0000.
        assert_eq!(full_speed_rate(48000), 0x30_0000);
        assert_eq!(high_speed_rate(48000), 0x6_0000);
        // 44.1 kHz: 44.1 per frame.
        assert_eq!(full_speed_rate(44100), 2_890_138);
        assert_eq!(decode([0, 0, 0x0c, 0xff], 3), Some(0x0c_0000));
        assert_eq!(decode([0, 0, 0x06, 0xf0], 4), Some(0x6_0000));
        assert_eq!(decode([1, 2, 3, 4], 2), None);
        assert_eq!(decode([0, 0, 0, 0x10], 4), None);
        assert_eq!(encode_full_speed(48_000_000), [0, 0, 0x0c]);
        assert_eq!(encode_high_speed(48_000_000), [0, 0, 6, 0]);
    }

    proptest! {
        /// The conversions are the Linux formulas wherever those do not
        /// overflow, and monotonic everywhere.
        #[test]
        fn rates_match_linux(rate in 0u32..500_000, d in 0u32..1000) {
            prop_assert_eq!(full_speed_rate(rate), ((rate << 13) + 62) / 125);
            prop_assert_eq!(high_speed_rate(rate), ((rate << 10) + 62) / 125);
            prop_assert!(full_speed_rate(rate) <= full_speed_rate(rate + d));
            prop_assert!(high_speed_rate(rate) * 8 <= full_speed_rate(rate) + 8);
        }

        /// Decoding keeps 24 or 28 bits, and a value a correct device
        /// encodes decodes to within one LSB of the nominal Q16.16 rate
        /// after the 10.14 -> 16.16 shift.
        #[test]
        fn decode_masks(b: [u8; 4], len in 0u32..8, rate in 8000u32..200_000) {
            if let Some(f) = decode(b, len) {
                prop_assert!(len >= 3 && f != 0);
                let lim: u32 = if len == 3 { 1 << 24 } else { 1 << 28 };
                prop_assert!(f < lim);
            }
            let fs = encode_full_speed(u64::from(rate) * 1000);
            let mut b4 = [0u8; 4];
            b4[..3].copy_from_slice(&fs);
            let f = decode(b4, 3).unwrap() << 2;
            prop_assert!(f.abs_diff(full_speed_rate(rate)) <= 4);
            let hs = decode(encode_high_speed(u64::from(rate) * 1000), 4).unwrap();
            prop_assert!(hs.abs_diff(high_speed_rate(rate)) <= 1);
        }
    }
}
