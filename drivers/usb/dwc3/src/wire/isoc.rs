//! The (micro)frame arithmetic of isochronous Start Transfer
//! (`gadget.c`: `DWC3_ALIGN_FRAME()`, `__dwc3_gadget_start_isoc()`,
//! `dwc3_gadget_start_isoc_quirk()`) and the high-speed packet count of
//! an isochronous TRB (`dwc3_prepare_one_trb()`). Pure.
//!
//! The controller numbers (micro)frames with 16 bits in events and in the
//! Start Transfer parameter, but `DSTS.SOFFN` only has the low 14
//! ([`FRNUMBER_MASK`]). Linux keeps the frame number as an `unsigned int`
//! and the command takes its low 16 bits; so do these functions.

/// `DWC3_FRNUMBER_MASK`: the bits `DSTS.SOFFN` reports.
pub const FRNUMBER_MASK: u32 = 0x3fff;

/// `DWC3_ALIGN_FRAME(dep, n)`: `n` service intervals after `frame`,
/// rounded down to an interval boundary. `interval` is a power of two
/// (`dep->interval`); 0 is taken as 1.
#[must_use]
pub const fn align_frame(frame: u32, interval: u32, n: u32) -> u32 {
    let interval = if interval == 0 { 1 } else { interval };
    frame.wrapping_add(interval.wrapping_mul(n)) & !(interval - 1)
}

/// `__dwc3_gadget_start_isoc()`: the frame number of the XferNotReady
/// event (`frame`, 16 bits) brought up to date with `DSTS.SOFFN`
/// (`soffn`, 14 bits): the event's upper bits over the current lower
/// ones, plus one rollover of the 14-bit counter if it wrapped since.
#[must_use]
pub const fn refresh_frame(frame: u32, soffn: u32) -> u32 {
    let soffn = soffn & FRNUMBER_MASK;
    let rollover = soffn < (frame & FRNUMBER_MASK);
    let f = (frame & !FRNUMBER_MASK) | soffn;
    if rollover { f.wrapping_add(1 << 14) } else { f }
}

/// The `future_interval` of the `i`th Start Transfer attempt (0-based):
/// one more interval per attempt, and "at least 500us to schedule
/// transfers" for `bInterval` 1 and 2.
#[must_use]
pub const fn future_interval(attempt: u32, b_interval: u8) -> u32 {
    let mut n = attempt + 1;
    if b_interval < 3 {
        n += 3 - b_interval as u32;
    }
    n
}

/// `dwc3_gadget_start_isoc_quirk()`'s test frame for bits 15:14 =
/// `combo`: the event's low 14 bits, `combo` above them, and
/// `max(4, interval)` (micro)frames ahead.
#[must_use]
pub const fn quirk_frame(frame: u32, combo: u8, interval: u32) -> u32 {
    let ahead = if interval > 4 { interval } else { 4 };
    ((frame & FRNUMBER_MASK) | ((combo as u32 & 3) << 14)).wrapping_add(ahead)
}

/// STAR 9001202023: which bits 15:14 are right, from whether the test
/// Start Transfers with `'b00` (`test0`) and `'b01` (`test1`) passed.
/// Of the four combinations two pass (one of them two seconds late) and
/// two fail with Bus Expiry; the smaller passing one is right.
#[must_use]
pub const fn quirk_combo(test0: bool, test1: bool) -> u8 {
    match (test0, test1) {
        (false, true) => 1,
        (false, false) => 2,
        (true, false) => 3,
        (true, true) => 0,
    }
}

/// `DWC3_TRB_SIZE_PCM1` of the first TRB of a high-speed isochronous
/// request (USB 2.0 5.9.2: DATA2/DATA1/DATA0 by the number of
/// transactions in the microframe): packets in `length` bytes of
/// `maxp`-byte packets, minus one, at most 2.
#[must_use]
pub const fn hs_pcm1(length: u32, maxp: u16) -> u32 {
    let maxp = maxp as u32;
    let mut mult = 2;
    if length <= 2 * maxp {
        mult -= 1;
    }
    if length <= maxp {
        mult -= 1;
    }
    mult
}

/// `usb_endpoint_maxp_mult()`: transactions per microframe of a
/// high-speed isochronous or interrupt endpoint, from `wMaxPacketSize`
/// bits 12:11 (1..=3; the reserved value 3 reads as 4 as in Linux).
#[must_use]
pub const fn maxp_mult(max_packet_size: u16) -> u8 {
    (((max_packet_size >> 11) & 3) + 1) as u8
}

#[cfg(test)]
mod tests {
    use super::*;
    use proptest::prelude::*;

    #[test]
    fn linux_examples() {
        // bInterval 1 at high speed: interval 1, three extra frames on
        // the first attempt.
        assert_eq!(future_interval(0, 1), 3);
        assert_eq!(future_interval(4, 4), 5);
        assert_eq!(align_frame(0x1003, 8, 1), 0x1008);
        assert_eq!(align_frame(0x1000, 8, 2), 0x1010);
        assert_eq!(refresh_frame(0x8ff0, 0x3ffa), 0xbffa);
        assert_eq!(refresh_frame(0x8ff0, 0x0002), 0xc002);
        assert_eq!(quirk_frame(0xc123, 1, 1), 0x4127);
        assert_eq!(quirk_frame(0x0123, 0, 32), 0x0143);
        assert_eq!(hs_pcm1(1024, 1024), 0);
        assert_eq!(hs_pcm1(1025, 1024), 1);
        assert_eq!(hs_pcm1(3072, 1024), 2);
        assert_eq!(maxp_mult(0x1400), 3);
        assert_eq!(maxp_mult(1024), 1);
    }

    proptest! {
        /// An aligned frame is on an interval boundary, after `frame`, and
        /// less than `n + 1` intervals ahead.
        #[test]
        fn align_is_aligned(frame in 0u32..0x1_0000, e in 0u32..16, n in 1u32..8) {
            let i = 1u32 << e;
            let a = align_frame(frame, i, n);
            prop_assert_eq!(a % i, 0);
            prop_assert!(a + i > frame + i * n);
            prop_assert!(a > frame);
            prop_assert!(a <= frame + i * n);
        }

        /// The refreshed frame keeps the event's bits above 13 (plus one
        /// rollover) and takes DSTS's below, and never goes backwards.
        #[test]
        fn refresh_moves_forward(frame in 0u32..0x1_0000, soffn in 0u32..0x4000) {
            let f = refresh_frame(frame, soffn);
            prop_assert_eq!(f & FRNUMBER_MASK, soffn);
            prop_assert!(f >= frame);
            prop_assert!(f - frame < 1 << 14);
        }

        /// The combination is the smaller passing one under the model of
        /// the erratum: the right value `c` passes, `c + 1` passes (late),
        /// the other two fail.
        #[test]
        fn combo_finds_the_right_bits(c in 0u8..4) {
            let pass = |t: u8| t == c || t == (c + 1) % 4;
            prop_assert_eq!(quirk_combo(pass(0), pass(1)), c);
        }
    }
}
