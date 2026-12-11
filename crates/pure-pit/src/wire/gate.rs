//! Port `0x61` as `tsc.c` and `pcspkr.c` use it: channel 2's gate and the
//! speaker enable are write bits, channel 2's output is a read bit. The
//! caller owns the port (it is not a PIT register); these are the pure
//! bit manipulations.

use crate::regs::NmiSc;

/// `pit_calibrate_tsc()`: "Set the Gate high, disable speaker"
/// (`(inb(0x61) & ~0x02) | 0x01`).
#[inline]
#[must_use]
pub const fn gate_high_speaker_off(current: NmiSc) -> NmiSc {
    NmiSc((current.0 & !0x02) | 0x01)
}

/// Gate low: channel 2 stops counting (mode 0) or holds (mode 2/3).
#[inline]
#[must_use]
pub const fn gate_low(current: NmiSc) -> NmiSc {
    NmiSc(current.0 & !0x01)
}

/// `pcspkr`: gate high and speaker on (`inb(0x61) | 3`).
#[inline]
#[must_use]
pub const fn speaker_on(current: NmiSc) -> NmiSc {
    NmiSc(current.0 | 0x03)
}

/// `pcspkr`: gate low and speaker off (`inb(0x61) & 0xfc`).
#[inline]
#[must_use]
pub const fn speaker_off(current: NmiSc) -> NmiSc {
    NmiSc(current.0 & 0xfc)
}

/// Channel 2's OUT pin (`(inb(0x61) & 0x20) != 0`).
#[inline]
#[must_use]
pub const fn out2(current: NmiSc) -> bool {
    current.0 & 0x20 != 0
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn tsc_c_bits() {
        assert_eq!(gate_high_speaker_off(NmiSc(0x02)), NmiSc(0x01));
        assert_eq!(gate_high_speaker_off(NmiSc(0xfc)), NmiSc(0xfd));
        assert_eq!(gate_low(NmiSc(0x03)), NmiSc(0x02));
        assert_eq!(speaker_on(NmiSc(0x00)), NmiSc(0x03));
        assert_eq!(speaker_off(NmiSc(0xff)), NmiSc(0xfc));
        assert!(out2(NmiSc(0x20)));
        assert!(!out2(NmiSc(0xdf)));
    }
}
