//! The control word, the read-back command and the status byte (Intel
//! 8254 datasheet, "Programming the 8254" and "Read-Back Command").

use crate::error::Invalid;
use crate::regs::{ControlWord, ReadBack, Status};

/// One of the three counters.
#[derive(Debug, Clone, Copy, PartialEq, Eq, PartialOrd, Ord)]
pub enum Channel {
    /// Counter 0: the system tick (IRQ0).
    Ch0 = 0,
    /// Counter 1: DRAM refresh on the original PC.
    Ch1 = 1,
    /// Counter 2: the speaker, gated by port `0x61` bit 0.
    Ch2 = 2,
}

impl Channel {
    /// From an index 0..=2.
    #[inline]
    pub const fn from_index(n: u8) -> Result<Self, Invalid> {
        match n {
            0 => Ok(Channel::Ch0),
            1 => Ok(Channel::Ch1),
            2 => Ok(Channel::Ch2),
            _ => Err(Invalid::Channel(n)),
        }
    }
    /// The index 0..=2.
    #[inline]
    #[must_use]
    pub const fn index(self) -> u8 {
        self as u8
    }
    /// Byte offset of the channel's counter register (`PIT_CH0 + n`).
    #[inline]
    #[must_use]
    pub const fn offset(self) -> usize {
        self as usize
    }
}

/// The read/write selection (`RW1 RW0`).
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum Access {
    /// `00`: counter latch command (no read/write selection).
    LatchCount = 0,
    /// `01`: least significant byte only.
    Lsb = 1,
    /// `10`: most significant byte only.
    Msb = 2,
    /// `11`: least significant byte, then most significant byte.
    LsbMsb = 3,
}

impl Access {
    /// From the two-bit field.
    #[inline]
    #[must_use]
    pub const fn from_bits(b: u8) -> Self {
        match b & 3 {
            0 => Access::LatchCount,
            1 => Access::Lsb,
            2 => Access::Msb,
            _ => Access::LsbMsb,
        }
    }
    /// Bytes a count transfer takes in this selection (0 for the latch command).
    #[inline]
    #[must_use]
    pub const fn bytes(self) -> u8 {
        match self {
            Access::LatchCount => 0,
            Access::Lsb | Access::Msb => 1,
            Access::LsbMsb => 2,
        }
    }
}

/// The six counting modes (`M2 M1 M0`; `11x` aliases modes 2 and 3).
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum Mode {
    /// Mode 0: interrupt on terminal count. OUT low until the count reaches
    /// zero, then high until a new count is written. `pit_calibrate_tsc()`.
    InterruptOnTerminalCount = 0,
    /// Mode 1: hardware-retriggerable one-shot (the gate's rising edge starts it).
    HardwareOneShot = 1,
    /// Mode 2: rate generator. OUT low for one clock at the end of each
    /// period, period = count. `pit_set_periodic()`.
    RateGenerator = 2,
    /// Mode 3: square wave, half the period high and half low. What
    /// firmware leaves channel 0 in.
    SquareWave = 3,
    /// Mode 4: software-triggered strobe.
    SoftwareStrobe = 4,
    /// Mode 5: hardware-triggered strobe.
    HardwareStrobe = 5,
}

impl Mode {
    /// From the three-bit field, with the datasheet's aliases (`110` → 2,
    /// `111` → 3).
    #[inline]
    #[must_use]
    pub const fn from_bits(b: u8) -> Self {
        match b & 7 {
            0 => Mode::InterruptOnTerminalCount,
            1 => Mode::HardwareOneShot,
            2 | 6 => Mode::RateGenerator,
            3 | 7 => Mode::SquareWave,
            4 => Mode::SoftwareStrobe,
            _ => Mode::HardwareStrobe,
        }
    }
    /// Does the counter reload itself (modes 2 and 3)?
    #[inline]
    #[must_use]
    pub const fn is_periodic(self) -> bool {
        matches!(self, Mode::RateGenerator | Mode::SquareWave)
    }
}

/// A decoded control word that is not a read-back command.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct Control {
    /// Which counter.
    pub channel: Channel,
    /// Read/write selection.
    pub access: Access,
    /// Counting mode (meaningless for [`Access::LatchCount`]).
    pub mode: Mode,
    /// BCD counting.
    pub bcd: bool,
}

impl Control {
    /// The control word.
    #[inline]
    #[must_use]
    pub const fn encode(&self) -> ControlWord {
        ControlWord(
            (self.channel as u8) << 6
                | (self.access as u8) << 4
                | (self.mode as u8) << 1
                | self.bcd as u8,
        )
    }
    /// Decode a control word; `None` for the read-back command (`SC == 3`).
    #[inline]
    #[must_use]
    pub const fn decode(w: ControlWord) -> Option<Self> {
        let sc = w.0 >> 6;
        if sc == 3 {
            return None;
        }
        Some(Self {
            channel: match sc {
                0 => Channel::Ch0,
                1 => Channel::Ch1,
                _ => Channel::Ch2,
            },
            access: Access::from_bits(w.0 >> 4),
            mode: Mode::from_bits(w.0 >> 1),
            bcd: w.0 & 1 != 0,
        })
    }
    /// `pit_set_periodic()`'s word: channel 0, LSB/MSB, mode 2, binary (`0x34`).
    pub const PERIODIC_CH0: Self = Self {
        channel: Channel::Ch0,
        access: Access::LsbMsb,
        mode: Mode::RateGenerator,
        bcd: false,
    };
    /// `pit_set_oneshot()`'s word: channel 0, LSB/MSB, mode 4, binary (`0x38`).
    pub const ONESHOT_CH0: Self = Self {
        channel: Channel::Ch0,
        access: Access::LsbMsb,
        mode: Mode::SoftwareStrobe,
        bcd: false,
    };
    /// `clockevent_i8253_disable()`'s word: channel 0, LSB/MSB, mode 0 (`0x30`).
    pub const SHUTDOWN_CH0: Self = Self {
        channel: Channel::Ch0,
        access: Access::LsbMsb,
        mode: Mode::InterruptOnTerminalCount,
        bcd: false,
    };
    /// `pit_calibrate_tsc()`'s word: channel 2, LSB/MSB, mode 0 (`0xb0`).
    pub const CALIBRATE_CH2: Self = Self {
        channel: Channel::Ch2,
        access: Access::LsbMsb,
        mode: Mode::InterruptOnTerminalCount,
        bcd: false,
    };
}

/// The counter latch command for `channel` (`i8253_read()`: `outb_p(0x00,
/// PIT_MODE)` for channel 0): `SC` set, everything else zero.
#[inline]
#[must_use]
pub const fn latch_command(channel: Channel) -> ControlWord {
    ControlWord((channel as u8) << 6)
}

/// The read-back command (8254 only): latch the count and/or the status of
/// a set of counters at once.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct ReadBackCmd {
    /// Latch the counts.
    pub count: bool,
    /// Latch the status bytes.
    pub status: bool,
    /// Bit `n` selects counter `n` (bits 0..=2).
    pub channels: u8,
}

impl ReadBackCmd {
    /// Status of one channel, count untouched.
    #[inline]
    #[must_use]
    pub const fn status_of(channel: Channel) -> Self {
        Self {
            count: false,
            status: true,
            channels: 1 << (channel as u8),
        }
    }
    /// The command byte: `11 !COUNT !STATUS CNT2 CNT1 CNT0 0`.
    #[inline]
    #[must_use]
    pub const fn encode(&self) -> ReadBack {
        ReadBack(
            0xc0 | ((!self.count as u8) << 5)
                | ((!self.status as u8) << 4)
                | ((self.channels & 7) << 1),
        )
    }
    /// Decode; `None` unless `SC == 3`.
    #[inline]
    #[must_use]
    pub const fn decode(w: ReadBack) -> Option<Self> {
        if w.0 >> 6 != 3 {
            return None;
        }
        Some(Self {
            count: w.0 & 0x20 == 0,
            status: w.0 & 0x10 == 0,
            channels: (w.0 >> 1) & 7,
        })
    }
}

/// A decoded status byte.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct StatusInfo {
    /// The OUT pin.
    pub out: bool,
    /// A count was written and not yet loaded.
    pub null_count: bool,
    /// Read/write selection the counter was programmed with.
    pub access: Access,
    /// Mode the counter was programmed with.
    pub mode: Mode,
    /// BCD counting.
    pub bcd: bool,
}

impl StatusInfo {
    /// Decode the status byte.
    #[inline]
    #[must_use]
    pub const fn decode(s: Status) -> Self {
        Self {
            out: s.0 & 0x80 != 0,
            null_count: s.0 & 0x40 != 0,
            access: Access::from_bits(s.0 >> 4),
            mode: Mode::from_bits(s.0 >> 1),
            bcd: s.0 & 1 != 0,
        }
    }
    /// The status byte (a model's view). Modes 6/7 never appear: the
    /// counter stores the canonical mode.
    #[inline]
    #[must_use]
    pub const fn encode(&self) -> Status {
        Status(
            (self.out as u8) << 7
                | (self.null_count as u8) << 6
                | (self.access as u8) << 4
                | (self.mode as u8) << 1
                | self.bcd as u8,
        )
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use proptest::prelude::*;

    #[test]
    fn linux_words() {
        assert_eq!(Control::PERIODIC_CH0.encode(), ControlWord(0x34));
        assert_eq!(Control::ONESHOT_CH0.encode(), ControlWord(0x38));
        assert_eq!(Control::SHUTDOWN_CH0.encode(), ControlWord(0x30));
        assert_eq!(Control::CALIBRATE_CH2.encode(), ControlWord(0xb0));
        assert_eq!(latch_command(Channel::Ch0), ControlWord(0x00));
        assert_eq!(latch_command(Channel::Ch2), ControlWord(0x80));
        assert_eq!(
            ReadBackCmd::status_of(Channel::Ch0).encode(),
            ReadBack(0xe2)
        );
        assert_eq!(Control::decode(ControlWord(0xe2)), None);
        assert_eq!(Mode::from_bits(6), Mode::RateGenerator);
        assert_eq!(Mode::from_bits(7), Mode::SquareWave);
        assert_eq!(Channel::from_index(3), Err(Invalid::Channel(3)));
        assert_eq!(Channel::Ch2.offset(), 2);
        assert_eq!(Access::LatchCount.bytes(), 0);
        assert_eq!(Access::LsbMsb.bytes(), 2);
        let s = StatusInfo::decode(Status(0xb6)); // OUT, mode 3, LSB/MSB
        assert!(s.out && !s.null_count && s.mode == Mode::SquareWave);
        assert_eq!(s.access, Access::LsbMsb);
    }

    proptest! {
        #[test]
        fn control_roundtrip(raw: u8) {
            match Control::decode(ControlWord(raw)) {
                None => prop_assert_eq!(raw >> 6, 3),
                Some(c) => {
                    // Modes 6/7 canonicalise to 2/3; everything else is identity.
                    let canon = if (raw >> 1) & 7 >= 6 { raw & !0x08 } else { raw };
                    prop_assert_eq!(c.encode().0, canon);
                }
            }
            if let Some(rb) = ReadBackCmd::decode(ReadBack(raw)) {
                prop_assert_eq!(rb.encode().0, raw & 0xfe);
            }
            let s = StatusInfo::decode(Status(raw));
            let canon = if (raw >> 1) & 7 >= 6 { raw & !0x08 } else { raw };
            prop_assert_eq!(s.encode().0, canon);
        }
    }
}
