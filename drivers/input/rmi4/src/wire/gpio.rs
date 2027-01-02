//! F30 and F3A: pins of the pad's chip, some of them buttons
//! (`rmi_f30.c`, `rmi_f3a.c`).

use super::bytes_for;

/// Most pins of an F30 (`RMI_F30_CTRL_MAX_REGS`).
const F30_PINS: usize = 32;
/// Most bytes of its controls (`RMI_F30_CTRL_REGS_MAX_SIZE`).
pub const F30_CONTROLS: usize = 5 * (F30_PINS / 8) + 2 * F30_PINS + 6 + 3;
/// Most bytes of the pins of an F3A (`RMI_F3A_MAX_REG_SIZE`).
pub const F3A_BYTES: usize = 16;
/// The pins that belong to a pointing stick where the pad has one with
/// buttons of its own (`TRACKSTICK_RANGE_START`, `_END`).
const STICK: core::ops::Range<u8> = 3..6;
/// Pins from here on are never buttons.
const BUTTONS: u8 = STICK.end;

/// What the two queries of an F30 say (`rmi_f30_initialize`).
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct F30 {
    what: u8,
    /// How many pins there are.
    pub pins: u8,
}

impl F30 {
    /// Decode them.
    #[must_use]
    pub const fn decode(b: [u8; 2]) -> Self {
        Self {
            what: b[0],
            pins: b[1] & 0x1f,
        }
    }
    const fn has(self, bit: u8) -> bool {
        self.what & (1 << bit) != 0
    }
    /// Its pins are inputs or outputs, not only lamps.
    #[must_use]
    pub const fn gpio(&self) -> bool {
        self.has(3)
    }
    /// Where the directions of the pins are in the controls; what they are
    /// driven to follows.
    #[must_use]
    pub fn direction(&self) -> usize {
        // Control 0 is there with pins and lamps, control 1 always.
        1 + if self.gpio() && self.has(2) {
            bytes_for(self.pins)
        } else {
            0
        }
    }
    /// Bytes of all its controls.
    #[must_use]
    pub fn controls(&self) -> usize {
        let (pins, each) = (bytes_for(self.pins), usize::from(self.pins));
        let (led, gpio) = (self.has(2), self.gpio());
        let of = |there: bool, n: usize| if there { n } else { 0 };
        of(led && gpio, pins)
            + 1
            + of(gpio, 2 * pins)
            + of(led, pins + if self.has(0) { 6 } else { 2 })
            + of(led || self.has(5), each)
            + of(self.has(1), each)
            + of(self.has(4), pins + 1)
            + of(self.has(6), 1)
    }
    /// The pins that are buttons (`rmi_f30_is_valid_button`): inputs with
    /// a pull-up. Of the first eight; no other can be one.
    #[must_use]
    pub fn valid(&self, controls: &[u8]) -> u8 {
        let at = self.direction();
        let get = |i: usize| controls.get(i).copied().unwrap_or(0);
        if self.gpio() && self.pins > 0 {
            !get(at) & get(at + bytes_for(self.pins)) & below(self.pins)
        } else {
            0
        }
    }
}

/// The buttons of an F3A: pins that exist (query 1) and are inputs
/// (control 1) (`rmi_f3a_is_valid_button`).
#[must_use]
pub const fn f3a_valid(pins: u8, exist: u8, output: u8) -> u8 {
    exist & !output & below(pins)
}

/// The bits of the first `n` pins among eight.
const fn below(n: u8) -> u8 {
    if n >= 8 { 0xff } else { (1 << n) - 1 }
}

/// Which pin is which button (`rmi_f30_map_gpios`, `rmi_f3a_map_gpios`).
/// Each list goes from the left button on.
#[derive(Debug, Clone, Copy, Default, PartialEq, Eq)]
pub struct Keys {
    pad: [Option<u8>; BUTTONS as usize],
    stick: [Option<u8>; 3],
}

/// Buttons that are down: the first bit is the left one, then the right,
/// then the middle one.
#[derive(Debug, Clone, Copy, Default, PartialEq, Eq, Hash)]
pub struct Buttons {
    /// Of the pad.
    pub pad: u8,
    /// Of the pointing stick, if they are wired to the pad.
    pub stick: u8,
}

impl Keys {
    /// With the pins that are buttons. `buttonpad`: the pad itself is the
    /// only button, whatever else is wired. `stick`: pins 3 to 5 are the
    /// pointing stick's.
    #[must_use]
    pub fn new(valid: u8, buttonpad: bool, stick: bool) -> Self {
        let mut out = Self::default();
        let (mut pads, mut sticks) = (0, 0);
        for pin in (0..BUTTONS).filter(|p| valid & (1 << p) != 0) {
            if stick && STICK.contains(&pin) {
                out.stick[sticks] = Some(pin);
                sticks += 1;
            } else if !buttonpad || pads == 0 {
                out.pad[pads] = Some(pin);
                pads += 1;
            }
        }
        out
    }
    /// How many buttons the pad has.
    #[must_use]
    pub fn pad(&self) -> usize {
        self.pad.iter().flatten().count()
    }
    /// How many the stick has.
    #[must_use]
    pub fn stick(&self) -> usize {
        self.stick.iter().flatten().count()
    }
    /// What is down, from the first byte of the pins: a pin that is low is
    /// a button that is down.
    #[must_use]
    pub fn down(&self, pins: u8) -> Buttons {
        let of = |keys: &[Option<u8>]| {
            keys.iter().enumerate().fold(0, |all, (i, pin)| match pin {
                Some(p) if pins & (1 << (p % 8)) == 0 => all | 1 << i,
                _ => all,
            })
        };
        Buttons {
            pad: of(&self.pad),
            stick: of(&self.stick),
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn controls_are_where_those_before_them_leave_them() {
        // Six pins, no lamps.
        let f = F30::decode([1 << 3, 6]);
        assert_eq!((f.direction(), f.controls()), (1, 3));
        assert_eq!(f.valid(&[0, 0b0000_0010, 0b0011_1111]), 0b0011_1101);
        // Everything, and all pins.
        let f = F30::decode([0x7f, 31]);
        assert_eq!(
            (f.direction(), f.controls()),
            (5, 4 + 1 + 8 + 10 + 62 + 5 + 1)
        );
        assert!(f.controls() <= F30_CONTROLS);
        // No pins.
        assert_eq!(F30::decode([0, 6]).valid(&[0xff; 9]), 0);
        assert_eq!(f3a_valid(6, 0xff, 0x01), 0b0011_1110);
    }

    #[test]
    fn a_clickpad_with_a_stick() {
        let k = Keys::new(0b0011_1001, true, true);
        assert_eq!((k.pad(), k.stick()), (1, 3));
        assert_eq!(k.down(0xff), Buttons::default());
        assert_eq!(k.down(0xfe), Buttons { pad: 1, stick: 0 });
        assert_eq!(k.down(0b1101_1111), Buttons { pad: 0, stick: 4 });
        // Three buttons in front of a pad.
        let k = Keys::new(0b0000_0111, false, false);
        assert_eq!(k.down(0b1111_1101).pad, 2);
        // Without a stick its pins are more buttons of the pad.
        assert_eq!(Keys::new(0b0011_1001, false, false).pad(), 4);
    }
}
