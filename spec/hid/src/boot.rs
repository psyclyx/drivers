//! The boot protocol (HID 1.11 Appendix B; Linux `usbkbd.c`,
//! `usbmouse.c`): the fixed 8-byte keyboard report and the 3–4-byte mouse
//! report a device sends in [`Protocol::Boot`](crate::Protocol::Boot), the
//! keyboard's LED output report, and the key transitions between two
//! keyboard reports. Firmware and early-boot input use these without a
//! report-descriptor parser.

use hw::ByteSource;

/// The interface subclass and protocol codes that mark a boot device
/// (HID 1.11 §4.2–4.3; Linux `USB_INTERFACE_SUBCLASS_BOOT`,
/// `USB_INTERFACE_PROTOCOL_KEYBOARD`/`MOUSE`).
pub mod interface {
    /// `bInterfaceSubClass`: supports the boot protocol.
    pub const SUBCLASS_BOOT: u8 = 1;
    /// `bInterfaceProtocol`: a keyboard.
    pub const PROTOCOL_KEYBOARD: u8 = 1;
    /// `bInterfaceProtocol`: a mouse.
    pub const PROTOCOL_MOUSE: u8 = 2;
}

/// Keyboard LED bits of the boot output report (`usb_kbd_event`).
pub mod led {
    /// Num Lock.
    pub const NUM_LOCK: u8 = 1 << 0;
    /// Caps Lock.
    pub const CAPS_LOCK: u8 = 1 << 1;
    /// Scroll Lock.
    pub const SCROLL_LOCK: u8 = 1 << 2;
    /// Compose.
    pub const COMPOSE: u8 = 1 << 3;
    /// Kana.
    pub const KANA: u8 = 1 << 4;
}

/// Linux `usb_kbd_keycode[]`: HID usage (keyboard page) to Linux input
/// keycode (`KEY_*`); 0 = no mapping. Usages 224..=231 are the eight
/// modifier bits.
pub const USB_KBD_KEYCODE: [u8; 256] = [
    0, 0, 0, 0, 30, 48, 46, 32, 18, 33, 34, 35, 23, 36, 37, 38, //
    50, 49, 24, 25, 16, 19, 31, 20, 22, 47, 17, 45, 21, 44, 2, 3, //
    4, 5, 6, 7, 8, 9, 10, 11, 28, 1, 14, 15, 57, 12, 13, 26, //
    27, 43, 43, 39, 40, 41, 51, 52, 53, 58, 59, 60, 61, 62, 63, 64, //
    65, 66, 67, 68, 87, 88, 99, 70, 119, 110, 102, 104, 111, 107, 109, 106, //
    105, 108, 103, 69, 98, 55, 74, 78, 96, 79, 80, 81, 75, 76, 77, 71, //
    72, 73, 82, 83, 86, 127, 116, 117, 183, 184, 185, 186, 187, 188, 189, 190, //
    191, 192, 193, 194, 134, 138, 130, 132, 128, 129, 131, 137, 133, 135, 136, 113, //
    115, 114, 0, 0, 0, 121, 0, 89, 93, 124, 92, 94, 95, 0, 0, 0, //
    122, 123, 90, 91, 85, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, //
    0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, //
    0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, //
    0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, //
    0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, //
    29, 42, 56, 125, 97, 54, 100, 126, 164, 166, 165, 163, 161, 115, 114, 113, //
    150, 158, 159, 128, 136, 177, 178, 176, 142, 152, 173, 140, 0, 0, 0, 0, //
];

/// The HID usage (keyboard page) of a Linux input keycode, the other way
/// round through [`USB_KBD_KEYCODE`]: for a keyboard that is not at HID and
/// whose driver says keycodes (`halos-i8042`). Where several usages have the
/// same keycode it is the lowest. `None` for a keycode that no usage has.
#[must_use]
pub fn usage_of_keycode(keycode: u16) -> Option<u8> {
    let keycode = u8::try_from(keycode).ok().filter(|k| *k != 0)?;
    (0..=u8::MAX).find(|u| USB_KBD_KEYCODE[usize::from(*u)] == keycode)
}

/// The 8-byte boot keyboard input report: modifier bits, a reserved byte,
/// six key usages (HID 1.11 B.1).
#[derive(Debug, Clone, Copy, PartialEq, Eq, Default, Hash)]
pub struct KeyboardReport {
    /// Modifier bits (bit `i` = usage `224 + i`: LCtrl, LShift, LAlt,
    /// LGUI, RCtrl, RShift, RAlt, RGUI).
    pub modifiers: u8,
    /// Key usages; 0 = none, 1 = ErrorRollOver, 2 = POSTFail, 3 = ErrorUndefined.
    pub keys: [u8; 6],
}

impl KeyboardReport {
    /// Report length.
    pub const SIZE: usize = 8;

    /// Decode; a report shorter than 8 bytes has its missing keys as 0
    /// (the URB buffer is zeroed before each transfer in Linux).
    #[inline]
    #[must_use]
    pub fn parse<B: ByteSource + ?Sized>(b: &B) -> Self {
        let at = |i: usize| if i < b.len() { b.u8_at(i) } else { 0 };
        Self {
            modifiers: at(0),
            keys: [at(2), at(3), at(4), at(5), at(6), at(7)],
        }
    }

    /// Encode.
    #[inline]
    #[must_use]
    pub const fn to_bytes(&self) -> [u8; Self::SIZE] {
        let k = self.keys;
        [self.modifiers, 0, k[0], k[1], k[2], k[3], k[4], k[5]]
    }

    /// Is `usage` among the keys (`memscan(.., usage, 6)`)?
    #[inline]
    #[must_use]
    pub fn has(&self, usage: u8) -> bool {
        self.keys.contains(&usage)
    }

    /// The key in a slot, if `other` does not have it. A usage repeated
    /// within one report is one key, in its first slot (the input core drops
    /// Linux's second report of it).
    #[inline]
    pub(crate) fn only_here(self, slot: usize, other: Self) -> Option<u8> {
        let k = self.keys[slot];
        (k > 3 && !other.has(k) && !self.keys[..slot].contains(&k)).then_some(k)
    }
}

/// One key transition, in Linux input terms.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Hash)]
pub struct KeyEvent {
    /// HID usage (keyboard page).
    pub usage: u8,
    /// Linux keycode (`usb_kbd_keycode[usage]`); 0 for an unknown usage
    /// (Linux logs "Unknown key (scancode %#x) pressed/released").
    pub keycode: u8,
    /// Pressed (`true`) or released.
    pub pressed: bool,
}

/// At most 8 modifier transitions plus 6 releases plus 6 presses.
pub const MAX_KEY_EVENTS: usize = 20;

/// The transitions between two reports, in `usb_kbd_irq` order: the
/// modifier bits first, then for each of the six slots the release of
/// the old key and the press of the new one. A key usage of 3 or below
/// (none, rollover, POST fail, undefined) is never a transition, so a
/// rollover report releases every held key like Linux does.
///
/// Linux reports every modifier bit each time and lets the input core
/// drop repeats; here only modifier *changes* are events, which is what
/// the input core delivers. A modifier usage (0xE0..=0xE7) in the key
/// array is outside the boot layout; it is diffed as an ordinary key, so
/// its events may interleave with the modifier bit's, as in Linux.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct KeyEvents {
    pub(crate) events: [KeyEvent; MAX_KEY_EVENTS],
    pub(crate) len: u8,
}

impl KeyEvents {
    /// Diff `old` → `new`.
    #[must_use]
    pub fn diff(old: &KeyboardReport, new: &KeyboardReport) -> Self {
        let mut ev = Self {
            events: [KeyEvent {
                usage: 0,
                keycode: 0,
                pressed: false,
            }; MAX_KEY_EVENTS],
            len: 0,
        };
        let changed = old.modifiers ^ new.modifiers;
        for i in 0..8 {
            if changed & (1 << i) != 0 {
                ev.push(224 + i, new.modifiers & (1 << i) != 0);
            }
        }
        for i in 0..6 {
            if let Some(k) = old.only_here(i, *new) {
                ev.push(k, false);
            }
            if let Some(k) = new.only_here(i, *old) {
                ev.push(k, true);
            }
        }
        ev
    }

    #[inline]
    pub(crate) fn push(&mut self, usage: u8, pressed: bool) {
        // Cannot overflow: 8 + 6 + 6 pushes at most.
        if let Some(slot) = self.events.get_mut(usize::from(self.len)) {
            *slot = KeyEvent {
                usage,
                keycode: USB_KBD_KEYCODE[usize::from(usage)],
                pressed,
            };
            self.len += 1;
        }
    }

    /// The events.
    #[inline]
    #[must_use]
    pub fn as_slice(&self) -> &[KeyEvent] {
        &self.events[..usize::from(self.len)]
    }

    /// Number of events.
    #[inline]
    #[must_use]
    pub const fn len(&self) -> usize {
        self.len as usize
    }

    /// No transitions.
    #[inline]
    #[must_use]
    pub const fn is_empty(&self) -> bool {
        self.len == 0
    }
}

/// Boot mouse report (`usb_mouse_irq`): buttons and relative motion.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Default, Hash)]
pub struct MouseReport {
    /// Buttons: bit 0 left, 1 right, 2 middle, 3 side, 4 extra.
    pub buttons: u8,
    /// `REL_X`.
    pub dx: i8,
    /// `REL_Y`.
    pub dy: i8,
    /// `REL_WHEEL` (byte 3; 0 for a 3-byte report).
    pub wheel: i8,
}

impl MouseReport {
    /// Bytes `usb_mouse_probe` asks for (8; boot mice send 3 or 4).
    pub const SIZE: usize = 8;

    /// Decode the first four bytes (missing bytes are 0).
    #[inline]
    #[must_use]
    pub fn parse<B: ByteSource + ?Sized>(b: &B) -> Self {
        let at = |i: usize| if i < b.len() { b.u8_at(i) } else { 0 };
        Self {
            buttons: at(0) & 0x1f,
            dx: at(1).cast_signed(),
            dy: at(2).cast_signed(),
            wheel: at(3).cast_signed(),
        }
    }

    /// Encode as a 4-byte report.
    #[inline]
    #[must_use]
    pub const fn to_bytes(&self) -> [u8; 4] {
        [
            self.buttons,
            self.dx.cast_unsigned(),
            self.dy.cast_unsigned(),
            self.wheel.cast_unsigned(),
        ]
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use proptest::prelude::*;

    #[test]
    fn keycodes_go_back_to_usages() {
        // KEY_A, KEY_ENTER, KEY_BACKSLASH (also 0x32), KEY_LEFTCTRL, KEY_RIGHTALT, KEY_UP, KEY_102ND.
        let some = [
            (30, 4),
            (28, 0x28),
            (43, 0x31),
            (29, 224),
            (100, 230),
            (103, 0x52),
            (86, 0x64),
        ];
        for (keycode, usage) in some {
            assert_eq!(usage_of_keycode(keycode), Some(usage));
        }
        for keycode in 1..=u16::from(u8::MAX) {
            if let Some(u) = usage_of_keycode(keycode) {
                assert_eq!(u16::from(USB_KBD_KEYCODE[usize::from(u)]), keycode);
            }
        }
        assert_eq!((usage_of_keycode(0), usage_of_keycode(0x11e)), (None, None));
    }
    #[test]
    fn keyboard_diff_like_usb_kbd_irq() {
        let none = KeyboardReport::default();
        // 'a' (usage 4 → KEY_A 30) with left shift.
        let a = KeyboardReport {
            modifiers: 0x02,
            keys: [4, 0, 0, 0, 0, 0],
        };
        let ev = KeyEvents::diff(&none, &a);
        assert_eq!(
            ev.as_slice(),
            &[
                KeyEvent {
                    usage: 225,
                    keycode: 42,
                    pressed: true
                },
                KeyEvent {
                    usage: 4,
                    keycode: 30,
                    pressed: true
                },
            ]
        );
        // Same report again: nothing.
        assert!(KeyEvents::diff(&a, &a).is_empty());
        // 'a' moves slot and 'b' arrives: only 'b' pressed.
        let ab = KeyboardReport {
            modifiers: 0x02,
            keys: [5, 4, 0, 0, 0, 0],
        };
        assert_eq!(
            KeyEvents::diff(&a, &ab).as_slice(),
            &[KeyEvent {
                usage: 5,
                keycode: 48,
                pressed: true
            }]
        );
        // Rollover releases everything held.
        let roll = KeyboardReport {
            modifiers: 0x02,
            keys: [1; 6],
        };
        let ev = KeyEvents::diff(&ab, &roll);
        assert_eq!(ev.len(), 2);
        assert!(ev.as_slice().iter().all(|e| !e.pressed));
        // Unknown usage: keycode 0.
        let u = KeyboardReport {
            modifiers: 0,
            keys: [0x99, 0, 0, 0, 0, 0],
        };
        assert_eq!(KeyEvents::diff(&none, &u).as_slice()[0].keycode, 0);
        assert_eq!(KeyboardReport::parse(&a.to_bytes()[..]), a);
        assert_eq!(
            KeyboardReport::parse(&[0x01u8, 0, 4][..]).keys,
            [4, 0, 0, 0, 0, 0]
        );
    }

    #[test]
    fn mouse_report() {
        let m = MouseReport::parse(&[0xff_u8, 0xfe, 3][..]);
        assert_eq!(
            m,
            MouseReport {
                buttons: 0x1f,
                dx: -2,
                dy: 3,
                wheel: 0
            }
        );
    }

    proptest! {
        #[test]
        fn diff_replays_to_new_state(om: u8, ok in proptest::array::uniform6(0u8..12), nm: u8, nk in proptest::array::uniform6(0u8..12)) {
            let old = KeyboardReport { modifiers: om, keys: ok };
            let new = KeyboardReport { modifiers: nm, keys: nk };
            let ev = KeyEvents::diff(&old, &new);
            // Model: a pressed-set over usages > 3 and modifier usages.
            let set = |r: &KeyboardReport| {
                let mut s = [false; 256];
                for i in 0..8 { if r.modifiers & (1 << i) != 0 { s[224 + i] = true; } }
                for &k in &r.keys { if k > 3 { s[usize::from(k)] = true; } }
                s
            };
            let mut state = set(&old);
            for e in ev.as_slice() {
                prop_assert_ne!(state[usize::from(e.usage)], e.pressed, "redundant event {:?}", e);
                state[usize::from(e.usage)] = e.pressed;
            }
            prop_assert_eq!(state, set(&new));
        }

        #[test]
        fn keyboard_roundtrip(m: u8, k: [u8; 6]) {
            let r = KeyboardReport { modifiers: m, keys: k };
            prop_assert_eq!(KeyboardReport::parse(&r.to_bytes()[..]), r);
        }
    }
}
