//! The HID class descriptor (HID 1.11 6.2.1; Linux `struct hid_descriptor`
//! in `include/linux/hid.h`), with the `usbhid_parse` fix-up for a wrong
//! `bNumDescriptors`.

use pure_hw::ByteSource;

use super::ch9::descriptor;

/// The fixed part of the HID descriptor plus the report descriptor's
/// entry (what `usbhid_parse` reads).
#[derive(Debug, Clone, Copy, PartialEq, Eq, Default, Hash)]
pub struct HidDescriptor {
    /// bcdHID.
    pub hid_version: u16,
    /// bCountryCode.
    pub country_code: u8,
    /// bNumDescriptors, after the fix-up.
    pub num_descriptors: u8,
    /// `rpt_desc.bDescriptorType` (normally HID_REPORT, 0x22).
    pub report_type: u8,
    /// `rpt_desc.wDescriptorLength`.
    pub report_length: u16,
}

impl HidDescriptor {
    /// `sizeof(struct hid_descriptor)`: the header with one class
    /// descriptor entry.
    pub const SIZE: usize = 9;
    /// `sizeof(struct hid_class_descriptor)`.
    pub const CLASS_ENTRY_SIZE: usize = 3;
    /// `HID_MAX_DESCRIPTOR_SIZE`: the longest report descriptor accepted.
    pub const MAX_REPORT_SIZE: u16 = 4096;

    /// Parse as `usbhid_parse` does: type must be HID; `bLength` must be
    /// `9 + 3 * (bNumDescriptors - 1)`, else if `bLength >= 9` the count is
    /// recomputed from the length ("fixing wrong optional hid class
    /// descriptors count"), else the descriptor is invalid. `None` also for
    /// a report length of 0 or above 4096 ("weird size of report
    /// descriptor").
    #[must_use]
    pub fn parse<B: ByteSource + ?Sized>(b: &B) -> Option<Self> {
        if b.len() < Self::SIZE || b.u8_at(1) != descriptor::HID {
            return None;
        }
        let blen = usize::from(b.u8_at(0));
        let mut num = b.u8_at(5);
        if num == 0 || blen != Self::SIZE + (usize::from(num) - 1) * Self::CLASS_ENTRY_SIZE {
            if blen < Self::SIZE {
                return None;
            }
            num = ((blen - Self::SIZE) / Self::CLASS_ENTRY_SIZE + 1) as u8;
        }
        let report_type = b.u8_at(6);
        let report_length = if report_type == descriptor::HID_REPORT {
            b.u16_at(7)
        } else {
            0
        };
        if report_length == 0 || report_length > Self::MAX_REPORT_SIZE {
            return None;
        }
        Some(Self {
            hid_version: b.u16_at(2),
            country_code: b.u8_at(4),
            num_descriptors: num,
            report_type,
            report_length,
        })
    }

    /// Encode the 9-byte form with one report descriptor entry.
    #[must_use]
    pub fn to_bytes(&self) -> [u8; Self::SIZE] {
        let v = self.hid_version.to_le_bytes();
        let l = self.report_length.to_le_bytes();
        [
            Self::SIZE as u8,
            descriptor::HID,
            v[0],
            v[1],
            self.country_code,
            1,
            descriptor::HID_REPORT,
            l[0],
            l[1],
        ]
    }
}

/// Find the HID descriptor among an interface's extra descriptors (the
/// bytes between the interface descriptor and its first endpoint), as
/// `usb_get_extra_descriptor(interface, HID_DT_HID, ..)` does.
#[must_use]
pub fn find_in_extra(extra: &[u8]) -> Option<HidDescriptor> {
    super::ch9::DescriptorIter::new(extra)
        .find(|(t, _)| *t == descriptor::HID)
        .and_then(|(_, d)| HidDescriptor::parse(d))
}

// ---------------------------------------------------------------------
// Boot protocol (HID 1.11 appendix B; Linux `usbkbd.c`, `usbmouse.c`).
// ---------------------------------------------------------------------

/// Interface subclass/protocol values (`USB_INTERFACE_SUBCLASS_BOOT`,
/// `USB_INTERFACE_PROTOCOL_KEYBOARD`/`MOUSE`).
pub mod boot {
    /// `USB_INTERFACE_SUBCLASS_BOOT`.
    pub const SUBCLASS_BOOT: u8 = 1;
    /// `USB_INTERFACE_PROTOCOL_KEYBOARD`.
    pub const PROTOCOL_KEYBOARD: u8 = 1;
    /// `USB_INTERFACE_PROTOCOL_MOUSE`.
    pub const PROTOCOL_MOUSE: u8 = 2;
}

/// HID class requests (`HID_REQ_*` in `include/linux/hid.h`).
pub mod request {
    /// GET_REPORT.
    pub const GET_REPORT: u8 = 0x01;
    /// GET_IDLE.
    pub const GET_IDLE: u8 = 0x02;
    /// GET_PROTOCOL.
    pub const GET_PROTOCOL: u8 = 0x03;
    /// SET_REPORT.
    pub const SET_REPORT: u8 = 0x09;
    /// SET_IDLE.
    pub const SET_IDLE: u8 = 0x0a;
    /// SET_PROTOCOL.
    pub const SET_PROTOCOL: u8 = 0x0b;
}

/// Report types for GET/SET_REPORT `wValue` high byte (`HID_*_REPORT` + 1).
pub mod report_type {
    /// Input.
    pub const INPUT: u8 = 1;
    /// Output (keyboard LEDs).
    pub const OUTPUT: u8 = 2;
    /// Feature.
    pub const FEATURE: u8 = 3;
}

/// `bmRequestType` for a class request to an interface, host to device.
const RT_CLASS_INTF_OUT: u8 =
    super::ch9::DIR_OUT | super::ch9::TYPE_CLASS | super::ch9::RECIP_INTERFACE;

/// SET_IDLE(duration in 4 ms units, report id) (`hid_set_idle`).
#[must_use]
pub const fn set_idle(interface: u8, duration_4ms: u8, report_id: u8) -> super::ch9::SetupPacket {
    super::ch9::SetupPacket::new(
        RT_CLASS_INTF_OUT,
        request::SET_IDLE,
        ((duration_4ms as u16) << 8) | report_id as u16,
        interface as u16,
        0,
    )
}

/// SET_PROTOCOL: 0 = boot, 1 = report (HID 1.11 7.2.6).
#[must_use]
pub const fn set_protocol(interface: u8, boot: bool) -> super::ch9::SetupPacket {
    super::ch9::SetupPacket::new(
        RT_CLASS_INTF_OUT,
        request::SET_PROTOCOL,
        if boot { 0 } else { 1 },
        interface as u16,
        0,
    )
}

/// SET_REPORT(output, id 0) with a one-byte LED payload, as `usb_kbd_probe`
/// fills `kbd->cr` (`bRequest 0x09`, `wValue 0x200`, `wLength 1`).
#[must_use]
pub const fn set_leds(interface: u8) -> super::ch9::SetupPacket {
    super::ch9::SetupPacket::new(
        RT_CLASS_INTF_OUT,
        request::SET_REPORT,
        (report_type::OUTPUT as u16) << 8,
        interface as u16,
        1,
    )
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
    events: [KeyEvent; MAX_KEY_EVENTS],
    len: u8,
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
        // A usage repeated within one report is one key (the input core
        // drops Linux's second report of it).
        for i in 0..6 {
            let o = old.keys[i];
            if o > 3 && !new.has(o) && !old.keys[..i].contains(&o) {
                ev.push(o, false);
            }
            let n = new.keys[i];
            if n > 3 && !old.has(n) && !new.keys[..i].contains(&n) {
                ev.push(n, true);
            }
        }
        ev
    }

    #[inline]
    fn push(&mut self, usage: u8, pressed: bool) {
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
    fn class_requests() {
        assert_eq!(set_idle(0, 0, 0).to_bytes(), [0x21, 0x0a, 0, 0, 0, 0, 0, 0]);
        assert_eq!(
            set_protocol(1, true).to_bytes(),
            [0x21, 0x0b, 0, 0, 1, 0, 0, 0]
        );
        assert_eq!(set_leds(0).to_bytes(), [0x21, 0x09, 0, 2, 0, 0, 1, 0]);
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

    #[test]
    fn qemu_keyboard_descriptor_and_fixups() {
        // QEMU usb-kbd: bcdHID 1.11, country 0, one report descriptor of 63 bytes.
        let d = [9u8, 0x21, 0x11, 0x01, 0x00, 0x01, 0x22, 63, 0];
        let h = HidDescriptor::parse(&d).unwrap();
        assert_eq!(h.report_length, 63);
        assert_eq!(h.hid_version, 0x0111);
        assert_eq!(h.num_descriptors, 1);
        assert_eq!(h.to_bytes(), d);
        // Wrong bNumDescriptors (says 3, length says 1): recomputed.
        let bad = [9u8, 0x21, 0x11, 0x01, 0x00, 0x03, 0x22, 63, 0];
        assert_eq!(HidDescriptor::parse(&bad).unwrap().num_descriptors, 1);
        // Zero report length is weird.
        let zero = [9u8, 0x21, 0x11, 0x01, 0x00, 0x01, 0x22, 0, 0];
        assert_eq!(HidDescriptor::parse(&zero), None);
        // Too long.
        let big = [9u8, 0x21, 0x11, 0x01, 0x00, 0x01, 0x22, 0x01, 0x10];
        assert_eq!(HidDescriptor::parse(&big), None);
        // Found among extra descriptors after a vendor one.
        let mut extra = [5u8, 0x24, 1, 2, 3].to_vec();
        extra.extend_from_slice(&d);
        assert_eq!(find_in_extra(&extra), Some(h));
    }

    proptest! {
        #[test]
        fn roundtrip(ver: u16, cc: u8, len in 1u16..=4096) {
            let h = HidDescriptor { hid_version: ver, country_code: cc, num_descriptors: 1, report_type: descriptor::HID_REPORT, report_length: len };
            prop_assert_eq!(HidDescriptor::parse(&h.to_bytes()), Some(h));
        }
    }
}
