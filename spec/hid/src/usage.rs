//! Usages (HID Usage Tables 1.5; Linux `HID_UP_*`, `HID_GD_*`,
//! `HID_DG_*`): a usage is a 16-bit page and a 16-bit id, which a
//! `Usage` local item gives either whole (4 bytes) or as an id on the
//! current `Usage Page`.
//!
//! Only the pages and usages a transport or a boot-protocol driver needs
//! to recognise a device are named here; the tables themselves are data
//! for an input layer, not for a driver.

use crate::item::Item;

/// A usage: page and id.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Hash, PartialOrd, Ord)]
pub struct Usage {
    /// The usage page.
    pub page: u16,
    /// The usage id within the page.
    pub id: u16,
}

impl Usage {
    /// `page:id`.
    #[inline]
    #[must_use]
    pub const fn new(page: u16, id: u16) -> Self {
        Self { page, id }
    }

    /// The usage a `Usage` (or `Usage Minimum`/`Maximum`) local item
    /// names, on `page` unless the item carries its own (a 4-byte item,
    /// "extended usage", HID 1.11 §6.2.2.8; Linux `hid_parser_local`'s
    /// `complete_usage`).
    #[inline]
    #[must_use]
    pub fn from_item(item: &Item<'_>, page: u16) -> Self {
        let v = item.value();
        if item.data.len() == 4 {
            Self::new((v >> 16) as u16, v as u16)
        } else {
            Self::new(page, v as u16)
        }
    }

    /// The 32-bit form (`page << 16 | id`), as Linux's `hid_usage.hid`.
    #[inline]
    #[must_use]
    pub const fn raw(self) -> u32 {
        (self.page as u32) << 16 | self.id as u32
    }
}

/// Usage pages (`HID_UP_*` >> 16).
pub mod page {
    /// Generic Desktop (pointers, keyboards, axes).
    pub const GENERIC_DESKTOP: u16 = 0x01;
    /// Simulation Controls.
    pub const SIMULATION: u16 = 0x02;
    /// Keyboard/Keypad (the boot keyboard's key usages).
    pub const KEYBOARD: u16 = 0x07;
    /// LEDs.
    pub const LED: u16 = 0x08;
    /// Buttons (id = button number).
    pub const BUTTON: u16 = 0x09;
    /// Consumer (media keys).
    pub const CONSUMER: u16 = 0x0c;
    /// Digitizers (touchscreens, touchpads, pens).
    pub const DIGITIZER: u16 = 0x0d;
    /// Sensors (a sensor hub).
    pub const SENSOR: u16 = 0x20;
    /// The first vendor-defined page.
    pub const VENDOR_FIRST: u16 = 0xff00;
}

/// Generic Desktop usages (`HID_GD_*`).
pub mod desktop {
    /// Pointer.
    pub const POINTER: u16 = 0x01;
    /// Mouse.
    pub const MOUSE: u16 = 0x02;
    /// Joystick.
    pub const JOYSTICK: u16 = 0x04;
    /// Game Pad.
    pub const GAMEPAD: u16 = 0x05;
    /// Keyboard.
    pub const KEYBOARD: u16 = 0x06;
    /// Keypad.
    pub const KEYPAD: u16 = 0x07;
    /// System Multi-Axis Controller.
    pub const MULTIAXIS: u16 = 0x08;
    /// X.
    pub const X: u16 = 0x30;
    /// Y.
    pub const Y: u16 = 0x31;
    /// Z.
    pub const Z: u16 = 0x32;
    /// Wheel.
    pub const WHEEL: u16 = 0x38;
}

/// Digitizer usages (`HID_DG_*`).
pub mod digitizer {
    /// Digitizer.
    pub const DIGITIZER: u16 = 0x01;
    /// Pen.
    pub const PEN: u16 = 0x02;
    /// Touch Screen.
    pub const TOUCH_SCREEN: u16 = 0x04;
    /// Touch Pad.
    pub const TOUCH_PAD: u16 = 0x05;
    /// Tip Switch.
    pub const TIP_SWITCH: u16 = 0x42;
    /// Contact Identifier.
    pub const CONTACT_ID: u16 = 0x51;
    /// Contact Count.
    pub const CONTACT_COUNT: u16 = 0x54;
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::item::Items;

    #[test]
    fn short_and_extended_usages() {
        // Usage (Mouse) on Generic Desktop; then an extended Digitizer:Touch Pad.
        let mut it = Items::new(&[0x09, 0x02, 0x0b, 0x05, 0x00, 0x0d, 0x00]);
        let u = Usage::from_item(&it.next().unwrap().unwrap(), page::GENERIC_DESKTOP);
        assert_eq!(u, Usage::new(page::GENERIC_DESKTOP, desktop::MOUSE));
        assert_eq!(u.raw(), 0x0001_0002);
        let e = Usage::from_item(&it.next().unwrap().unwrap(), page::GENERIC_DESKTOP);
        assert_eq!(e, Usage::new(page::DIGITIZER, digitizer::TOUCH_PAD));
    }
}
