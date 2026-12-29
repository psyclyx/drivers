//! HID over USB: what the class specification (`halos-hid`) leaves to the
//! transport. The setup packets that carry the class requests (`bRequest`
//! from [`Request::usb`], `bmRequestType` class/interface) and finding the
//! HID descriptor among an interface's extra descriptors.
//!
//! The codecs themselves (boot keyboard and mouse reports, key-transition
//! diffing, the LED bits, the usage → keycode table, the HID descriptor
//! with `usbhid_parse`'s fix-up) are `halos-hid`'s, the same ones I2C-HID
//! uses; they are re-exported here so a USB caller names them in one
//! place.

pub use ::hid::boot::{
    KeyEvent, KeyEvents, KeyboardReport, MAX_KEY_EVENTS, MouseReport, USB_KBD_KEYCODE, led,
};
pub use ::hid::class::{HidDescriptor, Protocol, Request};
pub use ::hid::report::ReportType;

use super::ch9::{DIR_OUT, RECIP_INTERFACE, SetupPacket, TYPE_CLASS, descriptor};

/// Interface subclass/protocol values (`USB_INTERFACE_SUBCLASS_BOOT`,
/// `USB_INTERFACE_PROTOCOL_KEYBOARD`/`MOUSE`).
pub use ::hid::boot::interface as boot;

/// `bmRequestType` for a class request to an interface, host to device.
const RT_CLASS_INTF_OUT: u8 = DIR_OUT | TYPE_CLASS | RECIP_INTERFACE;

/// Find the HID descriptor among an interface's extra descriptors (the
/// bytes between the interface descriptor and its first endpoint), as
/// `usb_get_extra_descriptor(interface, HID_DT_HID, ..)` does.
#[must_use]
pub fn find_in_extra(extra: &[u8]) -> Option<HidDescriptor> {
    super::ch9::DescriptorIter::new(extra)
        .find(|(t, _)| *t == descriptor::HID)
        .and_then(|(_, d)| HidDescriptor::parse(d))
}

/// SET_IDLE(duration in 4 ms units, report id) (`hid_set_idle`).
#[must_use]
pub const fn set_idle(interface: u8, duration_4ms: u8, report_id: u8) -> SetupPacket {
    SetupPacket::new(
        RT_CLASS_INTF_OUT,
        Request::SetIdle.usb(),
        ((duration_4ms as u16) << 8) | report_id as u16,
        interface as u16,
        0,
    )
}

/// SET_PROTOCOL: boot or report (HID 1.11 7.2.6).
#[must_use]
pub const fn set_protocol(interface: u8, boot: bool) -> SetupPacket {
    let p = if boot {
        Protocol::Boot
    } else {
        Protocol::Report
    };
    SetupPacket::new(
        RT_CLASS_INTF_OUT,
        Request::SetProtocol.usb(),
        p as u16,
        interface as u16,
        0,
    )
}

/// SET_REPORT(output, id 0) with a one-byte LED payload, as `usb_kbd_probe`
/// fills `kbd->cr` (`bRequest 0x09`, `wValue 0x200`, `wLength 1`).
#[must_use]
pub const fn set_leds(interface: u8) -> SetupPacket {
    SetupPacket::new(
        RT_CLASS_INTF_OUT,
        Request::SetReport.usb(),
        (ReportType::Output.bits() as u16) << 8,
        interface as u16,
        1,
    )
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn class_requests() {
        assert_eq!(set_idle(0, 0, 0).to_bytes(), [0x21, 0x0a, 0, 0, 0, 0, 0, 0]);
        assert_eq!(
            set_protocol(1, true).to_bytes(),
            [0x21, 0x0b, 0, 0, 1, 0, 0, 0]
        );
        assert_eq!(
            set_protocol(1, false).to_bytes(),
            [0x21, 0x0b, 1, 0, 1, 0, 0, 0]
        );
        assert_eq!(set_leds(0).to_bytes(), [0x21, 0x09, 0, 2, 0, 0, 1, 0]);
    }

    #[test]
    fn hid_descriptor_found_among_extra_descriptors() {
        // QEMU usb-kbd: bcdHID 1.11, country 0, one report descriptor of 63 bytes.
        let d = [9u8, 0x21, 0x11, 0x01, 0x00, 0x01, 0x22, 63, 0];
        let h = HidDescriptor::parse(&d[..]).unwrap();
        assert_eq!(h.report_length, 63);
        // After a vendor descriptor.
        let mut extra = [5u8, 0x24, 1, 2, 3].to_vec();
        extra.extend_from_slice(&d);
        assert_eq!(find_in_extra(&extra), Some(h));
        // A truncated one is not found.
        assert_eq!(find_in_extra(&extra[..9]), None);
    }
}
