//! Device quirks: Linux `drivers/usb/core/quirks.c` (`usb_quirk_list[]`,
//! `usb_endpoint_ignore[]`, `usb_detect_quirks`) and the hub quirks of
//! `hub.c` (`hub_id_table[]`), as data keyed on `idVendor`/`idProduct`.
//!
//! [`Quirks`] bits are numerically identical to `USB_QUIRK_*` in
//! `include/linux/usb/quirks.h`. The table is in Linux's order; like
//! `usb_detect_static_quirks` every matching row contributes its flags
//! (there is one row per id here, so the OR is the row). Interface-matched
//! rows (`usb_interface_quirk_list`: Logitech UVC cameras) and the AMD
//! resume list (`usb_amd_resume_quirk_list`, keyed on the host chipset)
//! are kept as separate tables with their own lookups.

use pure_hw::flags;

flags! {
    /// Device quirks, bit-compatible with Linux `USB_QUIRK_*`.
    pub struct Quirks(u32) {
        /// String descriptors must not be fetched with a 255-byte read.
        STRING_FETCH_255 = 0, "USB_QUIRK_STRING_FETCH_255";
        /// Reset instead of resume.
        RESET_RESUME = 1, "USB_QUIRK_RESET_RESUME";
        /// Cannot handle SET_INTERFACE.
        NO_SET_INTF = 2, "USB_QUIRK_NO_SET_INTF";
        /// Cannot handle its configuration or interface strings.
        CONFIG_INTF_STRINGS = 3, "USB_QUIRK_CONFIG_INTF_STRINGS";
        /// Cannot be reset (morph devices).
        RESET = 4, "USB_QUIRK_RESET";
        /// More interface descriptors than `bNumInterfaces`; ignore the rest.
        HONOR_BNUMINTERFACES = 5, "USB_QUIRK_HONOR_BNUMINTERFACES";
        /// Needs a pause after the device descriptor (200 ms before the
        /// configuration read, 2 s after `hub_port_init`).
        DELAY_INIT = 6, "USB_QUIRK_DELAY_INIT";
        /// Interrupt `bInterval` reported as linear microframes.
        LINEAR_UFRAME_INTR_BINTERVAL = 7, "USB_QUIRK_LINEAR_UFRAME_INTR_BINTERVAL";
        /// Cannot handle DEVICE_QUALIFIER requests.
        DEVICE_QUALIFIER = 8, "USB_QUIRK_DEVICE_QUALIFIER";
        /// Spurious remote wakeups; ignore the capability.
        IGNORE_REMOTE_WAKEUP = 9, "USB_QUIRK_IGNORE_REMOTE_WAKEUP";
        /// Cannot handle Link Power Management.
        NO_LPM = 10, "USB_QUIRK_NO_LPM";
        /// Interrupt `bInterval` reported as linear frames.
        LINEAR_FRAME_INTR_BINTERVAL = 11, "USB_QUIRK_LINEAR_FRAME_INTR_BINTERVAL";
        /// Disconnect before suspend.
        DISCONNECT_SUSPEND = 12, "USB_QUIRK_DISCONNECT_SUSPEND";
        /// Pause after every control message.
        DELAY_CTRL_MSG = 13, "USB_QUIRK_DELAY_CTRL_MSG";
        /// Hub needs 100 ms more after resetting its port.
        HUB_SLOW_RESET = 14, "USB_QUIRK_HUB_SLOW_RESET";
        /// Has endpoints to ignore (`usb_endpoint_ignore[]`).
        ENDPOINT_IGNORE = 15, "USB_QUIRK_ENDPOINT_IGNORE";
        /// Short SET_ADDRESS timeout (500 ms).
        SHORT_SET_ADDRESS_REQ_TIMEOUT = 16, "USB_QUIRK_SHORT_SET_ADDRESS_REQ_TIMEOUT";
        /// Skip the BOS descriptor.
        NO_BOS = 17, "USB_QUIRK_NO_BOS";
        /// Claims zero configurations; force one.
        FORCE_ONE_CONFIG = 18, "USB_QUIRK_FORCE_ONE_CONFIG";
        /// Read the configuration descriptor with a 255-byte request.
        WINDOWS_CONFIG_REQ_SIZE = 19, "USB_QUIRK_WINDOWS_CONFIG_REQ_SIZE";
    }
}

/// `usb_quirk_list[]`: `(idVendor, idProduct, flags)`, Linux's order.
pub const USB_QUIRK_LIST: &[(u16, u16, Quirks)] = &[
    (0x0204, 0x6025, Quirks::RESET_RESUME),
    (0x0218, 0x0201, Quirks::CONFIG_INTF_STRINGS),
    (0x0218, 0x0401, Quirks::CONFIG_INTF_STRINGS),
    (0x03f0, 0x0701, Quirks::STRING_FETCH_255),
    (0x03f0, 0x3f40, Quirks::DELAY_INIT),
    (0x03f0, 0xa31d, Quirks::DISCONNECT_SUSPEND),
    (0x041e, 0x3020, Quirks::RESET_RESUME),
    (0x0424, 0x3503, Quirks::RESET_RESUME),
    (0x045e, 0x00e1, Quirks::RESET_RESUME),
    (0x045e, 0x0770, Quirks::RESET_RESUME),
    (0x045e, 0x07c6, Quirks::NO_LPM),
    (0x046a, 0x0023, Quirks::RESET_RESUME),
    (0x046d, 0x0825, Quirks::RESET_RESUME.with(Quirks::NO_LPM)),
    (0x046d, 0x082d, Quirks::DELAY_INIT),
    (0x046d, 0x0841, Quirks::DELAY_INIT),
    (0x046d, 0x0843, Quirks::DELAY_INIT),
    (0x046d, 0x085b, Quirks::DELAY_INIT),
    (0x046d, 0x085c, Quirks::DELAY_INIT),
    (0x046d, 0x0847, Quirks::DELAY_INIT),
    (0x046d, 0x0848, Quirks::DELAY_INIT),
    (0x046d, 0x0853, Quirks::DELAY_INIT),
    (0x046d, 0x086c, Quirks::NO_LPM),
    (0x046d, 0x08c1, Quirks::RESET_RESUME),
    (0x046d, 0x08c2, Quirks::RESET_RESUME),
    (0x046d, 0x08c3, Quirks::RESET_RESUME),
    (0x046d, 0x08c5, Quirks::RESET_RESUME),
    (0x046d, 0x08c6, Quirks::RESET_RESUME),
    (0x046d, 0x08c7, Quirks::RESET_RESUME),
    (0x046d, 0xc122, Quirks::DELAY_INIT),
    (0x0471, 0x0155, Quirks::RESET_RESUME),
    (0x047f, 0xc008, Quirks::RESET_RESUME),
    (0x047f, 0xc013, Quirks::RESET_RESUME),
    (0x04b4, 0x0526, Quirks::CONFIG_INTF_STRINGS),
    (0x04d8, 0x000c, Quirks::CONFIG_INTF_STRINGS),
    (0x04e7, 0x0009, Quirks::RESET_RESUME),
    (0x04e7, 0x0030, Quirks::RESET_RESUME),
    (0x04e8, 0x6200, Quirks::NO_LPM),
    (0x04e8, 0x6601, Quirks::CONFIG_INTF_STRINGS),
    (0x04f3, 0x0089, Quirks::DEVICE_QUALIFIER),
    (0x04f3, 0x009b, Quirks::DEVICE_QUALIFIER),
    (0x04f3, 0x010c, Quirks::DEVICE_QUALIFIER),
    (0x04f3, 0x0125, Quirks::DEVICE_QUALIFIER),
    (0x04f3, 0x016f, Quirks::DEVICE_QUALIFIER),
    (0x04f3, 0x0381, Quirks::NO_LPM),
    (0x04f3, 0x21b8, Quirks::DEVICE_QUALIFIER),
    (0x0582, 0x0007, Quirks::RESET_RESUME),
    (0x0582, 0x0027, Quirks::RESET_RESUME),
    (0x058f, 0x9254, Quirks::RESET_RESUME),
    (0x05ac, 0x021a, Quirks::RESET_RESUME),
    (0x05e3, 0x0612, Quirks::NO_LPM),
    (0x05cc, 0x2267, Quirks::RESET_RESUME),
    (0x05e3, 0x0616, Quirks::NO_LPM),
    (0x0638, 0x0a13, Quirks::STRING_FETCH_255),
    (0x067b, 0x2731, Quirks::DELAY_INIT.with(Quirks::NO_LPM)),
    (0x06a3, 0x0006, Quirks::CONFIG_INTF_STRINGS),
    (0x06bd, 0x0001, Quirks::RESET_RESUME),
    (0x06f8, 0x0804, Quirks::RESET_RESUME),
    (0x06f8, 0x3005, Quirks::RESET_RESUME),
    (0x06f8, 0xb000, Quirks::ENDPOINT_IGNORE),
    (0x0763, 0x0192, Quirks::RESET_RESUME),
    (0x0781, 0x5583, Quirks::NO_LPM),
    (0x0781, 0x5591, Quirks::NO_LPM),
    (0x0781, 0x5596, Quirks::DELAY_INIT),
    (0x0781, 0x55a3, Quirks::DELAY_INIT),
    (0x0781, 0x55ae, Quirks::NO_LPM),
    (0x07ca, 0x2553, Quirks::NO_BOS),
    (0x0853, 0x011b, Quirks::NO_LPM),
    (0x08ec, 0x1000, Quirks::RESET_RESUME),
    (0x0904, 0x6101, Quirks::LINEAR_FRAME_INTR_BINTERVAL),
    (0x0904, 0x6102, Quirks::LINEAR_FRAME_INTR_BINTERVAL),
    (0x0904, 0x6103, Quirks::LINEAR_FRAME_INTR_BINTERVAL),
    (0x090c, 0x1000, Quirks::DELAY_INIT),
    (0x090c, 0x2000, Quirks::DELAY_INIT),
    (0x0926, 0x0202, Quirks::ENDPOINT_IGNORE),
    (0x0926, 0x0208, Quirks::ENDPOINT_IGNORE),
    (0x0926, 0x3333, Quirks::CONFIG_INTF_STRINGS),
    (0x0951, 0x1666, Quirks::NO_LPM),
    (0x0930, 0x1408, Quirks::NO_LPM),
    (0x0955, 0x7018, Quirks::RESET_RESUME),
    (0x0955, 0x7019, Quirks::RESET_RESUME),
    (0x0955, 0x7418, Quirks::RESET_RESUME),
    (0x0955, 0x7721, Quirks::RESET_RESUME),
    (0x0955, 0x7c18, Quirks::RESET_RESUME),
    (0x0955, 0x7e19, Quirks::RESET_RESUME),
    (0x0955, 0x7f21, Quirks::RESET_RESUME),
    (0x0971, 0x2000, Quirks::NO_SET_INTF),
    (0x09a1, 0x0028, Quirks::DELAY_CTRL_MSG),
    (0x0a5c, 0x2021, Quirks::RESET_RESUME),
    (0x0a92, 0x0091, Quirks::RESET_RESUME),
    (0x0b05, 0x17e0, Quirks::IGNORE_REMOTE_WAKEUP),
    (0x0b05, 0x1ab9, Quirks::NO_BOS),
    (0x0bda, 0x0151, Quirks::CONFIG_INTF_STRINGS),
    (0x0bda, 0x0487, Quirks::NO_LPM),
    (0x0bda, 0x8153, Quirks::NO_LPM),
    (0x0c45, 0x7056, Quirks::IGNORE_REMOTE_WAKEUP),
    (0x0fd9, 0x009b, Quirks::NO_BOS),
    (0x0fce, 0x0dde, Quirks::NO_LPM),
    (0x10d6, 0x2200, Quirks::STRING_FETCH_255),
    (0x1235, 0x0061, Quirks::RESET_RESUME),
    (0x1235, 0x8211, Quirks::DISCONNECT_SUSPEND),
    (0x12d1, 0x15bb, Quirks::DISCONNECT_SUSPEND),
    (0x12d1, 0x15c1, Quirks::DISCONNECT_SUSPEND),
    (0x12d1, 0x15c3, Quirks::DISCONNECT_SUSPEND),
    (0x1516, 0x8628, Quirks::RESET_RESUME),
    (0x1532, 0x0116, Quirks::LINEAR_UFRAME_INTR_BINTERVAL),
    (0x1532, 0x0e05, Quirks::NO_LPM),
    (0x17ef, 0x1018, Quirks::RESET_RESUME),
    (0x17ef, 0x1019, Quirks::RESET_RESUME),
    (0x17ef, 0x720c, Quirks::NO_LPM),
    (0x17ef, 0x721e, Quirks::NO_LPM),
    (0x17ef, 0xa012, Quirks::DISCONNECT_SUSPEND),
    (0x17ef, 0xa387, Quirks::NO_LPM),
    (0x17ef, 0xa391, Quirks::NO_LPM),
    (0x17ef, 0xa392, Quirks::NO_LPM),
    (0x1908, 0x1315, Quirks::HONOR_BNUMINTERFACES),
    (0x1a0a, 0x0200, Quirks::LINEAR_UFRAME_INTR_BINTERVAL),
    (0x1a40, 0x0101, Quirks::HUB_SLOW_RESET),
    (
        0x1b1c,
        0x1b13,
        Quirks::DELAY_INIT.with(Quirks::DELAY_CTRL_MSG),
    ),
    (
        0x1b1c,
        0x1b15,
        Quirks::DELAY_INIT.with(Quirks::DELAY_CTRL_MSG),
    ),
    (
        0x1b1c,
        0x1b20,
        Quirks::DELAY_INIT.with(Quirks::DELAY_CTRL_MSG),
    ),
    (0x1b1c, 0x1b33, Quirks::DELAY_INIT),
    (0x1b1c, 0x1b36, Quirks::DELAY_INIT),
    (
        0x1b1c,
        0x1b38,
        Quirks::DELAY_INIT.with(Quirks::DELAY_CTRL_MSG),
    ),
    (0x1bc3, 0x0003, Quirks::NO_SET_INTF),
    (0x1c75, 0x0204, Quirks::CONFIG_INTF_STRINGS),
    (0x1de1, 0xc102, Quirks::NO_LPM),
    (0x1edb, 0xbd3b, Quirks::NO_LPM),
    (0x1edb, 0xbd4f, Quirks::NO_LPM),
    (0x1f75, 0x0917, Quirks::NO_LPM),
    (0x2040, 0x7200, Quirks::CONFIG_INTF_STRINGS),
    (0x2109, 0x0711, Quirks::NO_LPM),
    (0x2109, 0x2817, Quirks::NO_LPM),
    (0x2386, 0x3114, Quirks::NO_LPM),
    (0x2386, 0x3119, Quirks::NO_LPM),
    (0x2386, 0x350e, Quirks::NO_LPM),
    (0x2563, 0x0575, Quirks::WINDOWS_CONFIG_REQ_SIZE),
    (0x2b89, 0x5871, Quirks::NO_BOS),
    (0x2c48, 0x0132, Quirks::SHORT_SET_ADDRESS_REQ_TIMEOUT),
    (0x2ca3, 0x0031, Quirks::NO_LPM),
    (0x2ce3, 0x9563, Quirks::NO_LPM),
    (0x32ed, 0x0401, Quirks::NO_BOS),
    (0x3537, 0x10a0, Quirks::WINDOWS_CONFIG_REQ_SIZE),
    (0x413c, 0xb062, Quirks::NO_LPM.with(Quirks::RESET_RESUME)),
    (0x4296, 0x7570, Quirks::CONFIG_INTF_STRINGS),
    (0x5131, 0x2007, Quirks::FORCE_ONE_CONFIG),
    (0x8086, 0xf1a5, Quirks::RESET_RESUME),
];

/// `usb_amd_resume_quirk_list[]`: Pixart-based mice that need
/// `RESET_RESUME` on an AMD Yangtze host (`usb_amd_resume_quirk`: level-1
/// devices when the HCD reports `amd_resume_bug`).
pub const AMD_RESUME_QUIRK_LIST: &[(u16, u16, Quirks)] = &[
    (0x17ef, 0x602e, Quirks::RESET_RESUME),
    (0x093a, 0x2500, Quirks::RESET_RESUME),
    (0x093a, 0x2510, Quirks::RESET_RESUME),
    (0x093a, 0x2521, Quirks::RESET_RESUME),
    (0x03f0, 0x2b4a, Quirks::RESET_RESUME),
    (0x046d, 0xc05a, Quirks::RESET_RESUME),
];

/// `usb_interface_quirk_list[]`: `(idVendor, bInterfaceClass,
/// bInterfaceSubClass, bInterfaceProtocol, flags)`, matched against any
/// interface of any configuration (`usb_match_any_interface`).
pub const INTERFACE_QUIRK_LIST: &[(u16, u8, u8, u8, Quirks)] = &[
    // Logitech UVC cameras: USB_CLASS_VIDEO, subclass 1, protocol 0.
    (0x046d, 0x0e, 1, 0, Quirks::RESET_RESUME),
];

/// `usb_endpoint_ignore[]`: `(idVendor, idProduct, bInterfaceNumber,
/// bEndpointAddress)` to drop while parsing (devices with
/// `ENDPOINT_IGNORE`).
pub const ENDPOINT_IGNORE: &[(u16, u16, u8, u8)] = &[
    (0x06f8, 0xb000, 5, 0x01),
    (0x06f8, 0xb000, 5, 0x81),
    (0x0926, 0x0202, 1, 0x85),
    (0x0926, 0x0208, 1, 0x85),
];

/// Linux `usb_detect_static_quirks(udev, usb_quirk_list)`: the OR of every
/// row matching the ids. (`usb_detect_quirks` then XORs in the module
/// parameter list, which a kernel supplies; pass it in as `dynamic`.)
#[must_use]
pub const fn device_quirks(vendor: u16, product: u16) -> Quirks {
    let mut q = Quirks::NONE;
    let mut i = 0;
    while i < USB_QUIRK_LIST.len() {
        let (vid, pid, flags) = USB_QUIRK_LIST[i];
        if vid == vendor && pid == product {
            q = q.with(flags);
        }
        i += 1;
    }
    q
}

/// Linux `usb_detect_quirks`: the static table, plus the AMD list when
/// `amd_resume_bug` applies (a level-1 device on such a host), XOR the
/// caller's dynamic list entry (`quirks=` module parameter), if any.
#[must_use]
pub const fn detect_quirks(
    vendor: u16,
    product: u16,
    amd_resume_bug: bool,
    dynamic: Quirks,
) -> Quirks {
    let mut q = device_quirks(vendor, product);
    if amd_resume_bug {
        let mut i = 0;
        while i < AMD_RESUME_QUIRK_LIST.len() {
            let (vid, pid, flags) = AMD_RESUME_QUIRK_LIST[i];
            if vid == vendor && pid == product {
                q = q.with(flags);
            }
            i += 1;
        }
    }
    Quirks(q.0 ^ dynamic.0)
}

/// Linux `usb_detect_interface_quirks` for one interface's class triple.
#[must_use]
pub const fn interface_quirks(vendor: u16, class: u8, sub_class: u8, protocol: u8) -> Quirks {
    let mut q = Quirks::NONE;
    let mut i = 0;
    while i < INTERFACE_QUIRK_LIST.len() {
        let (vid, cls, sub, proto, flags) = INTERFACE_QUIRK_LIST[i];
        if vid == vendor && cls == class && sub == sub_class && proto == protocol {
            q = q.with(flags);
        }
        i += 1;
    }
    q
}

/// Linux `usb_endpoint_is_ignored`.
#[must_use]
pub const fn endpoint_ignored(vendor: u16, product: u16, interface: u8, address: u8) -> bool {
    let mut i = 0;
    while i < ENDPOINT_IGNORE.len() {
        let (v, p, intf, addr) = ENDPOINT_IGNORE[i];
        if v == vendor && p == product && intf == interface && addr == address {
            return true;
        }
        i += 1;
    }
    false
}

/// Does `USB_DEFAULT_PERSIST`-style persistence apply? Linux enables
/// USB-PERSIST for every device without `RESET` when the config option is
/// set, and for hubs always (`usb_detect_quirks`).
#[must_use]
pub const fn persist_enabled(quirks: Quirks, is_hub: bool, default_persist: bool) -> bool {
    if default_persist {
        !quirks.contains(Quirks::RESET)
    } else {
        is_hub
    }
}

flags! {
    /// Hub driver quirks (`hub.c` `HUB_QUIRK_*`).
    pub struct HubQuirks(u32) {
        /// Check whether port autosuspend is safe (Genesys Logic).
        CHECK_PORT_AUTOSUSPEND = 0, "HUB_QUIRK_CHECK_PORT_AUTOSUSPEND";
        /// Disable autosuspend (SMSC USB5534B, Cypress CY7C65632,
        /// Microchip USB4913/4914/4915).
        DISABLE_AUTOSUSPEND = 1, "HUB_QUIRK_DISABLE_AUTOSUSPEND";
        /// Reduce the status endpoint's frame `bInterval` to 9 (TI TUSB8041).
        REDUCE_FRAME_INTR_BINTERVAL = 2, "HUB_QUIRK_REDUCE_FRAME_INTR_BINTERVAL";
    }
}

/// `hub_id_table[]` rows that carry quirks: `(idVendor, idProduct or
/// `None` for a vendor match, flags)`.
pub const HUB_QUIRK_LIST: &[(u16, Option<u16>, HubQuirks)] = &[
    (0x0424, Some(0x5534), HubQuirks::DISABLE_AUTOSUSPEND),
    (0x04b4, Some(0x6570), HubQuirks::DISABLE_AUTOSUSPEND),
    (0x0451, Some(0x8140), HubQuirks::REDUCE_FRAME_INTR_BINTERVAL),
    (0x0451, Some(0x8142), HubQuirks::REDUCE_FRAME_INTR_BINTERVAL),
    (0x0424, Some(0x4913), HubQuirks::DISABLE_AUTOSUSPEND),
    (0x0424, Some(0x4914), HubQuirks::DISABLE_AUTOSUSPEND),
    (0x0424, Some(0x4915), HubQuirks::DISABLE_AUTOSUSPEND),
    (0x05e3, None, HubQuirks::CHECK_PORT_AUTOSUSPEND),
];

/// `USB_REDUCE_FRAME_INTR_BINTERVAL`: the `bInterval` used with
/// `REDUCE_FRAME_INTR_BINTERVAL`.
pub const REDUCE_FRAME_INTR_BINTERVAL: u8 = 9;

/// The hub quirks for a hub's ids (`hub_probe`: the first table row that
/// matches, like `usb_match_id`).
#[must_use]
pub const fn hub_quirks(vendor: u16, product: u16) -> HubQuirks {
    let mut i = 0;
    while i < HUB_QUIRK_LIST.len() {
        let (v, p, f) = HUB_QUIRK_LIST[i];
        if v == vendor {
            match p {
                Some(p) if p == product => return f,
                None => return f,
                Some(_) => {}
            }
        }
        i += 1;
    }
    HubQuirks::NONE
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn table_spot_checks() {
        assert_eq!(USB_QUIRK_LIST.len(), 146);
        assert_eq!(
            device_quirks(0x046d, 0x0825),
            Quirks::RESET_RESUME | Quirks::NO_LPM
        );
        assert_eq!(
            device_quirks(0x1b1c, 0x1b13),
            Quirks::DELAY_INIT | Quirks::DELAY_CTRL_MSG
        );
        assert_eq!(device_quirks(0x1908, 0x1315), Quirks::HONOR_BNUMINTERFACES);
        assert_eq!(device_quirks(0x46f4, 0x0001), Quirks::NONE);
        assert_eq!(
            detect_quirks(0x093a, 0x2510, true, Quirks::NONE),
            Quirks::RESET_RESUME
        );
        assert_eq!(
            detect_quirks(0x093a, 0x2510, false, Quirks::NONE),
            Quirks::NONE
        );
        // The dynamic list toggles bits.
        assert_eq!(
            detect_quirks(0x0204, 0x6025, false, Quirks::RESET_RESUME),
            Quirks::NONE
        );
        assert_eq!(interface_quirks(0x046d, 0x0e, 1, 0), Quirks::RESET_RESUME);
        assert_eq!(interface_quirks(0x046d, 0x0e, 1, 1), Quirks::NONE);
        assert!(endpoint_ignored(0x0926, 0x0202, 1, 0x85));
        assert!(!endpoint_ignored(0x0926, 0x0202, 0, 0x85));
        assert!(persist_enabled(Quirks::NONE, true, false));
        assert!(!persist_enabled(Quirks::RESET, false, true));
        assert_eq!(
            hub_quirks(0x05e3, 0x0608),
            HubQuirks::CHECK_PORT_AUTOSUSPEND
        );
        assert_eq!(
            hub_quirks(0x0451, 0x8140),
            HubQuirks::REDUCE_FRAME_INTR_BINTERVAL
        );
        assert_eq!(hub_quirks(0x0424, 0x3503), HubQuirks::NONE);
        // Bit numbers match quirks.h.
        assert_eq!(Quirks::NO_LPM.0, 1 << 10);
        assert_eq!(Quirks::WINDOWS_CONFIG_REQ_SIZE.0, 1 << 19);
        assert_eq!(Quirks::ALL.len(), 20);
    }

    #[test]
    fn table_is_sorted_by_vendor_then_product_mostly() {
        // Linux asks for the list to be sorted; four historical rows
        // (046d:0847, 05cc:2267, 0930:1408, 0fce:0dde) are out of order in
        // the kernel too and are kept in its order. Everything else must be ascending.
        let mut out_of_order = 0;
        for w in USB_QUIRK_LIST.windows(2) {
            if (w[1].0, w[1].1) < (w[0].0, w[0].1) {
                out_of_order += 1;
            }
        }
        assert_eq!(out_of_order, 4);
    }
}
