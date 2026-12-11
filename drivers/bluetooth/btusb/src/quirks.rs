//! The device tables of `drivers/bluetooth/btusb_main.c`: the `BTUSB_*`
//! driver-info flags, `btusb_table[]` (what the driver binds) and
//! `quirks_table[]` (per-device flags looked up when the binding entry
//! carries none), in Linux's order, with Linux's `usb_match_one_id`
//! rules; and the mapping from flags to `HCI_QUIRK_*`, command request
//! type and vendor setup that `btusb_probe` performs.
//!
//! The rows are transcribed mechanically from the Linux source (one
//! `Id` per `usb_device_id`, comments kept); the counts are checked in
//! the tests.

use bt_hci::Quirks;
use hw::flags;

flags! {
    /// `BTUSB_*` driver-info flags, bit-compatible with Linux.
    pub struct BtUsbFlags(u32) {
        /// Do not bind.
        IGNORE = 0, "BTUSB_IGNORE";
        /// Digianswer: vendor request type, reset on close.
        DIGIANSWER = 1, "BTUSB_DIGIANSWER";
        /// CSR BlueCore (fake-clone detection in setup).
        CSR = 2, "BTUSB_CSR";
        /// Frontline sniffer.
        SNIFFER = 3, "BTUSB_SNIFFER";
        /// Broadcom BCM92035 (vendor command in setup).
        BCM92035 = 4, "BTUSB_BCM92035";
        /// No usable isochronous interface.
        BROKEN_ISOC = 5, "BTUSB_BROKEN_ISOC";
        /// Reports a wrong SCO MTU (`HCI_QUIRK_FIXUP_BUFFER_SIZE`).
        WRONG_SCO_MTU = 6, "BTUSB_WRONG_SCO_MTU";
        /// Atheros AR3012 (firmware via `ath3k` until patched).
        ATH3012 = 7, "BTUSB_ATH3012";
        /// Intel, combined setup (`btintel`).
        INTEL_COMBINED = 8, "BTUSB_INTEL_COMBINED";
        /// Intel bootloader: raw device.
        INTEL_BOOT = 9, "BTUSB_INTEL_BOOT";
        /// Broadcom patchram download (`btbcm`).
        BCM_PATCHRAM = 10, "BTUSB_BCM_PATCHRAM";
        /// Marvell.
        MARVELL = 11, "BTUSB_MARVELL";
        /// Silicon Wave: fixed inquiry mode, no local commands.
        SWAVE = 12, "BTUSB_SWAVE";
        /// AMP controller: interface-recipient command request 0x2b, no SCO.
        AMP = 13, "BTUSB_AMP";
        /// Qualcomm ROME (`btqca` firmware).
        QCA_ROME = 14, "BTUSB_QCA_ROME";
        /// Apple Broadcom.
        BCM_APPLE = 15, "BTUSB_BCM_APPLE";
        /// Realtek (`btrtl` firmware).
        REALTEK = 16, "BTUSB_REALTEK";
        /// Broadcom BCM2045: broken stored link keys.
        BCM2045 = 17, "BTUSB_BCM2045";
        /// Bind only interfaces 0 and 2.
        IFNUM_2 = 18, "BTUSB_IFNUM_2";
        /// CW6622: broken stored link keys.
        CW6622 = 19, "BTUSB_CW6622";
        /// MediaTek (`btmtk` firmware).
        MEDIATEK = 20, "BTUSB_MEDIATEK";
        /// Wideband speech supported.
        WIDEBAND_SPEECH = 21, "BTUSB_WIDEBAND_SPEECH";
        /// LE supported states are wrong.
        INVALID_LE_STATES = 22, "BTUSB_INVALID_LE_STATES";
        /// Qualcomm WCN6855.
        QCA_WCN6855 = 23, "BTUSB_QCA_WCN6855";
        /// Intel: broken shutdown LED.
        INTEL_BROKEN_SHUTDOWN_LED = 24, "BTUSB_INTEL_BROKEN_SHUTDOWN_LED";
        /// Intel: broken initial ncmd.
        INTEL_BROKEN_INITIAL_NCMD = 25, "BTUSB_INTEL_BROKEN_INITIAL_NCMD";
        /// Intel: no wideband speech.
        INTEL_NO_WBS_SUPPORT = 26, "BTUSB_INTEL_NO_WBS_SUPPORT";
        /// Actions Semiconductor ATS2851: seven broken commands.
        ACTIONS_SEMI = 27, "BTUSB_ACTIONS_SEMI";
        /// Barrot Technology.
        BARROT = 28, "BTUSB_BARROT";
        /// Qualcomm (`btusb_qcom`).
        QUALCOMM = 30, "BTUSB_QUALCOMM";
    }
}

use BtUsbFlags as F;

/// What a `usb_device_id` row matches on (`USB_DEVICE`,
/// `USB_DEVICE_INFO`, `USB_INTERFACE_INFO`,
/// `USB_VENDOR_AND_INTERFACE_INFO`, `USB_DEVICE_AND_INTERFACE_INFO`).
#[derive(Debug, Clone, Copy, PartialEq, Eq, Hash)]
pub enum Match {
    /// `idVendor`, `idProduct`.
    Device(u16, u16),
    /// `bDeviceClass`, `bDeviceSubClass`, `bDeviceProtocol`.
    DeviceInfo(u8, u8, u8),
    /// `bInterfaceClass`, `bInterfaceSubClass`, `bInterfaceProtocol`.
    InterfaceInfo(u8, u8, u8),
    /// `idVendor` and the interface triple.
    VendorInterface(u16, u8, u8, u8),
    /// `idVendor`, `idProduct` and the interface triple.
    DeviceInterface(u16, u16, u8, u8, u8),
}

/// The device-level fields a match reads.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Hash, Default)]
pub struct DeviceIds {
    /// `idVendor`.
    pub vendor: u16,
    /// `idProduct`.
    pub product: u16,
    /// `bcdDevice`.
    pub bcd_device: u16,
    /// `bDeviceClass`.
    pub class: u8,
    /// `bDeviceSubClass`.
    pub sub_class: u8,
    /// `bDeviceProtocol`.
    pub protocol: u8,
}

/// The interface-level fields a match reads (the current altsetting).
#[derive(Debug, Clone, Copy, PartialEq, Eq, Hash, Default)]
pub struct InterfaceIds {
    /// `bInterfaceNumber`.
    pub number: u8,
    /// `bInterfaceClass`.
    pub class: u8,
    /// `bInterfaceSubClass`.
    pub sub_class: u8,
    /// `bInterfaceProtocol`.
    pub protocol: u8,
}

/// `USB_CLASS_VENDOR_SPEC`.
const VENDOR_SPEC: u8 = 0xff;

impl Match {
    /// `usb_match_one_id`, including its rule that an interface-class row
    /// without a vendor does not match a device whose device class is
    /// vendor-specific.
    #[must_use]
    #[allow(clippy::many_single_char_names)]
    pub const fn matches(&self, d: &DeviceIds, i: &InterfaceIds) -> bool {
        const fn intf(i: InterfaceIds, c: u8, s: u8, p: u8) -> bool {
            i.class == c && i.sub_class == s && i.protocol == p
        }
        match *self {
            Self::Device(v, p) => d.vendor == v && d.product == p,
            Self::DeviceInfo(c, s, p) => d.class == c && d.sub_class == s && d.protocol == p,
            Self::InterfaceInfo(c, s, p) => d.class != VENDOR_SPEC && intf(*i, c, s, p),
            Self::VendorInterface(v, c, s, p) => d.vendor == v && intf(*i, c, s, p),
            Self::DeviceInterface(v, pr, c, s, p) => {
                d.vendor == v && d.product == pr && intf(*i, c, s, p)
            }
        }
    }
}

/// One `struct usb_device_id` row.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Hash)]
pub struct Id {
    /// What it matches.
    pub matcher: Match,
    /// `driver_info`.
    pub flags: BtUsbFlags,
}

impl Id {
    const fn new(matcher: Match, flags: BtUsbFlags) -> Self {
        Self { matcher, flags }
    }
}

/// `btusb_table[]`.
pub const BTUSB_TABLE: &[Id] = &[
    // NXP IW610 (0471:0215): the composite device reports Bluetooth class at the whole-device level, so the generic entry below would also match this WiFi vendor interface. Ignore it here first so mwifiex-nxp can bind it instead.
    Id::new(
        Match::DeviceInterface(0x0471, 0x0215, 0xff, 0xff, 0xff),
        F::IGNORE,
    ),
    // Generic Bluetooth USB device
    Id::new(Match::DeviceInfo(0xe0, 0x01, 0x01), F::NONE),
    // Generic Bluetooth AMP device
    Id::new(Match::DeviceInfo(0xe0, 0x01, 0x04), F::AMP),
    // Generic Bluetooth USB interface
    Id::new(Match::InterfaceInfo(0xe0, 0x01, 0x01), F::NONE),
    // Apple-specific (Broadcom) devices
    Id::new(
        Match::VendorInterface(0x05ac, 0xff, 0x01, 0x01),
        F::BCM_APPLE.with(F::IFNUM_2),
    ),
    // MediaTek MT76x0E
    Id::new(Match::Device(0x0e8d, 0x763f), F::NONE),
    // Broadcom SoftSailing reporting vendor specific
    Id::new(Match::Device(0x0a5c, 0x21e1), F::NONE),
    // Apple MacBookPro 7,1
    Id::new(Match::Device(0x05ac, 0x8213), F::NONE),
    // Apple iMac11,1
    Id::new(Match::Device(0x05ac, 0x8215), F::NONE),
    // Apple MacBookPro6,2
    Id::new(Match::Device(0x05ac, 0x8218), F::NONE),
    // Apple MacBookAir3,1, MacBookAir3,2
    Id::new(Match::Device(0x05ac, 0x821b), F::NONE),
    // Apple MacBookAir4,1
    Id::new(Match::Device(0x05ac, 0x821f), F::NONE),
    // Apple MacBookPro8,2
    Id::new(Match::Device(0x05ac, 0x821a), F::NONE),
    // Apple MacMini5,1
    Id::new(Match::Device(0x05ac, 0x8281), F::NONE),
    // AVM BlueFRITZ! USB v2.0
    Id::new(Match::Device(0x057c, 0x3800), F::SWAVE),
    // Bluetooth Ultraport Module from IBM
    Id::new(Match::Device(0x04bf, 0x030a), F::NONE),
    // ALPS Modules with non-standard id
    Id::new(Match::Device(0x044e, 0x3001), F::NONE),
    Id::new(Match::Device(0x044e, 0x3002), F::NONE),
    // Ericsson with non-standard id
    Id::new(Match::Device(0x0bdb, 0x1002), F::NONE),
    // Canyon CN-BTU1 with HID interfaces
    Id::new(Match::Device(0x0c10, 0x0000), F::NONE),
    // Broadcom BCM20702B0 (Dynex/Insignia)
    Id::new(Match::Device(0x19ff, 0x0239), F::BCM_PATCHRAM),
    // Broadcom BCM43142A0 (Foxconn/Lenovo)
    Id::new(
        Match::VendorInterface(0x105b, 0xff, 0x01, 0x01),
        F::BCM_PATCHRAM,
    ),
    // Broadcom BCM920703 (HTC Vive)
    Id::new(
        Match::VendorInterface(0x0bb4, 0xff, 0x01, 0x01),
        F::BCM_PATCHRAM,
    ),
    // Foxconn - Hon Hai
    Id::new(
        Match::VendorInterface(0x0489, 0xff, 0x01, 0x01),
        F::BCM_PATCHRAM,
    ),
    // Lite-On Technology - Broadcom based
    Id::new(
        Match::VendorInterface(0x04ca, 0xff, 0x01, 0x01),
        F::BCM_PATCHRAM,
    ),
    // Broadcom devices with vendor specific id
    Id::new(
        Match::VendorInterface(0x0a5c, 0xff, 0x01, 0x01),
        F::BCM_PATCHRAM,
    ),
    // ASUSTek Computer - Broadcom based
    Id::new(
        Match::VendorInterface(0x0b05, 0xff, 0x01, 0x01),
        F::BCM_PATCHRAM,
    ),
    // Belkin F8065bf - Broadcom based
    Id::new(
        Match::VendorInterface(0x050d, 0xff, 0x01, 0x01),
        F::BCM_PATCHRAM,
    ),
    // IMC Networks - Broadcom based
    Id::new(
        Match::VendorInterface(0x13d3, 0xff, 0x01, 0x01),
        F::BCM_PATCHRAM,
    ),
    // Dell Computer - Broadcom based
    Id::new(
        Match::VendorInterface(0x413c, 0xff, 0x01, 0x01),
        F::BCM_PATCHRAM,
    ),
    // Toshiba Corp - Broadcom based
    Id::new(
        Match::VendorInterface(0x0930, 0xff, 0x01, 0x01),
        F::BCM_PATCHRAM,
    ),
    // Intel Bluetooth USB Bootloader (RAM module)
    Id::new(
        Match::Device(0x8087, 0x0a5a),
        F::INTEL_BOOT.with(F::BROKEN_ISOC),
    ),
];

/// `quirks_table[]`.
pub const QUIRKS_TABLE: &[Id] = &[
    // CSR BlueCore devices
    Id::new(Match::Device(0x0a12, 0x0001), F::CSR),
    // Broadcom BCM2033 without firmware
    Id::new(Match::Device(0x0a5c, 0x2033), F::IGNORE),
    // Broadcom BCM2045 devices
    Id::new(Match::Device(0x0a5c, 0x2045), F::BCM2045),
    // Atheros 3011 with sflash firmware
    Id::new(Match::Device(0x0489, 0xe027), F::IGNORE),
    Id::new(Match::Device(0x0489, 0xe03d), F::IGNORE),
    Id::new(Match::Device(0x04f2, 0xaff1), F::IGNORE),
    Id::new(Match::Device(0x0930, 0x0215), F::IGNORE),
    Id::new(Match::Device(0x0cf3, 0x3002), F::IGNORE),
    Id::new(Match::Device(0x0cf3, 0xe019), F::IGNORE),
    Id::new(Match::Device(0x13d3, 0x3304), F::IGNORE),
    // Atheros AR9285 Malbec with sflash firmware
    Id::new(Match::Device(0x03f0, 0x311d), F::IGNORE),
    // Atheros 3012 with sflash firmware
    Id::new(Match::Device(0x0489, 0xe04d), F::ATH3012),
    Id::new(Match::Device(0x0489, 0xe04e), F::ATH3012),
    Id::new(Match::Device(0x0489, 0xe056), F::ATH3012),
    Id::new(Match::Device(0x0489, 0xe057), F::ATH3012),
    Id::new(Match::Device(0x0489, 0xe05f), F::ATH3012),
    Id::new(Match::Device(0x0489, 0xe076), F::ATH3012),
    Id::new(Match::Device(0x0489, 0xe078), F::ATH3012),
    Id::new(Match::Device(0x0489, 0xe095), F::ATH3012),
    Id::new(Match::Device(0x04c5, 0x1330), F::ATH3012),
    Id::new(Match::Device(0x04ca, 0x3004), F::ATH3012),
    Id::new(Match::Device(0x04ca, 0x3005), F::ATH3012),
    Id::new(Match::Device(0x04ca, 0x3006), F::ATH3012),
    Id::new(Match::Device(0x04ca, 0x3007), F::ATH3012),
    Id::new(Match::Device(0x04ca, 0x3008), F::ATH3012),
    Id::new(Match::Device(0x04ca, 0x300b), F::ATH3012),
    Id::new(Match::Device(0x04ca, 0x300d), F::ATH3012),
    Id::new(Match::Device(0x04ca, 0x300f), F::ATH3012),
    Id::new(Match::Device(0x04ca, 0x3010), F::ATH3012),
    Id::new(Match::Device(0x04ca, 0x3014), F::ATH3012),
    Id::new(Match::Device(0x04ca, 0x3018), F::ATH3012),
    Id::new(Match::Device(0x0930, 0x0219), F::ATH3012),
    Id::new(Match::Device(0x0930, 0x021c), F::ATH3012),
    Id::new(Match::Device(0x0930, 0x0220), F::ATH3012),
    Id::new(Match::Device(0x0930, 0x0227), F::ATH3012),
    Id::new(Match::Device(0x0b05, 0x17d0), F::ATH3012),
    Id::new(Match::Device(0x0cf3, 0x0036), F::ATH3012),
    Id::new(Match::Device(0x0cf3, 0x3004), F::ATH3012),
    Id::new(Match::Device(0x0cf3, 0x3008), F::ATH3012),
    Id::new(Match::Device(0x0cf3, 0x311d), F::ATH3012),
    Id::new(Match::Device(0x0cf3, 0x311e), F::ATH3012),
    Id::new(Match::Device(0x0cf3, 0x311f), F::ATH3012),
    Id::new(Match::Device(0x0cf3, 0x3121), F::ATH3012),
    Id::new(Match::Device(0x0cf3, 0x817a), F::ATH3012),
    Id::new(Match::Device(0x0cf3, 0x817b), F::ATH3012),
    Id::new(Match::Device(0x0cf3, 0xe003), F::ATH3012),
    Id::new(Match::Device(0x0cf3, 0xe004), F::ATH3012),
    Id::new(Match::Device(0x0cf3, 0xe005), F::ATH3012),
    Id::new(Match::Device(0x0cf3, 0xe006), F::ATH3012),
    Id::new(Match::Device(0x13d3, 0x3362), F::ATH3012),
    Id::new(Match::Device(0x13d3, 0x3375), F::ATH3012),
    Id::new(Match::Device(0x13d3, 0x3393), F::ATH3012),
    Id::new(Match::Device(0x13d3, 0x3395), F::ATH3012),
    Id::new(Match::Device(0x13d3, 0x3402), F::ATH3012),
    Id::new(Match::Device(0x13d3, 0x3408), F::ATH3012),
    Id::new(Match::Device(0x13d3, 0x3423), F::ATH3012),
    Id::new(Match::Device(0x13d3, 0x3432), F::ATH3012),
    Id::new(Match::Device(0x13d3, 0x3472), F::ATH3012),
    Id::new(Match::Device(0x13d3, 0x3474), F::ATH3012),
    Id::new(Match::Device(0x13d3, 0x3487), F::ATH3012),
    Id::new(Match::Device(0x13d3, 0x3490), F::ATH3012),
    // Atheros AR5BBU12 with sflash firmware
    Id::new(Match::Device(0x0489, 0xe02c), F::IGNORE),
    // Atheros AR5BBU12 with sflash firmware
    Id::new(Match::Device(0x0489, 0xe036), F::ATH3012),
    Id::new(Match::Device(0x0489, 0xe03c), F::ATH3012),
    // QCA ROME chipset
    Id::new(
        Match::Device(0x0b05, 0x1825),
        F::QCA_ROME.with(F::WIDEBAND_SPEECH),
    ),
    Id::new(
        Match::Device(0x0b05, 0x1868),
        F::QCA_ROME.with(F::WIDEBAND_SPEECH),
    ),
    Id::new(
        Match::Device(0x0cf3, 0x535b),
        F::QCA_ROME.with(F::WIDEBAND_SPEECH),
    ),
    Id::new(
        Match::Device(0x0cf3, 0xe007),
        F::QCA_ROME.with(F::WIDEBAND_SPEECH),
    ),
    Id::new(
        Match::Device(0x0cf3, 0xe009),
        F::QCA_ROME.with(F::WIDEBAND_SPEECH),
    ),
    Id::new(
        Match::Device(0x0cf3, 0xe010),
        F::QCA_ROME.with(F::WIDEBAND_SPEECH),
    ),
    Id::new(
        Match::Device(0x0cf3, 0xe300),
        F::QCA_ROME.with(F::WIDEBAND_SPEECH),
    ),
    Id::new(
        Match::Device(0x0cf3, 0xe301),
        F::QCA_ROME.with(F::WIDEBAND_SPEECH),
    ),
    Id::new(
        Match::Device(0x0cf3, 0xe360),
        F::QCA_ROME.with(F::WIDEBAND_SPEECH),
    ),
    Id::new(
        Match::Device(0x0cf3, 0xe500),
        F::QCA_ROME.with(F::WIDEBAND_SPEECH),
    ),
    Id::new(
        Match::Device(0x0489, 0xe092),
        F::QCA_ROME.with(F::WIDEBAND_SPEECH),
    ),
    Id::new(
        Match::Device(0x0489, 0xe09f),
        F::QCA_ROME.with(F::WIDEBAND_SPEECH),
    ),
    Id::new(
        Match::Device(0x0489, 0xe0a2),
        F::QCA_ROME.with(F::WIDEBAND_SPEECH),
    ),
    Id::new(
        Match::Device(0x04ca, 0x3011),
        F::QCA_ROME.with(F::WIDEBAND_SPEECH),
    ),
    Id::new(
        Match::Device(0x04ca, 0x3015),
        F::QCA_ROME.with(F::WIDEBAND_SPEECH),
    ),
    Id::new(
        Match::Device(0x04ca, 0x3016),
        F::QCA_ROME.with(F::WIDEBAND_SPEECH),
    ),
    Id::new(
        Match::Device(0x04ca, 0x301a),
        F::QCA_ROME.with(F::WIDEBAND_SPEECH),
    ),
    Id::new(
        Match::Device(0x04ca, 0x3021),
        F::QCA_ROME.with(F::WIDEBAND_SPEECH),
    ),
    Id::new(
        Match::Device(0x13d3, 0x3491),
        F::QCA_ROME.with(F::WIDEBAND_SPEECH),
    ),
    Id::new(
        Match::Device(0x13d3, 0x3496),
        F::QCA_ROME.with(F::WIDEBAND_SPEECH),
    ),
    Id::new(
        Match::Device(0x13d3, 0x3501),
        F::QCA_ROME.with(F::WIDEBAND_SPEECH),
    ),
    Id::new(
        Match::Device(0x13d3, 0x3503),
        F::QCA_ROME.with(F::WIDEBAND_SPEECH),
    ),
    // QCA WCN6855 chipset
    Id::new(
        Match::Device(0x0489, 0xe0c7),
        F::QCA_WCN6855.with(F::WIDEBAND_SPEECH),
    ),
    Id::new(
        Match::Device(0x0489, 0xe0c9),
        F::QCA_WCN6855.with(F::WIDEBAND_SPEECH),
    ),
    Id::new(
        Match::Device(0x0489, 0xe0ca),
        F::QCA_WCN6855.with(F::WIDEBAND_SPEECH),
    ),
    Id::new(
        Match::Device(0x0489, 0xe0cb),
        F::QCA_WCN6855.with(F::WIDEBAND_SPEECH),
    ),
    Id::new(
        Match::Device(0x0489, 0xe0cc),
        F::QCA_WCN6855.with(F::WIDEBAND_SPEECH),
    ),
    Id::new(
        Match::Device(0x0489, 0xe0ce),
        F::QCA_WCN6855.with(F::WIDEBAND_SPEECH),
    ),
    Id::new(
        Match::Device(0x0489, 0xe0d0),
        F::QCA_WCN6855.with(F::WIDEBAND_SPEECH),
    ),
    Id::new(
        Match::Device(0x0489, 0xe0d6),
        F::QCA_WCN6855.with(F::WIDEBAND_SPEECH),
    ),
    Id::new(
        Match::Device(0x0489, 0xe0de),
        F::QCA_WCN6855.with(F::WIDEBAND_SPEECH),
    ),
    Id::new(
        Match::Device(0x0489, 0xe0df),
        F::QCA_WCN6855.with(F::WIDEBAND_SPEECH),
    ),
    Id::new(
        Match::Device(0x0489, 0xe0e1),
        F::QCA_WCN6855.with(F::WIDEBAND_SPEECH),
    ),
    Id::new(
        Match::Device(0x0489, 0xe0e3),
        F::QCA_WCN6855.with(F::WIDEBAND_SPEECH),
    ),
    Id::new(
        Match::Device(0x0489, 0xe0ea),
        F::QCA_WCN6855.with(F::WIDEBAND_SPEECH),
    ),
    Id::new(
        Match::Device(0x0489, 0xe0ec),
        F::QCA_WCN6855.with(F::WIDEBAND_SPEECH),
    ),
    Id::new(
        Match::Device(0x04ca, 0x3022),
        F::QCA_WCN6855.with(F::WIDEBAND_SPEECH),
    ),
    Id::new(
        Match::Device(0x04ca, 0x3023),
        F::QCA_WCN6855.with(F::WIDEBAND_SPEECH),
    ),
    Id::new(
        Match::Device(0x04ca, 0x3024),
        F::QCA_WCN6855.with(F::WIDEBAND_SPEECH),
    ),
    Id::new(
        Match::Device(0x04ca, 0x3a22),
        F::QCA_WCN6855.with(F::WIDEBAND_SPEECH),
    ),
    Id::new(
        Match::Device(0x04ca, 0x3a24),
        F::QCA_WCN6855.with(F::WIDEBAND_SPEECH),
    ),
    Id::new(
        Match::Device(0x04ca, 0x3a26),
        F::QCA_WCN6855.with(F::WIDEBAND_SPEECH),
    ),
    Id::new(
        Match::Device(0x04ca, 0x3a27),
        F::QCA_WCN6855.with(F::WIDEBAND_SPEECH),
    ),
    Id::new(
        Match::Device(0x0cf3, 0xe600),
        F::QCA_WCN6855.with(F::WIDEBAND_SPEECH),
    ),
    Id::new(
        Match::Device(0x10ab, 0x9108),
        F::QCA_WCN6855.with(F::WIDEBAND_SPEECH),
    ),
    Id::new(
        Match::Device(0x10ab, 0x9109),
        F::QCA_WCN6855.with(F::WIDEBAND_SPEECH),
    ),
    Id::new(
        Match::Device(0x10ab, 0x9208),
        F::QCA_WCN6855.with(F::WIDEBAND_SPEECH),
    ),
    Id::new(
        Match::Device(0x10ab, 0x9209),
        F::QCA_WCN6855.with(F::WIDEBAND_SPEECH),
    ),
    Id::new(
        Match::Device(0x10ab, 0x9308),
        F::QCA_WCN6855.with(F::WIDEBAND_SPEECH),
    ),
    Id::new(
        Match::Device(0x10ab, 0x9309),
        F::QCA_WCN6855.with(F::WIDEBAND_SPEECH),
    ),
    Id::new(
        Match::Device(0x10ab, 0x9408),
        F::QCA_WCN6855.with(F::WIDEBAND_SPEECH),
    ),
    Id::new(
        Match::Device(0x10ab, 0x9409),
        F::QCA_WCN6855.with(F::WIDEBAND_SPEECH),
    ),
    Id::new(
        Match::Device(0x10ab, 0x9508),
        F::QCA_WCN6855.with(F::WIDEBAND_SPEECH),
    ),
    Id::new(
        Match::Device(0x10ab, 0x9509),
        F::QCA_WCN6855.with(F::WIDEBAND_SPEECH),
    ),
    Id::new(
        Match::Device(0x10ab, 0x9608),
        F::QCA_WCN6855.with(F::WIDEBAND_SPEECH),
    ),
    Id::new(
        Match::Device(0x10ab, 0x9609),
        F::QCA_WCN6855.with(F::WIDEBAND_SPEECH),
    ),
    Id::new(
        Match::Device(0x10ab, 0x9f09),
        F::QCA_WCN6855.with(F::WIDEBAND_SPEECH),
    ),
    Id::new(
        Match::Device(0x28de, 0x1401),
        F::QCA_WCN6855.with(F::WIDEBAND_SPEECH),
    ),
    // QCA WCN785x chipset
    Id::new(
        Match::Device(0x0cf3, 0xe700),
        F::QCA_WCN6855.with(F::WIDEBAND_SPEECH),
    ),
    Id::new(
        Match::Device(0x0489, 0xe0fc),
        F::QCA_WCN6855.with(F::WIDEBAND_SPEECH),
    ),
    Id::new(
        Match::Device(0x0489, 0xe0f3),
        F::QCA_WCN6855.with(F::WIDEBAND_SPEECH),
    ),
    Id::new(
        Match::Device(0x0489, 0xe100),
        F::QCA_WCN6855.with(F::WIDEBAND_SPEECH),
    ),
    Id::new(
        Match::Device(0x0489, 0xe103),
        F::QCA_WCN6855.with(F::WIDEBAND_SPEECH),
    ),
    Id::new(
        Match::Device(0x0489, 0xe10a),
        F::QCA_WCN6855.with(F::WIDEBAND_SPEECH),
    ),
    Id::new(
        Match::Device(0x0489, 0xe10d),
        F::QCA_WCN6855.with(F::WIDEBAND_SPEECH),
    ),
    Id::new(
        Match::Device(0x0489, 0xe11b),
        F::QCA_WCN6855.with(F::WIDEBAND_SPEECH),
    ),
    Id::new(
        Match::Device(0x0489, 0xe11c),
        F::QCA_WCN6855.with(F::WIDEBAND_SPEECH),
    ),
    Id::new(
        Match::Device(0x0489, 0xe11f),
        F::QCA_WCN6855.with(F::WIDEBAND_SPEECH),
    ),
    Id::new(
        Match::Device(0x0489, 0xe141),
        F::QCA_WCN6855.with(F::WIDEBAND_SPEECH),
    ),
    Id::new(
        Match::Device(0x0489, 0xe14a),
        F::QCA_WCN6855.with(F::WIDEBAND_SPEECH),
    ),
    Id::new(
        Match::Device(0x0489, 0xe14b),
        F::QCA_WCN6855.with(F::WIDEBAND_SPEECH),
    ),
    Id::new(
        Match::Device(0x0489, 0xe14d),
        F::QCA_WCN6855.with(F::WIDEBAND_SPEECH),
    ),
    Id::new(
        Match::Device(0x13d3, 0x3623),
        F::QCA_WCN6855.with(F::WIDEBAND_SPEECH),
    ),
    Id::new(
        Match::Device(0x13d3, 0x3624),
        F::QCA_WCN6855.with(F::WIDEBAND_SPEECH),
    ),
    Id::new(
        Match::Device(0x2c7c, 0x0130),
        F::QCA_WCN6855.with(F::WIDEBAND_SPEECH),
    ),
    Id::new(
        Match::Device(0x2c7c, 0x0131),
        F::QCA_WCN6855.with(F::WIDEBAND_SPEECH),
    ),
    Id::new(
        Match::Device(0x2c7c, 0x0132),
        F::QCA_WCN6855.with(F::WIDEBAND_SPEECH),
    ),
    // Qualcomm multi-subsystem chipset QCC2072
    Id::new(
        Match::Device(0x0cf3, 0xea00),
        F::QUALCOMM.with(F::WIDEBAND_SPEECH),
    ),
    // Broadcom BCM2035
    Id::new(Match::Device(0x0a5c, 0x2009), F::BCM92035),
    Id::new(Match::Device(0x0a5c, 0x200a), F::WRONG_SCO_MTU),
    Id::new(Match::Device(0x0a5c, 0x2035), F::WRONG_SCO_MTU),
    // Broadcom BCM2045
    Id::new(Match::Device(0x0a5c, 0x2039), F::WRONG_SCO_MTU),
    Id::new(Match::Device(0x0a5c, 0x2101), F::WRONG_SCO_MTU),
    // IBM/Lenovo ThinkPad with Broadcom chip
    Id::new(Match::Device(0x0a5c, 0x201e), F::WRONG_SCO_MTU),
    Id::new(Match::Device(0x0a5c, 0x2110), F::WRONG_SCO_MTU),
    // HP laptop with Broadcom chip
    Id::new(Match::Device(0x03f0, 0x171d), F::WRONG_SCO_MTU),
    // Dell laptop with Broadcom chip
    Id::new(Match::Device(0x413c, 0x8126), F::WRONG_SCO_MTU),
    // Dell Wireless 370 and 410 devices
    Id::new(Match::Device(0x413c, 0x8152), F::WRONG_SCO_MTU),
    Id::new(Match::Device(0x413c, 0x8156), F::WRONG_SCO_MTU),
    // Belkin F8T012 and F8T013 devices
    Id::new(Match::Device(0x050d, 0x0012), F::WRONG_SCO_MTU),
    Id::new(Match::Device(0x050d, 0x0013), F::WRONG_SCO_MTU),
    // Asus WL-BTD202 device
    Id::new(Match::Device(0x0b05, 0x1715), F::WRONG_SCO_MTU),
    // Kensington Bluetooth USB adapter
    Id::new(Match::Device(0x047d, 0x105e), F::WRONG_SCO_MTU),
    // RTX Telecom based adapters with buggy SCO support
    Id::new(Match::Device(0x0400, 0x0807), F::BROKEN_ISOC),
    Id::new(Match::Device(0x0400, 0x080a), F::BROKEN_ISOC),
    // CONWISE Technology based adapters with buggy SCO support
    Id::new(
        Match::Device(0x0e5e, 0x6622),
        F::BROKEN_ISOC.with(F::CW6622),
    ),
    // Roper Class 1 Bluetooth Dongle (Silicon Wave based)
    Id::new(Match::Device(0x1310, 0x0001), F::SWAVE),
    // Digianswer devices
    Id::new(Match::Device(0x08fd, 0x0001), F::DIGIANSWER),
    Id::new(Match::Device(0x08fd, 0x0002), F::IGNORE),
    // CSR BlueCore Bluetooth Sniffer
    Id::new(
        Match::Device(0x0a12, 0x0002),
        F::SNIFFER.with(F::BROKEN_ISOC),
    ),
    // Frontline ComProbe Bluetooth Sniffer
    Id::new(
        Match::Device(0x16d3, 0x0002),
        F::SNIFFER.with(F::BROKEN_ISOC),
    ),
    // Marvell Bluetooth devices
    Id::new(Match::Device(0x1286, 0x2044), F::MARVELL),
    Id::new(Match::Device(0x1286, 0x2046), F::MARVELL),
    Id::new(Match::Device(0x1286, 0x204e), F::MARVELL),
    // * NXP IW610 BT interfaces (Marvell-lineage silicon, same quirk as the 0x1286 entries above). Scoped to the BT interface class, not just VID/PID -- see the btusb_table entry above.
    Id::new(
        Match::DeviceInterface(0x0471, 0x0215, 0xe0, 0x01, 0x01),
        F::MARVELL,
    ),
    // Intel Bluetooth devices
    Id::new(Match::Device(0x8087, 0x0025), F::INTEL_COMBINED),
    Id::new(Match::Device(0x8087, 0x0026), F::INTEL_COMBINED),
    Id::new(Match::Device(0x8087, 0x0029), F::INTEL_COMBINED),
    Id::new(Match::Device(0x8087, 0x0032), F::INTEL_COMBINED),
    Id::new(Match::Device(0x8087, 0x0033), F::INTEL_COMBINED),
    Id::new(Match::Device(0x8087, 0x0035), F::INTEL_COMBINED),
    Id::new(Match::Device(0x8087, 0x0036), F::INTEL_COMBINED),
    Id::new(Match::Device(0x8087, 0x0037), F::INTEL_COMBINED),
    Id::new(Match::Device(0x8087, 0x0038), F::INTEL_COMBINED),
    Id::new(Match::Device(0x8087, 0x0039), F::INTEL_COMBINED),
    Id::new(Match::Device(0x8087, 0x0040), F::INTEL_COMBINED),
    // Lizard Peak 2
    // Otter Peak 2 (AX231), Wildcat Lake
    Id::new(Match::Device(0x8087, 0x0043), F::INTEL_COMBINED),
    Id::new(Match::Device(0x8087, 0x07da), F::CSR),
    Id::new(
        Match::Device(0x8087, 0x07dc),
        F::INTEL_COMBINED
            .with(F::INTEL_NO_WBS_SUPPORT)
            .with(F::INTEL_BROKEN_INITIAL_NCMD)
            .with(F::INTEL_BROKEN_SHUTDOWN_LED),
    ),
    Id::new(
        Match::Device(0x8087, 0x0a2a),
        F::INTEL_COMBINED
            .with(F::INTEL_NO_WBS_SUPPORT)
            .with(F::INTEL_BROKEN_SHUTDOWN_LED),
    ),
    Id::new(Match::Device(0x8087, 0x0a2b), F::INTEL_COMBINED),
    Id::new(
        Match::Device(0x8087, 0x0aa7),
        F::INTEL_COMBINED.with(F::INTEL_BROKEN_SHUTDOWN_LED),
    ),
    Id::new(Match::Device(0x8087, 0x0aaa), F::INTEL_COMBINED),
    // Other Intel Bluetooth devices
    Id::new(Match::VendorInterface(0x8087, 0xe0, 0x01, 0x01), F::IGNORE),
    // Realtek 8821CE Bluetooth devices
    Id::new(
        Match::Device(0x13d3, 0x3529),
        F::REALTEK.with(F::WIDEBAND_SPEECH),
    ),
    Id::new(
        Match::Device(0x13d3, 0x3533),
        F::REALTEK.with(F::WIDEBAND_SPEECH),
    ),
    Id::new(
        Match::Device(0x13d3, 0x3556),
        F::REALTEK.with(F::WIDEBAND_SPEECH),
    ),
    Id::new(
        Match::Device(0x13d3, 0x3558),
        F::REALTEK.with(F::WIDEBAND_SPEECH),
    ),
    // Realtek 8822CE Bluetooth devices
    Id::new(
        Match::Device(0x0bda, 0xb00c),
        F::REALTEK.with(F::WIDEBAND_SPEECH),
    ),
    Id::new(
        Match::Device(0x0bda, 0xc822),
        F::REALTEK.with(F::WIDEBAND_SPEECH),
    ),
    // Realtek 8822CU Bluetooth devices
    Id::new(
        Match::Device(0x13d3, 0x3549),
        F::REALTEK.with(F::WIDEBAND_SPEECH),
    ),
    // Realtek 8851BE Bluetooth devices
    Id::new(Match::Device(0x0bda, 0xb850), F::REALTEK),
    Id::new(Match::Device(0x13d3, 0x3600), F::REALTEK),
    Id::new(Match::Device(0x13d3, 0x3601), F::REALTEK),
    Id::new(
        Match::Device(0x0489, 0xe112),
        F::REALTEK.with(F::WIDEBAND_SPEECH),
    ),
    // Realtek 8851BU Bluetooth devices
    Id::new(
        Match::Device(0x3625, 0x010b),
        F::REALTEK.with(F::WIDEBAND_SPEECH),
    ),
    Id::new(
        Match::Device(0x2001, 0x332a),
        F::REALTEK.with(F::WIDEBAND_SPEECH),
    ),
    Id::new(
        Match::Device(0x7392, 0xe611),
        F::REALTEK.with(F::WIDEBAND_SPEECH),
    ),
    Id::new(
        Match::Device(0x2c4e, 0x0128),
        F::REALTEK.with(F::WIDEBAND_SPEECH),
    ),
    // Realtek 8852AE Bluetooth devices
    Id::new(
        Match::Device(0x0bda, 0x2852),
        F::REALTEK.with(F::WIDEBAND_SPEECH),
    ),
    Id::new(
        Match::Device(0x0bda, 0xc852),
        F::REALTEK.with(F::WIDEBAND_SPEECH),
    ),
    Id::new(
        Match::Device(0x0bda, 0x385a),
        F::REALTEK.with(F::WIDEBAND_SPEECH),
    ),
    Id::new(
        Match::Device(0x0bda, 0x4852),
        F::REALTEK.with(F::WIDEBAND_SPEECH),
    ),
    Id::new(
        Match::Device(0x04c5, 0x165c),
        F::REALTEK.with(F::WIDEBAND_SPEECH),
    ),
    Id::new(
        Match::Device(0x04ca, 0x4006),
        F::REALTEK.with(F::WIDEBAND_SPEECH),
    ),
    Id::new(
        Match::Device(0x0cb8, 0xc549),
        F::REALTEK.with(F::WIDEBAND_SPEECH),
    ),
    // Realtek 8852CE Bluetooth devices
    Id::new(
        Match::Device(0x04ca, 0x4007),
        F::REALTEK.with(F::WIDEBAND_SPEECH),
    ),
    Id::new(
        Match::Device(0x04c5, 0x1675),
        F::REALTEK.with(F::WIDEBAND_SPEECH),
    ),
    Id::new(
        Match::Device(0x0cb8, 0xc558),
        F::REALTEK.with(F::WIDEBAND_SPEECH),
    ),
    Id::new(
        Match::Device(0x13d3, 0x3587),
        F::REALTEK.with(F::WIDEBAND_SPEECH),
    ),
    Id::new(
        Match::Device(0x13d3, 0x3586),
        F::REALTEK.with(F::WIDEBAND_SPEECH),
    ),
    Id::new(
        Match::Device(0x13d3, 0x3592),
        F::REALTEK.with(F::WIDEBAND_SPEECH),
    ),
    Id::new(
        Match::Device(0x13d3, 0x3612),
        F::REALTEK.with(F::WIDEBAND_SPEECH),
    ),
    Id::new(
        Match::Device(0x0489, 0xe122),
        F::REALTEK.with(F::WIDEBAND_SPEECH),
    ),
    // Realtek 8852BE Bluetooth devices
    Id::new(
        Match::Device(0x0cb8, 0xc559),
        F::REALTEK.with(F::WIDEBAND_SPEECH),
    ),
    Id::new(
        Match::Device(0x0bda, 0x4853),
        F::REALTEK.with(F::WIDEBAND_SPEECH),
    ),
    Id::new(
        Match::Device(0x0bda, 0x887b),
        F::REALTEK.with(F::WIDEBAND_SPEECH),
    ),
    Id::new(
        Match::Device(0x0bda, 0xb85b),
        F::REALTEK.with(F::WIDEBAND_SPEECH),
    ),
    Id::new(
        Match::Device(0x13d3, 0x3570),
        F::REALTEK.with(F::WIDEBAND_SPEECH),
    ),
    Id::new(
        Match::Device(0x13d3, 0x3571),
        F::REALTEK.with(F::WIDEBAND_SPEECH),
    ),
    Id::new(
        Match::Device(0x13d3, 0x3572),
        F::REALTEK.with(F::WIDEBAND_SPEECH),
    ),
    Id::new(
        Match::Device(0x13d3, 0x3591),
        F::REALTEK.with(F::WIDEBAND_SPEECH),
    ),
    Id::new(
        Match::Device(0x0489, 0xe123),
        F::REALTEK.with(F::WIDEBAND_SPEECH),
    ),
    Id::new(
        Match::Device(0x0489, 0xe125),
        F::REALTEK.with(F::WIDEBAND_SPEECH),
    ),
    // Realtek 8852BT/8852BE-VT Bluetooth devices
    Id::new(
        Match::Device(0x0bda, 0x8520),
        F::REALTEK.with(F::WIDEBAND_SPEECH),
    ),
    Id::new(
        Match::Device(0x0489, 0xe12f),
        F::REALTEK.with(F::WIDEBAND_SPEECH),
    ),
    Id::new(
        Match::Device(0x13d3, 0x3618),
        F::REALTEK.with(F::WIDEBAND_SPEECH),
    ),
    Id::new(
        Match::Device(0x13d3, 0x3619),
        F::REALTEK.with(F::WIDEBAND_SPEECH),
    ),
    // Realtek 8922AE Bluetooth devices
    Id::new(
        Match::Device(0x0bda, 0x8922),
        F::REALTEK.with(F::WIDEBAND_SPEECH),
    ),
    Id::new(
        Match::Device(0x0bda, 0xd922),
        F::REALTEK.with(F::WIDEBAND_SPEECH),
    ),
    Id::new(
        Match::Device(0x0bda, 0xd923),
        F::REALTEK.with(F::WIDEBAND_SPEECH),
    ),
    Id::new(
        Match::Device(0x13d3, 0x3617),
        F::REALTEK.with(F::WIDEBAND_SPEECH),
    ),
    Id::new(
        Match::Device(0x13d3, 0x3616),
        F::REALTEK.with(F::WIDEBAND_SPEECH),
    ),
    Id::new(
        Match::Device(0x0489, 0xe130),
        F::REALTEK.with(F::WIDEBAND_SPEECH),
    ),
    // Realtek Bluetooth devices
    Id::new(Match::VendorInterface(0x0bda, 0xe0, 0x01, 0x01), F::REALTEK),
    // MediaTek Bluetooth devices
    Id::new(
        Match::VendorInterface(0x0e8d, 0xe0, 0x01, 0x01),
        F::MEDIATEK.with(F::WIDEBAND_SPEECH),
    ),
    // Additional MediaTek MT7615E Bluetooth devices
    Id::new(Match::Device(0x13d3, 0x3560), F::MEDIATEK),
    // Additional MediaTek MT7663 Bluetooth devices
    Id::new(
        Match::Device(0x043e, 0x310c),
        F::MEDIATEK.with(F::WIDEBAND_SPEECH),
    ),
    Id::new(
        Match::Device(0x04ca, 0x3801),
        F::MEDIATEK.with(F::WIDEBAND_SPEECH),
    ),
    // Additional MediaTek MT7668 Bluetooth devices
    Id::new(
        Match::Device(0x043e, 0x3109),
        F::MEDIATEK.with(F::WIDEBAND_SPEECH),
    ),
    // Additional MediaTek MT7920 Bluetooth devices
    Id::new(
        Match::Device(0x0489, 0xe134),
        F::MEDIATEK.with(F::WIDEBAND_SPEECH),
    ),
    Id::new(
        Match::Device(0x0489, 0xe135),
        F::MEDIATEK.with(F::WIDEBAND_SPEECH),
    ),
    Id::new(
        Match::Device(0x13d3, 0x3620),
        F::MEDIATEK.with(F::WIDEBAND_SPEECH),
    ),
    Id::new(
        Match::Device(0x13d3, 0x3621),
        F::MEDIATEK.with(F::WIDEBAND_SPEECH),
    ),
    Id::new(
        Match::Device(0x13d3, 0x3622),
        F::MEDIATEK.with(F::WIDEBAND_SPEECH),
    ),
    Id::new(
        Match::Device(0x0489, 0xe158),
        F::MEDIATEK.with(F::WIDEBAND_SPEECH),
    ),
    // Additional MediaTek MT7921 Bluetooth devices
    Id::new(
        Match::Device(0x0489, 0xe0c8),
        F::MEDIATEK.with(F::WIDEBAND_SPEECH),
    ),
    Id::new(
        Match::Device(0x0489, 0xe0cd),
        F::MEDIATEK.with(F::WIDEBAND_SPEECH),
    ),
    Id::new(
        Match::Device(0x0489, 0xe0e0),
        F::MEDIATEK.with(F::WIDEBAND_SPEECH),
    ),
    Id::new(
        Match::Device(0x0489, 0xe0f2),
        F::MEDIATEK.with(F::WIDEBAND_SPEECH),
    ),
    Id::new(
        Match::Device(0x04ca, 0x3802),
        F::MEDIATEK.with(F::WIDEBAND_SPEECH),
    ),
    Id::new(
        Match::Device(0x0e8d, 0x0608),
        F::MEDIATEK.with(F::WIDEBAND_SPEECH),
    ),
    Id::new(
        Match::Device(0x13d3, 0x3563),
        F::MEDIATEK.with(F::WIDEBAND_SPEECH),
    ),
    Id::new(
        Match::Device(0x13d3, 0x3564),
        F::MEDIATEK.with(F::WIDEBAND_SPEECH),
    ),
    Id::new(
        Match::Device(0x13d3, 0x3567),
        F::MEDIATEK.with(F::WIDEBAND_SPEECH),
    ),
    Id::new(
        Match::Device(0x13d3, 0x3576),
        F::MEDIATEK.with(F::WIDEBAND_SPEECH),
    ),
    Id::new(
        Match::Device(0x13d3, 0x3578),
        F::MEDIATEK.with(F::WIDEBAND_SPEECH),
    ),
    Id::new(
        Match::Device(0x13d3, 0x3583),
        F::MEDIATEK.with(F::WIDEBAND_SPEECH),
    ),
    Id::new(
        Match::Device(0x13d3, 0x3606),
        F::MEDIATEK.with(F::WIDEBAND_SPEECH),
    ),
    // MediaTek MT7902 Bluetooth devices
    Id::new(
        Match::Device(0x0489, 0xe156),
        F::MEDIATEK.with(F::WIDEBAND_SPEECH),
    ),
    Id::new(
        Match::Device(0x0e8d, 0x1ede),
        F::MEDIATEK.with(F::WIDEBAND_SPEECH),
    ),
    Id::new(
        Match::Device(0x13d3, 0x3579),
        F::MEDIATEK.with(F::WIDEBAND_SPEECH),
    ),
    Id::new(
        Match::Device(0x13d3, 0x3580),
        F::MEDIATEK.with(F::WIDEBAND_SPEECH),
    ),
    Id::new(
        Match::Device(0x13d3, 0x3594),
        F::MEDIATEK.with(F::WIDEBAND_SPEECH),
    ),
    Id::new(
        Match::Device(0x13d3, 0x3596),
        F::MEDIATEK.with(F::WIDEBAND_SPEECH),
    ),
    // MediaTek MT7922 Bluetooth devices
    Id::new(
        Match::Device(0x13d3, 0x3585),
        F::MEDIATEK.with(F::WIDEBAND_SPEECH),
    ),
    Id::new(
        Match::Device(0x13d3, 0x3610),
        F::MEDIATEK.with(F::WIDEBAND_SPEECH),
    ),
    // MediaTek MT7922A Bluetooth devices
    Id::new(
        Match::Device(0x0489, 0xe0d8),
        F::MEDIATEK.with(F::WIDEBAND_SPEECH),
    ),
    Id::new(
        Match::Device(0x0489, 0xe0d9),
        F::MEDIATEK.with(F::WIDEBAND_SPEECH),
    ),
    Id::new(
        Match::Device(0x0489, 0xe0e2),
        F::MEDIATEK.with(F::WIDEBAND_SPEECH),
    ),
    Id::new(
        Match::Device(0x0489, 0xe0e4),
        F::MEDIATEK.with(F::WIDEBAND_SPEECH),
    ),
    Id::new(
        Match::Device(0x0489, 0xe0f1),
        F::MEDIATEK.with(F::WIDEBAND_SPEECH),
    ),
    Id::new(
        Match::Device(0x0489, 0xe0f2),
        F::MEDIATEK.with(F::WIDEBAND_SPEECH),
    ),
    Id::new(
        Match::Device(0x0489, 0xe0f5),
        F::MEDIATEK.with(F::WIDEBAND_SPEECH),
    ),
    Id::new(
        Match::Device(0x0489, 0xe0f6),
        F::MEDIATEK.with(F::WIDEBAND_SPEECH),
    ),
    Id::new(
        Match::Device(0x0489, 0xe102),
        F::MEDIATEK.with(F::WIDEBAND_SPEECH),
    ),
    Id::new(
        Match::Device(0x0489, 0xe11d),
        F::MEDIATEK.with(F::WIDEBAND_SPEECH),
    ),
    Id::new(
        Match::Device(0x0489, 0xe152),
        F::MEDIATEK.with(F::WIDEBAND_SPEECH),
    ),
    Id::new(
        Match::Device(0x0489, 0xe153),
        F::MEDIATEK.with(F::WIDEBAND_SPEECH),
    ),
    Id::new(
        Match::Device(0x0489, 0xe170),
        F::MEDIATEK.with(F::WIDEBAND_SPEECH),
    ),
    Id::new(
        Match::Device(0x0489, 0xe174),
        F::MEDIATEK.with(F::WIDEBAND_SPEECH),
    ),
    Id::new(
        Match::Device(0x04ca, 0x3804),
        F::MEDIATEK.with(F::WIDEBAND_SPEECH),
    ),
    Id::new(
        Match::Device(0x04ca, 0x3807),
        F::MEDIATEK.with(F::WIDEBAND_SPEECH),
    ),
    Id::new(
        Match::Device(0x04ca, 0x38e4),
        F::MEDIATEK.with(F::WIDEBAND_SPEECH),
    ),
    Id::new(
        Match::Device(0x0e8d, 0x223c),
        F::MEDIATEK.with(F::WIDEBAND_SPEECH),
    ),
    Id::new(
        Match::Device(0x13d3, 0x3568),
        F::MEDIATEK.with(F::WIDEBAND_SPEECH),
    ),
    Id::new(
        Match::Device(0x13d3, 0x3584),
        F::MEDIATEK.with(F::WIDEBAND_SPEECH),
    ),
    Id::new(
        Match::Device(0x13d3, 0x3605),
        F::MEDIATEK.with(F::WIDEBAND_SPEECH),
    ),
    Id::new(
        Match::Device(0x13d3, 0x3607),
        F::MEDIATEK.with(F::WIDEBAND_SPEECH),
    ),
    Id::new(
        Match::Device(0x13d3, 0x3614),
        F::MEDIATEK.with(F::WIDEBAND_SPEECH),
    ),
    Id::new(
        Match::Device(0x13d3, 0x3615),
        F::MEDIATEK.with(F::WIDEBAND_SPEECH),
    ),
    Id::new(
        Match::Device(0x13d3, 0x3633),
        F::MEDIATEK.with(F::WIDEBAND_SPEECH),
    ),
    Id::new(
        Match::Device(0x35f5, 0x7922),
        F::MEDIATEK.with(F::WIDEBAND_SPEECH),
    ),
    // Additional MediaTek MT7925 Bluetooth devices
    Id::new(
        Match::Device(0x0489, 0xe111),
        F::MEDIATEK.with(F::WIDEBAND_SPEECH),
    ),
    Id::new(
        Match::Device(0x0489, 0xe113),
        F::MEDIATEK.with(F::WIDEBAND_SPEECH),
    ),
    Id::new(
        Match::Device(0x0489, 0xe118),
        F::MEDIATEK.with(F::WIDEBAND_SPEECH),
    ),
    Id::new(
        Match::Device(0x0489, 0xe11e),
        F::MEDIATEK.with(F::WIDEBAND_SPEECH),
    ),
    Id::new(
        Match::Device(0x0489, 0xe124),
        F::MEDIATEK.with(F::WIDEBAND_SPEECH),
    ),
    Id::new(
        Match::Device(0x0489, 0xe139),
        F::MEDIATEK.with(F::WIDEBAND_SPEECH),
    ),
    Id::new(
        Match::Device(0x0489, 0xe13a),
        F::MEDIATEK.with(F::WIDEBAND_SPEECH),
    ),
    Id::new(
        Match::Device(0x0489, 0xe0fa),
        F::MEDIATEK.with(F::WIDEBAND_SPEECH),
    ),
    Id::new(
        Match::Device(0x0489, 0xe10f),
        F::MEDIATEK.with(F::WIDEBAND_SPEECH),
    ),
    Id::new(
        Match::Device(0x0489, 0xe110),
        F::MEDIATEK.with(F::WIDEBAND_SPEECH),
    ),
    Id::new(
        Match::Device(0x0489, 0xe116),
        F::MEDIATEK.with(F::WIDEBAND_SPEECH),
    ),
    Id::new(
        Match::Device(0x13d3, 0x3588),
        F::MEDIATEK.with(F::WIDEBAND_SPEECH),
    ),
    Id::new(
        Match::Device(0x0489, 0xe14e),
        F::MEDIATEK.with(F::WIDEBAND_SPEECH),
    ),
    Id::new(
        Match::Device(0x0489, 0xe14f),
        F::MEDIATEK.with(F::WIDEBAND_SPEECH),
    ),
    Id::new(
        Match::Device(0x0489, 0xe150),
        F::MEDIATEK.with(F::WIDEBAND_SPEECH),
    ),
    Id::new(
        Match::Device(0x0489, 0xe151),
        F::MEDIATEK.with(F::WIDEBAND_SPEECH),
    ),
    Id::new(
        Match::Device(0x0e8d, 0x8c38),
        F::MEDIATEK.with(F::WIDEBAND_SPEECH),
    ),
    Id::new(
        Match::Device(0x13d3, 0x3602),
        F::MEDIATEK.with(F::WIDEBAND_SPEECH),
    ),
    Id::new(
        Match::Device(0x13d3, 0x3603),
        F::MEDIATEK.with(F::WIDEBAND_SPEECH),
    ),
    Id::new(
        Match::Device(0x13d3, 0x3604),
        F::MEDIATEK.with(F::WIDEBAND_SPEECH),
    ),
    Id::new(
        Match::Device(0x13d3, 0x3608),
        F::MEDIATEK.with(F::WIDEBAND_SPEECH),
    ),
    Id::new(
        Match::Device(0x13d3, 0x3609),
        F::MEDIATEK.with(F::WIDEBAND_SPEECH),
    ),
    Id::new(
        Match::Device(0x13d3, 0x3613),
        F::MEDIATEK.with(F::WIDEBAND_SPEECH),
    ),
    Id::new(
        Match::Device(0x13d3, 0x3625),
        F::MEDIATEK.with(F::WIDEBAND_SPEECH),
    ),
    Id::new(
        Match::Device(0x13d3, 0x3627),
        F::MEDIATEK.with(F::WIDEBAND_SPEECH),
    ),
    Id::new(
        Match::Device(0x13d3, 0x3628),
        F::MEDIATEK.with(F::WIDEBAND_SPEECH),
    ),
    Id::new(
        Match::Device(0x13d3, 0x3630),
        F::MEDIATEK.with(F::WIDEBAND_SPEECH),
    ),
    Id::new(
        Match::Device(0x13d3, 0x3631),
        F::MEDIATEK.with(F::WIDEBAND_SPEECH),
    ),
    Id::new(
        Match::Device(0x2c7c, 0x7009),
        F::MEDIATEK.with(F::WIDEBAND_SPEECH),
    ),
    // Additional Realtek 8723AE Bluetooth devices
    Id::new(Match::Device(0x0930, 0x021d), F::REALTEK),
    Id::new(Match::Device(0x13d3, 0x3394), F::REALTEK),
    // Additional Realtek 8723BE Bluetooth devices
    Id::new(Match::Device(0x0489, 0xe085), F::REALTEK),
    Id::new(Match::Device(0x0489, 0xe08b), F::REALTEK),
    Id::new(Match::Device(0x04f2, 0xb49f), F::REALTEK),
    Id::new(Match::Device(0x13d3, 0x3410), F::REALTEK),
    Id::new(Match::Device(0x13d3, 0x3416), F::REALTEK),
    Id::new(Match::Device(0x13d3, 0x3459), F::REALTEK),
    Id::new(Match::Device(0x13d3, 0x3494), F::REALTEK),
    // Additional Realtek 8723BU Bluetooth devices
    Id::new(Match::Device(0x7392, 0xa611), F::REALTEK),
    Id::new(Match::Device(0x2c0a, 0x8761), F::REALTEK),
    // Additional Realtek 8723DE Bluetooth devices
    Id::new(Match::Device(0x0bda, 0xb009), F::REALTEK),
    Id::new(Match::Device(0x2ff8, 0xb011), F::REALTEK),
    // Additional Realtek 8761BUV Bluetooth devices
    Id::new(
        Match::Device(0x2c4e, 0x0115),
        F::REALTEK.with(F::WIDEBAND_SPEECH),
    ),
    Id::new(
        Match::Device(0x2357, 0x0604),
        F::REALTEK.with(F::WIDEBAND_SPEECH),
    ),
    Id::new(
        Match::Device(0x2357, 0x0607),
        F::REALTEK.with(F::WIDEBAND_SPEECH),
    ),
    Id::new(
        Match::Device(0x0b05, 0x190e),
        F::REALTEK.with(F::WIDEBAND_SPEECH),
    ),
    Id::new(
        Match::Device(0x2550, 0x8761),
        F::REALTEK.with(F::WIDEBAND_SPEECH),
    ),
    Id::new(
        Match::Device(0x0bda, 0x8771),
        F::REALTEK.with(F::WIDEBAND_SPEECH),
    ),
    Id::new(
        Match::Device(0x6655, 0x8771),
        F::REALTEK.with(F::WIDEBAND_SPEECH),
    ),
    Id::new(
        Match::Device(0x7392, 0xc611),
        F::REALTEK.with(F::WIDEBAND_SPEECH),
    ),
    Id::new(
        Match::Device(0x2b89, 0x8761),
        F::REALTEK.with(F::WIDEBAND_SPEECH),
    ),
    Id::new(
        Match::Device(0x2b89, 0x6275),
        F::REALTEK.with(F::WIDEBAND_SPEECH),
    ),
    Id::new(
        Match::Device(0x37ad, 0x0600),
        F::REALTEK.with(F::WIDEBAND_SPEECH),
    ),
    Id::new(
        Match::Device(0x14b0, 0x047a),
        F::REALTEK.with(F::WIDEBAND_SPEECH),
    ),
    // Additional Realtek 8761CU Bluetooth devices
    Id::new(
        Match::Device(0x0b05, 0x1bef),
        F::REALTEK.with(F::WIDEBAND_SPEECH),
    ),
    Id::new(
        Match::Device(0x0b05, 0x1d70),
        F::REALTEK.with(F::WIDEBAND_SPEECH),
    ),
    // Additional Realtek 8821AE Bluetooth devices
    Id::new(Match::Device(0x0b05, 0x17dc), F::REALTEK),
    Id::new(Match::Device(0x13d3, 0x3414), F::REALTEK),
    Id::new(Match::Device(0x13d3, 0x3458), F::REALTEK),
    Id::new(Match::Device(0x13d3, 0x3461), F::REALTEK),
    Id::new(Match::Device(0x13d3, 0x3462), F::REALTEK),
    // Additional Realtek 8822BE Bluetooth devices
    Id::new(Match::Device(0x13d3, 0x3526), F::REALTEK),
    Id::new(Match::Device(0x0b05, 0x185c), F::REALTEK),
    // Additional Realtek 8822CE Bluetooth devices
    Id::new(
        Match::Device(0x04ca, 0x4005),
        F::REALTEK.with(F::WIDEBAND_SPEECH),
    ),
    Id::new(
        Match::Device(0x04c5, 0x161f),
        F::REALTEK.with(F::WIDEBAND_SPEECH),
    ),
    Id::new(
        Match::Device(0x0b05, 0x18ef),
        F::REALTEK.with(F::WIDEBAND_SPEECH),
    ),
    Id::new(
        Match::Device(0x13d3, 0x3548),
        F::REALTEK.with(F::WIDEBAND_SPEECH),
    ),
    Id::new(
        Match::Device(0x13d3, 0x3549),
        F::REALTEK.with(F::WIDEBAND_SPEECH),
    ),
    Id::new(
        Match::Device(0x13d3, 0x3553),
        F::REALTEK.with(F::WIDEBAND_SPEECH),
    ),
    Id::new(
        Match::Device(0x13d3, 0x3555),
        F::REALTEK.with(F::WIDEBAND_SPEECH),
    ),
    Id::new(
        Match::Device(0x2ff8, 0x3051),
        F::REALTEK.with(F::WIDEBAND_SPEECH),
    ),
    Id::new(
        Match::Device(0x1358, 0xc123),
        F::REALTEK.with(F::WIDEBAND_SPEECH),
    ),
    Id::new(
        Match::Device(0x0bda, 0xc123),
        F::REALTEK.with(F::WIDEBAND_SPEECH),
    ),
    Id::new(
        Match::Device(0x1357, 0xc123),
        F::REALTEK.with(F::WIDEBAND_SPEECH),
    ),
    Id::new(
        Match::Device(0x0cb5, 0xc547),
        F::REALTEK.with(F::WIDEBAND_SPEECH),
    ),
    // Barrot Technology Bluetooth devices
    Id::new(Match::Device(0x33fa, 0x0010), F::BARROT),
    Id::new(Match::Device(0x33fa, 0x0012), F::BARROT),
    // Actions Semiconductor ATS2851 based devices
    Id::new(Match::Device(0x10d7, 0xb012), F::ACTIONS_SEMI),
    // Silicon Wave based devices
    Id::new(Match::Device(0x0c10, 0x0000), F::SWAVE),
];

/// The first row of `table` that matches (`usb_match_id`).
#[must_use]
pub fn lookup(table: &[Id], d: &DeviceIds, i: &InterfaceIds) -> Option<Id> {
    table.iter().copied().find(|id| id.matcher.matches(d, i))
}

/// Why `btusb_probe` declined an interface.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Hash)]
pub enum Decline {
    /// No `btusb_table` row matches.
    NoMatch,
    /// `BTUSB_IFNUM_2` and the interface is neither 0 nor 2.
    Ifnum,
    /// `BTUSB_IGNORE`.
    Ignored,
}

impl core::fmt::Display for Decline {
    fn fmt(&self, f: &mut core::fmt::Formatter<'_>) -> core::fmt::Result {
        f.write_str(match self {
            Self::NoMatch => "no btusb_table row matches",
            Self::Ifnum => "BTUSB_IFNUM_2 on an interface other than 0 or 2",
            Self::Ignored => "BTUSB_IGNORE",
        })
    }
}

/// The table half of `btusb_probe`: the binding row, its flags, or the
/// `quirks_table` row's when the binding row carries none; `IFNUM_2` and
/// `IGNORE` applied. The `ATH3012` firmware check needs the device (see
/// [`ath3012_binds`]).
pub fn match_interface(d: &DeviceIds, i: &InterfaceIds) -> Result<BtUsbFlags, Decline> {
    let id = lookup(BTUSB_TABLE, d, i).ok_or(Decline::NoMatch)?;
    if id.flags.contains(F::IFNUM_2) && i.number != 0 && i.number != 2 {
        return Err(Decline::Ifnum);
    }
    let flags = if id.flags.is_empty() {
        lookup(QUIRKS_TABLE, d, i).map_or(id.flags, |q| q.flags)
    } else {
        id.flags
    };
    if flags.contains(F::IGNORE) {
        return Err(Decline::Ignored);
    }
    Ok(flags)
}

/// `btusb_probe`'s `BTUSB_ATH3012` check: firmware older than 0x0001
/// binds only when `btusb_qca_need_patch` says the ROM needs a patch
/// (`rom_version` from `QCA_GET_TARGET_VERSION`; `None` when that request
/// failed, which Linux treats as "no patch needed").
#[must_use]
pub const fn ath3012_binds(bcd_device: u16, rom_version: Option<u32>) -> bool {
    if bcd_device > 0x0001 {
        return true;
    }
    match rom_version {
        Some(v) => v & !0xffff == 0,
        None => false,
    }
}

/// `btusb` module parameters.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Hash)]
pub struct Params {
    /// `reset` (default true): send HCI Reset at open; false sets
    /// `HCI_QUIRK_RESET_ON_CLOSE`.
    pub reset: bool,
    /// `force_scofix`.
    pub force_scofix: bool,
    /// `disable_scofix`.
    pub disable_scofix: bool,
}

impl Params {
    /// Linux's defaults.
    pub const LINUX: Self = Self {
        reset: true,
        force_scofix: false,
        disable_scofix: false,
    };
}

impl Default for Params {
    fn default() -> Self {
        Self::LINUX
    }
}

/// The vendor setup `btusb_probe` installs as `hdev->setup` (or
/// `setup_on_usb`).
#[derive(Debug, Clone, Copy, PartialEq, Eq, Hash)]
pub enum Setup {
    /// None: the generic path.
    None,
    /// `btusb_setup_csr`: detect CSR clones from Read Local Version.
    Csr,
    /// `btusb_setup_bcm92035`: one vendor command.
    Bcm92035,
    /// `btbcm_setup_patchram` / `btbcm_setup_apple`.
    Broadcom,
    /// `btintel_configure_setup`.
    Intel,
    /// `btusb_setup_realtek`.
    Realtek,
    /// `btusb_mtk_setup`.
    Mediatek,
    /// `btusb_setup_qca` (`setup_on_usb`).
    Qca,
    /// `btusb_qcom_setup`.
    Qualcomm,
}

impl Setup {
    /// Does it download firmware (a gap here: the controller is left as
    /// the ROM brought it up)?
    #[must_use]
    pub const fn is_firmware(self) -> bool {
        !matches!(self, Self::None | Self::Csr | Self::Bcm92035)
    }
}

/// What `btusb_probe` derives from the flags: the HCI quirks, the command
/// request (`cmdreq_type`, `cmdreq`), the setup hook, whether the
/// isochronous interface is used.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Hash)]
pub struct Binding {
    /// The flags.
    pub flags: BtUsbFlags,
    /// `HCI_QUIRK_*` to start with.
    pub quirks: Quirks,
    /// `bmRequestType` of the command control transfer.
    pub cmdreq_type: u8,
    /// `bRequest` of the command control transfer.
    pub cmdreq: u8,
    /// The setup hook.
    pub setup: Setup,
    /// Claim interface `ifnum + 1` for SCO (`data->isoc`).
    pub isoc: bool,
    /// Prefer altsetting 3 for wideband speech (`BTUSB_USE_ALT3_FOR_WBS`).
    pub use_alt3_for_wbs: bool,
}

/// `USB_TYPE_CLASS`.
pub const USB_TYPE_CLASS: u8 = 0x20;
/// `USB_TYPE_VENDOR`.
pub const USB_TYPE_VENDOR: u8 = 0x40;

/// The flag-to-behaviour half of `btusb_probe`, in its order (later
/// assignments win, as in Linux). `dev` supplies `bcdDevice` and the
/// ids the CSR and sniffer rules read.
#[must_use]
pub fn binding(flags: BtUsbFlags, dev: &DeviceIds, params: &Params) -> Binding {
    let mut q = Quirks::NONE;
    let (mut cmdreq_type, mut cmdreq) = (USB_TYPE_CLASS, 0x00);
    if flags.contains(F::AMP) {
        cmdreq_type = USB_TYPE_CLASS | 0x01;
        cmdreq = 0x2b;
    }
    let mut setup = Setup::None;
    if flags.intersects(F::CW6622 | F::BCM2045) {
        q |= Quirks::BROKEN_STORED_LINK_KEY;
    }
    if flags.contains(F::BCM92035) {
        setup = Setup::Bcm92035;
    }
    if flags.intersects(F::BCM_PATCHRAM | F::BCM_APPLE) {
        setup = Setup::Broadcom;
    }
    if flags.contains(F::INTEL_COMBINED) {
        setup = Setup::Intel;
    }
    if flags.contains(F::MEDIATEK) {
        setup = Setup::Mediatek;
        q |= Quirks::BROKEN_ENHANCED_SETUP_SYNC_CONN | Quirks::NON_PERSISTENT_SETUP;
    }
    if flags.contains(F::SWAVE) {
        q |= Quirks::FIXUP_INQUIRY_MODE | Quirks::BROKEN_LOCAL_COMMANDS;
    }
    if flags.contains(F::INTEL_BOOT) {
        q |= Quirks::RAW_DEVICE;
    }
    if flags.contains(F::ATH3012) {
        setup = Setup::Qca;
        q |= Quirks::SIMULTANEOUS_DISCOVERY | Quirks::STRICT_DUPLICATE_FILTER;
    }
    if flags.intersects(F::QCA_ROME | F::QCA_WCN6855) {
        setup = Setup::Qca;
        q |= Quirks::SIMULTANEOUS_DISCOVERY;
    }
    if flags.contains(F::QUALCOMM) {
        setup = Setup::Qualcomm;
    }
    let mut isoc = !flags.contains(F::AMP);
    let use_alt3_for_wbs = flags.contains(F::REALTEK);
    if flags.contains(F::REALTEK) {
        setup = Setup::Realtek;
    }
    if flags.contains(F::ACTIONS_SEMI) {
        q |= Quirks::BROKEN_ERR_DATA_REPORTING
            | Quirks::BROKEN_READ_TRANSMIT_POWER
            | Quirks::BROKEN_SET_RPA_TIMEOUT
            | Quirks::BROKEN_EXT_SCAN
            | Quirks::BROKEN_READ_ENC_KEY_SIZE
            | Quirks::BROKEN_EXT_CREATE_CONN
            | Quirks::BROKEN_WRITE_AUTH_PAYLOAD_TIMEOUT;
    }
    if !params.reset {
        q |= Quirks::RESET_ON_CLOSE;
    }
    if (params.force_scofix || flags.contains(F::WRONG_SCO_MTU)) && !params.disable_scofix {
        q |= Quirks::FIXUP_BUFFER_SIZE;
    }
    if flags.contains(F::BROKEN_ISOC) {
        isoc = false;
    }
    if flags.contains(F::WIDEBAND_SPEECH) {
        q |= Quirks::WIDEBAND_SPEECH_SUPPORTED;
    }
    if flags.contains(F::INVALID_LE_STATES) {
        q |= Quirks::BROKEN_LE_STATES;
    }
    if flags.contains(F::DIGIANSWER) {
        cmdreq_type = USB_TYPE_VENDOR;
        q |= Quirks::RESET_ON_CLOSE;
    }
    if flags.contains(F::CSR) {
        // "Old firmware would otherwise execute USB reset".
        if dev.bcd_device < 0x117 {
            q |= Quirks::RESET_ON_CLOSE;
        }
        q |= Quirks::SIMULTANEOUS_DISCOVERY;
        // Fake CSR devices with broken commands.
        if dev.vendor == 0x0a12 && dev.product == 0x0001 {
            setup = Setup::Csr;
        }
    }
    if flags.contains(F::SNIFFER) && dev.bcd_device > 0x997 {
        q |= Quirks::RAW_DEVICE;
    }
    Binding {
        flags,
        quirks: q,
        cmdreq_type,
        cmdreq,
        setup,
        isoc,
        use_alt3_for_wbs,
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use proptest::prelude::*;

    fn dev(vendor: u16, product: u16, bcd: u16, class: (u8, u8, u8)) -> DeviceIds {
        DeviceIds {
            vendor,
            product,
            bcd_device: bcd,
            class: class.0,
            sub_class: class.1,
            protocol: class.2,
        }
    }
    const BT: InterfaceIds = InterfaceIds {
        number: 0,
        class: 0xe0,
        sub_class: 1,
        protocol: 1,
    };

    #[test]
    fn table_sizes_match_btusb_main_c() {
        assert_eq!(BTUSB_TABLE.len(), 32);
        assert_eq!(QUIRKS_TABLE.len(), 376);
        assert_eq!(
            QUIRKS_TABLE
                .iter()
                .filter(|i| matches!(i.matcher, Match::Device(..)))
                .count(),
            372
        );
        assert_eq!(
            QUIRKS_TABLE[0],
            Id::new(Match::Device(0x0a12, 0x0001), F::CSR)
        );
        assert_eq!(BtUsbFlags::QUALCOMM.0, 1 << 30);
        assert_eq!(BtUsbFlags::ALL.len(), 30);
    }

    #[test]
    fn generic_device_binds_with_no_flags() {
        // QEMU's old usb-bt-dongle, a generic dongle.
        let d = dev(0x1234, 0x5678, 0x0100, (0xe0, 1, 1));
        assert_eq!(match_interface(&d, &BT), Ok(BtUsbFlags::NONE));
        let b = binding(BtUsbFlags::NONE, &d, &Params::LINUX);
        assert_eq!(
            (b.cmdreq_type, b.cmdreq, b.setup, b.isoc),
            (0x20, 0, Setup::None, true)
        );
        assert_eq!(b.quirks, Quirks::NONE);
    }

    #[test]
    fn quirk_rows_and_ignore() {
        // A CSR BlueCore by id: the generic row has no flags, quirks_table gives CSR.
        let csr = dev(0x0a12, 0x0001, 0x0100, (0xe0, 1, 1));
        let f = match_interface(&csr, &BT).unwrap();
        assert_eq!(f, F::CSR);
        let b = binding(f, &csr, &Params::LINUX);
        assert!(
            b.quirks
                .contains(Quirks::RESET_ON_CLOSE | Quirks::SIMULTANEOUS_DISCOVERY)
        );
        assert_eq!(b.setup, Setup::Csr);
        let newer = dev(0x0a12, 0x0001, 0x0134, (0xe0, 1, 1));
        assert!(
            !binding(f, &newer, &Params::LINUX)
                .quirks
                .contains(Quirks::RESET_ON_CLOSE)
        );
        // BCM2033 without firmware is ignored.
        assert_eq!(
            match_interface(&dev(0x0a5c, 0x2033, 0, (0xe0, 1, 1)), &BT),
            Err(Decline::Ignored)
        );
        // A vendor-specific device class does not match the interface row.
        assert_eq!(
            match_interface(&dev(0x1234, 0x5678, 0, (0xff, 0, 0)), &BT),
            Err(Decline::NoMatch)
        );
        // Apple: interfaces 0 and 2 only.
        let apple = InterfaceIds {
            number: 1,
            class: 0xff,
            sub_class: 1,
            protocol: 1,
        };
        assert_eq!(
            match_interface(&dev(0x05ac, 0x8290, 0, (0xff, 0, 0)), &apple),
            Err(Decline::Ifnum)
        );
        // Intel bootloader in btusb_table: raw device, broken isoc.
        let intel = dev(0x8087, 0x0a5a, 0, (0xff, 0, 0));
        let f = match_interface(&intel, &BT).unwrap();
        let b = binding(f, &intel, &Params::LINUX);
        assert!(b.quirks.contains(Quirks::RAW_DEVICE) && !b.isoc);
    }

    #[test]
    fn module_params() {
        let d = dev(1, 2, 3, (0xe0, 1, 1));
        let p = Params {
            reset: false,
            force_scofix: true,
            disable_scofix: false,
        };
        let q = binding(F::NONE, &d, &p).quirks;
        assert!(q.contains(Quirks::RESET_ON_CLOSE | Quirks::FIXUP_BUFFER_SIZE));
        let p = Params {
            disable_scofix: true,
            ..p
        };
        assert!(
            !binding(F::WRONG_SCO_MTU, &d, &p)
                .quirks
                .contains(Quirks::FIXUP_BUFFER_SIZE)
        );
        assert!(ath3012_binds(0x0002, None));
        assert!(!ath3012_binds(0x0001, None));
        assert!(ath3012_binds(0x0001, Some(0x0000_0201)));
        assert!(!ath3012_binds(0x0001, Some(0x0031_0101)));
    }

    proptest! {
        /// Lookup returns the first matching row, and every Device row of
        /// quirks_table finds itself or an earlier row with the same ids.
        #[test]
        fn first_match_wins(i in 0usize..376) {
            let row = QUIRKS_TABLE[i];
            if let Match::Device(v, p) = row.matcher {
                let d = dev(v, p, 0, (0xe0, 1, 1));
                let hit = lookup(QUIRKS_TABLE, &d, &BT).unwrap();
                let first = QUIRKS_TABLE.iter().position(|r| r.matcher.matches(&d, &BT)).unwrap();
                prop_assert!(first <= i);
                prop_assert_eq!(hit, QUIRKS_TABLE[first]);
            }
        }

        /// The derived binding is total and its request type is one of
        /// Linux's three.
        #[test]
        fn binding_total(f in any::<u32>(), bcd in any::<u16>(), v in any::<u16>(), p in any::<u16>(), reset in any::<bool>()) {
            let d = dev(v, p, bcd, (0xe0, 1, 1));
            let b = binding(BtUsbFlags(f), &d, &Params { reset, ..Params::LINUX });
            prop_assert!(matches!(b.cmdreq_type, 0x20 | 0x21 | 0x40));
            prop_assert_eq!(b.quirks.contains(Quirks::RESET_ON_CLOSE) && !reset, !reset);
        }
    }
}
