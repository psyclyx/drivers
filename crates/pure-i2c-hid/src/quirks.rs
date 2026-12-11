//! Device quirks, from Linux `i2c_hid_quirks[]` and `i2c_hid_lookup_quirk`
//! (`drivers/hid/i2c-hid/i2c-hid-core.c`).
//!
//! The table is keyed on the vendor and product ids of the HID descriptor
//! (`wVendorID`/`wProductID`), so the lookup happens after the descriptor
//! is fetched, as `__i2c_hid_core_probe` does it. The DMI-keyed tables of
//! `i2c-hid-dmi-quirks.c` (descriptor overrides for devices whose firmware
//! has none) stay the caller's.

use pure_hw::flags;

flags! {
    /// I2C-HID quirks, bit-compatible with Linux's `I2C_HID_QUIRK_*`.
    pub struct Quirks(u32) {
        /// No interrupt (and no reset acknowledgement) after `RESET`: wait
        /// a fixed `Timeouts::no_irq_after_reset` instead.
        NO_IRQ_AFTER_RESET = 0, "I2C_HID_QUIRK_NO_IRQ_AFTER_RESET";
        /// The device raises its interrupt with nothing to say and a length
        /// of `0xffff`; drop such reads quietly.
        BOGUS_IRQ = 1, "I2C_HID_QUIRK_BOGUS_IRQ";
        /// Reset (rather than just power on) on resume.
        RESET_ON_RESUME = 2, "I2C_HID_QUIRK_RESET_ON_RESUME";
        /// The device's input length field is unreliable: replace an
        /// out-of-range length by the read size.
        BAD_INPUT_SIZE = 3, "I2C_HID_QUIRK_BAD_INPUT_SIZE";
        /// Do not send `SET_POWER ON` after a reset.
        NO_WAKEUP_AFTER_RESET = 4, "I2C_HID_QUIRK_NO_WAKEUP_AFTER_RESET";
        /// Do not send `SET_POWER SLEEP` on suspend.
        NO_SLEEP_ON_SUSPEND = 5, "I2C_HID_QUIRK_NO_SLEEP_ON_SUSPEND";
        /// Wait `Timeouts::resume_wakeup_delay` before waking on resume.
        DELAY_WAKEUP_AFTER_RESUME = 6, "I2C_HID_QUIRK_DELAY_WAKEUP_AFTER_RESUME";
        /// Send another `SET_POWER ON` once the device is registered.
        RE_POWER_ON = 7, "I2C_HID_QUIRK_RE_POWER_ON";
    }
}

/// A HID device's identity as the HID descriptor gives it.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Hash)]
pub struct HidId {
    /// `wVendorID`.
    pub vendor: u16,
    /// `wProductID`.
    pub product: u16,
}

impl HidId {
    /// An id.
    #[must_use]
    pub const fn new(vendor: u16, product: u16) -> Self {
        Self { vendor, product }
    }
}

/// One row of [`I2C_HID_QUIRKS`]: `product` `None` is `HID_ANY_ID`.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct QuirkEntry {
    /// `idVendor`.
    pub vendor: u16,
    /// `idProduct`, or any.
    pub product: Option<u16>,
    /// The quirks.
    pub quirks: Quirks,
}

const fn row(vendor: u16, product: Option<u16>, quirks: Quirks) -> QuirkEntry {
    QuirkEntry {
        vendor,
        product,
        quirks,
    }
}

/// Vendor and product ids from `drivers/hid/hid-ids.h`.
pub mod ids {
    /// `I2C_VENDOR_ID_HANTICK`.
    pub const I2C_VENDOR_ID_HANTICK: u16 = 0x0911;
    /// `I2C_PRODUCT_ID_HANTICK_5288`.
    pub const I2C_PRODUCT_ID_HANTICK_5288: u16 = 0x5288;
    /// `I2C_VENDOR_ID_ITE`.
    pub const I2C_VENDOR_ID_ITE: u16 = 0x103c;
    /// `I2C_DEVICE_ID_ITE_VOYO_WINPAD_A15`.
    pub const I2C_DEVICE_ID_ITE_VOYO_WINPAD_A15: u16 = 0x184f;
    /// `USB_VENDOR_ID_ITE`.
    pub const USB_VENDOR_ID_ITE: u16 = 0x048d;
    /// `I2C_DEVICE_ID_ITE_LENOVO_YOGA_SLIM_7X_G11_KEYBOARD`.
    pub const I2C_DEVICE_ID_ITE_LENOVO_YOGA_SLIM_7X_G11_KEYBOARD: u16 = 0x83db;
    /// `I2C_DEVICE_ID_ITE_LENOVO_LEGION_Y720`.
    pub const I2C_DEVICE_ID_ITE_LENOVO_LEGION_Y720: u16 = 0x837a;
    /// `I2C_VENDOR_ID_RAYDIUM`.
    pub const I2C_VENDOR_ID_RAYDIUM: u16 = 0x2386;
    /// `I2C_PRODUCT_ID_RAYDIUM_3118`.
    pub const I2C_PRODUCT_ID_RAYDIUM_3118: u16 = 0x3118;
    /// `USB_VENDOR_ID_ALPS_JP`.
    pub const USB_VENDOR_ID_ALPS_JP: u16 = 0x044e;
    /// `I2C_VENDOR_ID_SYNAPTICS`.
    pub const I2C_VENDOR_ID_SYNAPTICS: u16 = 0x06cb;
    /// `I2C_PRODUCT_ID_SYNAPTICS_SYNA2393`.
    pub const I2C_PRODUCT_ID_SYNAPTICS_SYNA2393: u16 = 0x7a13;
    /// `I2C_VENDOR_ID_CIRQUE`.
    pub const I2C_VENDOR_ID_CIRQUE: u16 = 0x0488;
    /// `I2C_PRODUCT_ID_CIRQUE_1063`.
    pub const I2C_PRODUCT_ID_CIRQUE_1063: u16 = 0x1063;
    /// `I2C_PRODUCT_ID_CIRQUE_D0C1`.
    pub const I2C_PRODUCT_ID_CIRQUE_D0C1: u16 = 0xd0c1;
    /// `I2C_VENDOR_ID_QTEC`.
    pub const I2C_VENDOR_ID_QTEC: u16 = 0x6243;
    /// `USB_VENDOR_ID_ELAN`.
    pub const USB_VENDOR_ID_ELAN: u16 = 0x04f3;
    /// `I2C_VENDOR_ID_GOODIX`.
    pub const I2C_VENDOR_ID_GOODIX: u16 = 0x27c6;
    /// `I2C_DEVICE_ID_GOODIX_0D42`.
    pub const I2C_DEVICE_ID_GOODIX_0D42: u16 = 0x0d42;
    /// `I2C_VENDOR_ID_BLTP`.
    pub const I2C_VENDOR_ID_BLTP: u16 = 0x36b6;
    /// `I2C_PRODUCT_ID_BLTP7853`.
    pub const I2C_PRODUCT_ID_BLTP7853: u16 = 0xc001;
}

#[allow(clippy::wildcard_imports)]
use ids::*;

/// `i2c_hid_quirks[]`, in Linux's order.
pub const I2C_HID_QUIRKS: &[QuirkEntry] = &[
    row(
        I2C_VENDOR_ID_HANTICK,
        Some(I2C_PRODUCT_ID_HANTICK_5288),
        Quirks::NO_IRQ_AFTER_RESET.with(Quirks::BAD_INPUT_SIZE),
    ),
    row(
        I2C_VENDOR_ID_ITE,
        Some(I2C_DEVICE_ID_ITE_VOYO_WINPAD_A15),
        Quirks::NO_IRQ_AFTER_RESET,
    ),
    row(
        USB_VENDOR_ID_ITE,
        Some(I2C_DEVICE_ID_ITE_LENOVO_YOGA_SLIM_7X_G11_KEYBOARD),
        Quirks::NO_IRQ_AFTER_RESET,
    ),
    row(
        I2C_VENDOR_ID_RAYDIUM,
        Some(I2C_PRODUCT_ID_RAYDIUM_3118),
        Quirks::NO_IRQ_AFTER_RESET,
    ),
    row(USB_VENDOR_ID_ALPS_JP, None, Quirks::RESET_ON_RESUME),
    row(
        I2C_VENDOR_ID_SYNAPTICS,
        Some(I2C_PRODUCT_ID_SYNAPTICS_SYNA2393),
        Quirks::RESET_ON_RESUME,
    ),
    row(
        USB_VENDOR_ID_ITE,
        Some(I2C_DEVICE_ID_ITE_LENOVO_LEGION_Y720),
        Quirks::BAD_INPUT_SIZE,
    ),
    row(
        I2C_VENDOR_ID_CIRQUE,
        Some(I2C_PRODUCT_ID_CIRQUE_1063),
        Quirks::NO_SLEEP_ON_SUSPEND,
    ),
    row(
        I2C_VENDOR_ID_CIRQUE,
        Some(I2C_PRODUCT_ID_CIRQUE_D0C1),
        Quirks::NO_IRQ_AFTER_RESET,
    ),
    // "Without additional power on command, at least some QTEC devices send garbage"
    row(I2C_VENDOR_ID_QTEC, None, Quirks::RE_POWER_ON),
    // "Sending the wakeup after reset actually break ELAN touchscreen controller"
    row(
        USB_VENDOR_ID_ELAN,
        None,
        Quirks::NO_WAKEUP_AFTER_RESET.with(Quirks::BOGUS_IRQ),
    ),
    row(
        I2C_VENDOR_ID_GOODIX,
        Some(I2C_DEVICE_ID_GOODIX_0D42),
        Quirks::DELAY_WAKEUP_AFTER_RESUME,
    ),
    row(
        I2C_VENDOR_ID_BLTP,
        Some(I2C_PRODUCT_ID_BLTP7853),
        Quirks::NO_IRQ_AFTER_RESET,
    ),
];

/// `i2c_hid_lookup_quirk`: the quirks of the *last* row matching `id`
/// (Linux overwrites on every match), or none.
#[must_use]
pub fn lookup(id: HidId) -> Quirks {
    let mut q = Quirks::NONE;
    for e in I2C_HID_QUIRKS {
        if e.vendor == id.vendor && e.product.is_none_or(|p| p == id.product) {
            q = e.quirks;
        }
    }
    q
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn linux_bits_and_rows() {
        assert_eq!(Quirks::NO_IRQ_AFTER_RESET.0, 1);
        assert_eq!(Quirks::RE_POWER_ON.0, 1 << 7);
        assert_eq!(
            lookup(HidId::new(0x0911, 0x5288)),
            Quirks::NO_IRQ_AFTER_RESET | Quirks::BAD_INPUT_SIZE
        );
        assert_eq!(
            lookup(HidId::new(0x04f3, 0x1234)),
            Quirks::NO_WAKEUP_AFTER_RESET | Quirks::BOGUS_IRQ
        );
        assert_eq!(lookup(HidId::new(0x044e, 0)), Quirks::RESET_ON_RESUME);
        assert_eq!(
            lookup(HidId::new(0x0488, 0x1063)),
            Quirks::NO_SLEEP_ON_SUSPEND
        );
        assert_eq!(lookup(HidId::new(0x0488, 0x1064)), Quirks::NONE);
        assert_eq!(lookup(HidId::new(0x1234, 0x5678)), Quirks::NONE);
        assert_eq!(I2C_HID_QUIRKS.len(), 13);
    }
}
