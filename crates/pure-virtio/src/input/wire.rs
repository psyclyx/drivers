//! virtio-input on-the-wire structures (`include/uapi/linux/virtio_input.h`,
//! `include/uapi/linux/input-event-codes.h`): the select/subsel
//! configuration window, `virtio_input_event`, the Linux event type codes
//! and their counts. Pure codecs over bytes.

use pure_hw::ByteSource;

/// `VIRTIO_INPUT_CFG_UNSET`.
pub const CFG_UNSET: u8 = 0x00;
/// `VIRTIO_INPUT_CFG_ID_NAME`: `u.string` is the device name.
pub const CFG_ID_NAME: u8 = 0x01;
/// `VIRTIO_INPUT_CFG_ID_SERIAL`.
pub const CFG_ID_SERIAL: u8 = 0x02;
/// `VIRTIO_INPUT_CFG_ID_DEVIDS`: `u.ids`.
pub const CFG_ID_DEVIDS: u8 = 0x03;
/// `VIRTIO_INPUT_CFG_PROP_BITS`: `u.bitmap` of `INPUT_PROP_*`.
pub const CFG_PROP_BITS: u8 = 0x10;
/// `VIRTIO_INPUT_CFG_EV_BITS`: `u.bitmap` of the codes of event type
/// `subsel`.
pub const CFG_EV_BITS: u8 = 0x11;
/// `VIRTIO_INPUT_CFG_ABS_INFO`: `u.abs` for axis `subsel`.
pub const CFG_ABS_INFO: u8 = 0x12;

/// `struct virtio_input_config` field offsets.
pub mod config {
    /// `select` (u8, rw).
    pub const SELECT: usize = 0;
    /// `subsel` (u8, rw).
    pub const SUBSEL: usize = 1;
    /// `size` (u8, ro): bytes of `u` that are valid.
    pub const SIZE: usize = 2;
    /// `u` (128 bytes).
    pub const U: usize = 8;
    /// `sizeof(u)`.
    pub const U_LEN: usize = 128;
    /// `u.abs.min`.
    pub const ABS_MIN: usize = U;
    /// `u.abs.max`.
    pub const ABS_MAX: usize = U + 4;
    /// `u.abs.fuzz`.
    pub const ABS_FUZZ: usize = U + 8;
    /// `u.abs.flat`.
    pub const ABS_FLAT: usize = U + 12;
    /// `u.abs.res`.
    pub const ABS_RES: usize = U + 16;
    /// `u.ids.bustype`.
    pub const IDS_BUSTYPE: usize = U;
    /// `u.ids.vendor`.
    pub const IDS_VENDOR: usize = U + 2;
    /// `u.ids.product`.
    pub const IDS_PRODUCT: usize = U + 4;
    /// `u.ids.version`.
    pub const IDS_VERSION: usize = U + 6;
    /// Bytes.
    pub const LEN: usize = U + U_LEN;
}

/// Event types and code counts (`input-event-codes.h`).
pub mod ev {
    /// `EV_SYN`.
    pub const SYN: u16 = 0x00;
    /// `EV_KEY`.
    pub const KEY: u16 = 0x01;
    /// `EV_REL`.
    pub const REL: u16 = 0x02;
    /// `EV_ABS`.
    pub const ABS: u16 = 0x03;
    /// `EV_MSC`.
    pub const MSC: u16 = 0x04;
    /// `EV_SW`.
    pub const SW: u16 = 0x05;
    /// `EV_LED`.
    pub const LED: u16 = 0x11;
    /// `EV_SND`.
    pub const SND: u16 = 0x12;
    /// `EV_REP`.
    pub const REP: u16 = 0x14;
    /// `EV_FF`.
    pub const FF: u16 = 0x15;
    /// `EV_PWR`.
    pub const PWR: u16 = 0x16;
    /// `EV_FF_STATUS`.
    pub const FF_STATUS: u16 = 0x17;
    /// `EV_MAX`.
    pub const MAX: u16 = 0x1f;
    /// `EV_CNT`.
    pub const CNT: usize = MAX as usize + 1;
    /// `SYN_REPORT`.
    pub const SYN_REPORT: u16 = 0;
    /// `KEY_CNT` (`KEY_MAX` = 0x2ff).
    pub const KEY_CNT: usize = 0x300;
    /// `REL_CNT`.
    pub const REL_CNT: usize = 0x10;
    /// `ABS_CNT`.
    pub const ABS_CNT: usize = 0x40;
    /// `MSC_CNT`.
    pub const MSC_CNT: usize = 0x08;
    /// `SW_CNT`.
    pub const SW_CNT: usize = 0x12;
    /// `LED_CNT`.
    pub const LED_CNT: usize = 0x10;
    /// `SND_CNT`.
    pub const SND_CNT: usize = 0x08;
    /// `INPUT_PROP_CNT`.
    pub const PROP_CNT: usize = 0x20;
    /// `ABS_MT_SLOT`.
    pub const ABS_MT_SLOT: u16 = 0x2f;
    /// `BUS_VIRTUAL` (`input.h`): what a device without ids gets.
    pub const BUS_VIRTUAL: u16 = 0x06;
    /// `KEY_ESC`.
    pub const KEY_ESC: u16 = 1;
    /// `KEY_ENTER`.
    pub const KEY_ENTER: u16 = 28;
    /// `KEY_A`.
    pub const KEY_A: u16 = 30;
    /// `KEY_CAPSLOCK`.
    pub const KEY_CAPSLOCK: u16 = 58;
    /// `BTN_LEFT`.
    pub const BTN_LEFT: u16 = 0x110;
    /// `REL_X`.
    pub const REL_X: u16 = 0;
    /// `REL_Y`.
    pub const REL_Y: u16 = 1;
    /// `ABS_X`.
    pub const ABS_X: u16 = 0;
    /// `ABS_Y`.
    pub const ABS_Y: u16 = 1;
    /// `LED_NUML`.
    pub const LED_NUML: u16 = 0;
    /// `LED_CAPSL`.
    pub const LED_CAPSL: u16 = 1;
}

/// `sizeof(struct virtio_input_event)`.
pub const EVENT_LEN: usize = 8;
/// `sizeof(struct virtio_input_absinfo)`.
pub const ABSINFO_LEN: usize = 20;
/// `sizeof(struct virtio_input_devids)`.
pub const DEVIDS_LEN: usize = 8;

/// `struct virtio_input_event`: what the event queue carries in and the
/// status queue carries out.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Default)]
pub struct Event {
    /// `EV_*`.
    pub type_: u16,
    /// The code within the type (`KEY_*`, `REL_*`, ...).
    pub code: u16,
    /// The value (as `i32` in Linux; raw here).
    pub value: u32,
}

impl Event {
    /// An event.
    #[must_use]
    pub const fn new(type_: u16, code: u16, value: u32) -> Self {
        Self { type_, code, value }
    }
    /// `EV_SYN`/`SYN_REPORT`: end of a report.
    #[must_use]
    pub const fn syn_report() -> Self {
        Self::new(ev::SYN, ev::SYN_REPORT, 0)
    }
    /// Encode little-endian.
    #[inline(always)]
    #[must_use]
    pub fn encode(&self) -> [u8; EVENT_LEN] {
        let mut b = [0u8; EVENT_LEN];
        b[0..2].copy_from_slice(&self.type_.to_le_bytes());
        b[2..4].copy_from_slice(&self.code.to_le_bytes());
        b[4..8].copy_from_slice(&self.value.to_le_bytes());
        b
    }
    /// Decode from 8 bytes.
    #[inline(always)]
    #[must_use]
    pub fn decode<B: ByteSource + ?Sized>(b: &B) -> Self {
        Self {
            type_: b.u16_at(0),
            code: b.u16_at(2),
            value: b.u32_at(4),
        }
    }
    /// The value as Linux's `s32`.
    #[inline]
    #[must_use]
    pub const fn value_i32(&self) -> i32 {
        self.value.cast_signed()
    }
}

/// `struct virtio_input_absinfo`.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Default)]
pub struct AbsInfo {
    /// Minimum value.
    pub min: u32,
    /// Maximum value.
    pub max: u32,
    /// Fuzz.
    pub fuzz: u32,
    /// Flat.
    pub flat: u32,
    /// Resolution (units per mm or per radian).
    pub res: u32,
}

impl AbsInfo {
    /// Encode little-endian.
    #[must_use]
    pub fn encode(&self) -> [u8; ABSINFO_LEN] {
        let mut b = [0u8; ABSINFO_LEN];
        b[0..4].copy_from_slice(&self.min.to_le_bytes());
        b[4..8].copy_from_slice(&self.max.to_le_bytes());
        b[8..12].copy_from_slice(&self.fuzz.to_le_bytes());
        b[12..16].copy_from_slice(&self.flat.to_le_bytes());
        b[16..20].copy_from_slice(&self.res.to_le_bytes());
        b
    }
    /// Decode from 20 bytes.
    #[must_use]
    pub fn decode<B: ByteSource + ?Sized>(b: &B) -> Self {
        Self {
            min: b.u32_at(0),
            max: b.u32_at(4),
            fuzz: b.u32_at(8),
            flat: b.u32_at(12),
            res: b.u32_at(16),
        }
    }
}

/// `struct virtio_input_devids`.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Default)]
pub struct DevIds {
    /// `BUS_*`.
    pub bustype: u16,
    /// Vendor.
    pub vendor: u16,
    /// Product.
    pub product: u16,
    /// Version.
    pub version: u16,
}

impl DevIds {
    /// Encode little-endian.
    #[must_use]
    pub fn encode(&self) -> [u8; DEVIDS_LEN] {
        let mut b = [0u8; DEVIDS_LEN];
        b[0..2].copy_from_slice(&self.bustype.to_le_bytes());
        b[2..4].copy_from_slice(&self.vendor.to_le_bytes());
        b[4..6].copy_from_slice(&self.product.to_le_bytes());
        b[6..8].copy_from_slice(&self.version.to_le_bytes());
        b
    }
    /// Decode from 8 bytes.
    #[must_use]
    pub fn decode<B: ByteSource + ?Sized>(b: &B) -> Self {
        Self {
            bustype: b.u16_at(0),
            vendor: b.u16_at(2),
            product: b.u16_at(4),
            version: b.u16_at(6),
        }
    }
}

/// `virtinput_cfg_bits()`: "Bitmap in virtio config space is a simple
/// stream of bytes, with the first byte carrying bits 0-7, second bits
/// 8-15 and so on." Is `bit` set in `bits`? Bits beyond the slice are
/// clear.
#[inline]
#[must_use]
pub fn bit_set(bits: &[u8], bit: usize) -> bool {
    bits.get(bit / 8).is_some_and(|b| b & (1 << (bit % 8)) != 0)
}

/// Set `bit` in `bits` (for a device, or a test); ignored beyond the slice.
#[inline]
pub fn set_bit(bits: &mut [u8], bit: usize) {
    if let Some(b) = bits.get_mut(bit / 8) {
        *b |= 1 << (bit % 8);
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use proptest::prelude::*;

    #[test]
    fn layouts_match_the_header() {
        assert_eq!(config::SIZE, 2);
        assert_eq!(config::U, 8);
        assert_eq!(config::ABS_RES, 24);
        assert_eq!(config::IDS_VERSION, 14);
        assert_eq!(config::LEN, 136);
        let e = Event::new(ev::KEY, ev::KEY_A, 1);
        assert_eq!(e.encode(), [1, 0, 30, 0, 1, 0, 0, 0]);
        assert_eq!(
            Event::new(ev::REL, ev::REL_X, (-3i32).cast_unsigned()).value_i32(),
            -3
        );
        assert_eq!(Event::syn_report(), Event::new(0, 0, 0));
        let mut bits = [0u8; 4];
        set_bit(&mut bits, 9);
        set_bit(&mut bits, 40);
        assert_eq!(bits, [0, 2, 0, 0]);
        assert!(bit_set(&bits, 9) && !bit_set(&bits, 8) && !bit_set(&bits, 40));
        assert_eq!(ev::KEY_CNT / 8, 96);
    }

    proptest! {
        #![proptest_config(ProptestConfig { cases: if cfg!(miri) { 8 } else { 256 }, failure_persistence: None, ..ProptestConfig::default() })]

        #[test]
        fn codecs_roundtrip(t: u16, c: u16, v: u32, a: [u32; 5], ids: [u16; 4], bytes in prop::collection::vec(any::<u8>(), 0..32), bit in 0usize..300) {
            let e = Event::new(t, c, v);
            prop_assert_eq!(Event::decode(&e.encode()), e);
            let ab = AbsInfo { min: a[0], max: a[1], fuzz: a[2], flat: a[3], res: a[4] };
            prop_assert_eq!(AbsInfo::decode(&ab.encode()), ab);
            let d = DevIds { bustype: ids[0], vendor: ids[1], product: ids[2], version: ids[3] };
            prop_assert_eq!(DevIds::decode(&d.encode()), d);
            let want = bytes.get(bit / 8).is_some_and(|b| (b >> (bit % 8)) & 1 == 1);
            prop_assert_eq!(bit_set(&bytes, bit), want);
            let mut copy = bytes.clone();
            set_bit(&mut copy, bit);
            prop_assert_eq!(bit_set(&copy, bit), bit / 8 < bytes.len());
        }
    }
}
