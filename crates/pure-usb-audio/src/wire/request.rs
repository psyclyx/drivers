//! Audio class requests (UAC1 5.2, UAC2 5.2): the SETUP packets the
//! driver sends and a decoder for them (what a device model or a bus
//! analyser needs).
//!
//! UAC1 addresses an endpoint control with recipient *endpoint*,
//! `wValue = CS << 8`, `wIndex = endpoint`; UAC2 addresses an entity
//! control with recipient *interface*, `wValue = CS << 8 | CN`,
//! `wIndex = entity << 8 | interface`. Requests are the same byte in both
//! releases where they overlap (`UAC_SET_CUR == UAC2_CS_CUR == 0x01`); the
//! direction bit tells a UAC2 CUR read from a write.

use pure_hw::ByteSource;
use pure_usb::wire::ch9::SetupPacket;

/// `UAC_SET_CUR` / `UAC2_CS_CUR` (host to device).
pub const SET_CUR: u8 = 0x01;
/// `UAC_GET_CUR` (UAC1, device to host).
pub const GET_CUR: u8 = 0x81;
/// `UAC_GET_MIN`.
pub const GET_MIN: u8 = 0x82;
/// `UAC_GET_MAX`.
pub const GET_MAX: u8 = 0x83;
/// `UAC_GET_RES`.
pub const GET_RES: u8 = 0x84;
/// `UAC2_CS_CUR`.
pub const CS_CUR: u8 = 0x01;
/// `UAC2_CS_RANGE`.
pub const CS_RANGE: u8 = 0x02;

/// `USB_TYPE_CLASS | USB_RECIP_INTERFACE | USB_DIR_OUT`.
pub const RT_IF_OUT: u8 = 0x21;
/// `USB_TYPE_CLASS | USB_RECIP_INTERFACE | USB_DIR_IN`.
pub const RT_IF_IN: u8 = 0xa1;
/// `USB_TYPE_CLASS | USB_RECIP_ENDPOINT | USB_DIR_OUT`.
pub const RT_EP_OUT: u8 = 0x22;
/// `USB_TYPE_CLASS | USB_RECIP_ENDPOINT | USB_DIR_IN`.
pub const RT_EP_IN: u8 = 0xa2;

/// UAC1 endpoint control selectors (`UAC_EP_CS_ATTR_SAMPLE_RATE`,
/// `UAC_EP_CS_ATTR_PITCH_CONTROL` used as selectors).
pub mod ep_cs {
    /// Sampling frequency control.
    pub const SAMPLING_FREQ: u8 = 0x01;
    /// Pitch control.
    pub const PITCH: u8 = 0x02;
}

/// `UAC2_AS_VAL_ALT_SETTINGS`.
pub const AS_VAL_ALT_SETTINGS: u8 = 0x02;
/// `UAC2_EP_CS_PITCH`.
pub const UAC2_EP_CS_PITCH: u8 = 0x01;

/// UAC1 SET_CUR(SAMPLING_FREQ) on endpoint `ep` with a 3-byte rate
/// (`set_sample_rate_v1`).
#[must_use]
pub const fn v1_set_rate(ep: u8) -> SetupPacket {
    SetupPacket::new(
        RT_EP_OUT,
        SET_CUR,
        (ep_cs::SAMPLING_FREQ as u16) << 8,
        ep as u16,
        3,
    )
}

/// UAC1 GET_CUR(SAMPLING_FREQ) on endpoint `ep` (3 bytes back).
#[must_use]
pub const fn v1_get_rate(ep: u8) -> SetupPacket {
    SetupPacket::new(
        RT_EP_IN,
        GET_CUR,
        (ep_cs::SAMPLING_FREQ as u16) << 8,
        ep as u16,
        3,
    )
}

/// UAC1 SET_CUR(PITCH) = 1 on endpoint `ep` (`init_pitch_v1`).
#[must_use]
pub const fn v1_set_pitch(ep: u8) -> SetupPacket {
    SetupPacket::new(RT_EP_OUT, SET_CUR, (ep_cs::PITCH as u16) << 8, ep as u16, 1)
}

/// UAC2 SET_CUR(PITCH) = 1 (`init_pitch_v2`). Linux sends `wIndex = 0`
/// here rather than the endpoint; kept for trace equivalence.
#[must_use]
pub const fn v2_set_pitch() -> SetupPacket {
    SetupPacket::new(RT_EP_OUT, CS_CUR, (UAC2_EP_CS_PITCH as u16) << 8, 0, 1)
}

const fn entity_index(entity: u8, interface: u8) -> u16 {
    (entity as u16) << 8 | interface as u16
}

/// UAC2 GET CUR of control `cs` on `entity` of AC interface `ctrl_if`,
/// `len` bytes back.
#[must_use]
pub const fn v2_get_cur(ctrl_if: u8, entity: u8, cs: u8, len: u16) -> SetupPacket {
    SetupPacket::new(
        RT_IF_IN,
        CS_CUR,
        (cs as u16) << 8,
        entity_index(entity, ctrl_if),
        len,
    )
}

/// UAC2 SET CUR of control `cs` on `entity`, `len` bytes of data.
#[must_use]
pub const fn v2_set_cur(ctrl_if: u8, entity: u8, cs: u8, len: u16) -> SetupPacket {
    SetupPacket::new(
        RT_IF_OUT,
        CS_CUR,
        (cs as u16) << 8,
        entity_index(entity, ctrl_if),
        len,
    )
}

/// UAC2 GET RANGE of control `cs` on `entity`, `len` bytes back.
#[must_use]
pub const fn v2_get_range(ctrl_if: u8, entity: u8, cs: u8, len: u16) -> SetupPacket {
    SetupPacket::new(
        RT_IF_IN,
        CS_RANGE,
        (cs as u16) << 8,
        entity_index(entity, ctrl_if),
        len,
    )
}

/// UAC2 GET CUR(VAL_ALT_SETTINGS) on AS interface `iface` (8 bytes back;
/// `check_valid_altsetting_v2v3`).
#[must_use]
pub const fn v2_val_alt_settings(iface: u8) -> SetupPacket {
    SetupPacket::new(
        RT_IF_IN,
        CS_CUR,
        (AS_VAL_ALT_SETTINGS as u16) << 8,
        iface as u16,
        8,
    )
}

/// Who a class request addresses.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Hash)]
pub enum Target {
    /// An entity (unit, terminal, clock) of an interface, or the interface
    /// itself when `entity` is 0.
    Entity {
        /// Interface number (low byte of wIndex).
        interface: u8,
        /// Entity id (high byte of wIndex).
        entity: u8,
    },
    /// An endpoint.
    Endpoint(u8),
}

/// A decoded audio class request.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Hash)]
pub struct ClassRequest {
    /// Device to host.
    pub is_in: bool,
    /// bRequest.
    pub request: u8,
    /// Control selector (high byte of wValue).
    pub control: u8,
    /// Channel number (low byte of wValue).
    pub channel: u8,
    /// What it addresses.
    pub target: Target,
    /// wLength.
    pub length: u16,
}

impl ClassRequest {
    /// Decode a class request to an interface or endpoint; `None` for
    /// standard, vendor, device- or other-recipient requests.
    #[must_use]
    pub const fn decode(s: SetupPacket) -> Option<Self> {
        if s.kind() != 0x20 {
            return None;
        }
        let target = match s.recipient() {
            1 => Target::Entity {
                interface: s.index as u8,
                entity: (s.index >> 8) as u8,
            },
            2 => Target::Endpoint(s.index as u8),
            _ => return None,
        };
        Some(Self {
            is_in: s.is_in(),
            request: s.request,
            control: (s.value >> 8) as u8,
            channel: s.value as u8,
            target,
            length: s.length,
        })
    }
}

/// A sample rate as UAC1's 3-byte little-endian field.
#[must_use]
pub const fn rate_bytes_v1(rate: u32) -> [u8; 3] {
    [rate as u8, (rate >> 8) as u8, (rate >> 16) as u8]
}

/// A 3-byte UAC1 rate back (`data[0] | data[1] << 8 | data[2] << 16`).
#[must_use]
pub fn rate_from_v1<B: ByteSource + ?Sized>(b: &B) -> u32 {
    if b.len() < 3 {
        return 0;
    }
    super::u24_at(b, 0)
}

#[cfg(test)]
mod tests {
    use super::*;
    use proptest::prelude::*;

    #[test]
    fn linux_encodings() {
        let s = v1_set_rate(0x01);
        assert_eq!(s.to_bytes(), [0x22, 0x01, 0x00, 0x01, 0x01, 0x00, 3, 0]);
        let s = v2_get_range(0, 10, 1, 2);
        assert_eq!(s.to_bytes(), [0xa1, 0x02, 0x00, 0x01, 0x00, 0x0a, 2, 0]);
        let d = ClassRequest::decode(s).unwrap();
        assert_eq!(
            d.target,
            Target::Entity {
                interface: 0,
                entity: 10
            }
        );
        assert_eq!(
            (d.is_in, d.request, d.control, d.length),
            (true, CS_RANGE, 1, 2)
        );
        let d = ClassRequest::decode(v1_get_rate(0x82)).unwrap();
        assert_eq!(d.target, Target::Endpoint(0x82));
        assert_eq!(rate_from_v1(&rate_bytes_v1(48000)[..]), 48000);
        assert!(ClassRequest::decode(SetupPacket::set_interface(1, 1)).is_none());
    }

    proptest! {
        /// Every builder decodes back to what it encoded.
        #[test]
        fn builders_decode(ctrl_if: u8, entity: u8, cs: u8, len: u16, ep: u8) {
            for (s, is_in, req) in [
                (v2_get_cur(ctrl_if, entity, cs, len), true, CS_CUR),
                (v2_set_cur(ctrl_if, entity, cs, len), false, CS_CUR),
                (v2_get_range(ctrl_if, entity, cs, len), true, CS_RANGE),
            ] {
                let d = ClassRequest::decode(s).unwrap();
                prop_assert_eq!(d.target, Target::Entity { interface: ctrl_if, entity });
                prop_assert_eq!((d.is_in, d.request, d.control, d.channel, d.length), (is_in, req, cs, 0, len));
                prop_assert_eq!(SetupPacket::from_bytes(&s.to_bytes()), s);
            }
            let d = ClassRequest::decode(v1_set_rate(ep)).unwrap();
            prop_assert_eq!(d.target, Target::Endpoint(ep));
            prop_assert!(!d.is_in);
        }

        /// The decoder is total.
        #[test]
        fn decode_total(b: [u8; 8]) {
            let s = SetupPacket::from_bytes(&b);
            if let Some(d) = ClassRequest::decode(s) {
                prop_assert_eq!(d.is_in, b[0] & 0x80 != 0);
                prop_assert_eq!(d.length, u16::from_le_bytes([b[6], b[7]]));
            }
        }

        /// UAC1 rates round-trip through three bytes.
        #[test]
        fn rate_v1_roundtrip(rate in 0u32..(1 << 24)) {
            prop_assert_eq!(rate_from_v1(&rate_bytes_v1(rate)[..]), rate);
        }
    }
}
