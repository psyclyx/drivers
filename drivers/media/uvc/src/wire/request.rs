//! Video class requests (UVC 1.5 4.1, 4.2, 4.3): the SETUP packets the
//! driver sends (`__uvc_query_ctrl`: recipient interface, `wValue = CS <<
//! 8`, `wIndex = unit << 8 | interface`), the control selectors, the
//! capabilities `GET_INFO` returns, the request error codes, and a
//! decoder for any video class request (what a device model or a bus
//! analyser needs).

use usb::wire::ch9::{DIR_IN, RECIP_INTERFACE, SetupPacket, TYPE_CLASS};

/// `UVC_SET_CUR`.
pub const SET_CUR: u8 = 0x01;
/// `UVC_GET_CUR`.
pub const GET_CUR: u8 = 0x81;
/// `UVC_GET_MIN`.
pub const GET_MIN: u8 = 0x82;
/// `UVC_GET_MAX`.
pub const GET_MAX: u8 = 0x83;
/// `UVC_GET_RES`.
pub const GET_RES: u8 = 0x84;
/// `UVC_GET_LEN`.
pub const GET_LEN: u8 = 0x85;
/// `UVC_GET_INFO`.
pub const GET_INFO: u8 = 0x86;
/// `UVC_GET_DEF`.
pub const GET_DEF: u8 = 0x87;

/// A class request (`query` in Linux).
#[derive(Debug, Clone, Copy, PartialEq, Eq, Hash)]
pub enum Query {
    /// `SET_CUR`.
    SetCur,
    /// `GET_CUR`.
    GetCur,
    /// `GET_MIN`.
    GetMin,
    /// `GET_MAX`.
    GetMax,
    /// `GET_RES`.
    GetRes,
    /// `GET_LEN`.
    GetLen,
    /// `GET_INFO`.
    GetInfo,
    /// `GET_DEF`.
    GetDef,
}

impl Query {
    /// Every request, in code order.
    pub const ALL: [Self; 8] = [
        Self::SetCur,
        Self::GetCur,
        Self::GetMin,
        Self::GetMax,
        Self::GetRes,
        Self::GetLen,
        Self::GetInfo,
        Self::GetDef,
    ];

    /// `bRequest`.
    #[must_use]
    pub const fn code(self) -> u8 {
        match self {
            Self::SetCur => SET_CUR,
            Self::GetCur => GET_CUR,
            Self::GetMin => GET_MIN,
            Self::GetMax => GET_MAX,
            Self::GetRes => GET_RES,
            Self::GetLen => GET_LEN,
            Self::GetInfo => GET_INFO,
            Self::GetDef => GET_DEF,
        }
    }
    /// From `bRequest`.
    #[must_use]
    pub const fn from_code(c: u8) -> Option<Self> {
        Some(match c {
            SET_CUR => Self::SetCur,
            GET_CUR => Self::GetCur,
            GET_MIN => Self::GetMin,
            GET_MAX => Self::GetMax,
            GET_RES => Self::GetRes,
            GET_LEN => Self::GetLen,
            GET_INFO => Self::GetInfo,
            GET_DEF => Self::GetDef,
            _ => return None,
        })
    }
    /// A device-to-host request (`query & 0x80`).
    #[must_use]
    pub const fn is_get(self) -> bool {
        self.code() & 0x80 != 0
    }
    /// `uvc_query_name`.
    #[must_use]
    pub const fn name(self) -> &'static str {
        match self {
            Self::SetCur => "SET_CUR",
            Self::GetCur => "GET_CUR",
            Self::GetMin => "GET_MIN",
            Self::GetMax => "GET_MAX",
            Self::GetRes => "GET_RES",
            Self::GetLen => "GET_LEN",
            Self::GetInfo => "GET_INFO",
            Self::GetDef => "GET_DEF",
        }
    }
}

/// `__uvc_query_ctrl`'s SETUP: class request `query` for control `cs` of
/// `unit` (0 for the interface itself) on `interface`, `len` data bytes.
#[must_use]
pub const fn setup(query: Query, unit: u8, interface: u8, cs: u8, len: u16) -> SetupPacket {
    let dir = if query.is_get() { DIR_IN } else { 0 };
    SetupPacket {
        request_type: TYPE_CLASS | RECIP_INTERFACE | dir,
        request: query.code(),
        value: (cs as u16) << 8,
        index: (unit as u16) << 8 | interface as u16,
        length: len,
    }
}

/// A decoded video class request.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Hash)]
pub struct ClassRequest {
    /// The request.
    pub query: Query,
    /// Entity id (`wIndex` high byte; 0 addresses the interface).
    pub unit: u8,
    /// Interface (`wIndex` low byte).
    pub interface: u8,
    /// Control selector (`wValue` high byte).
    pub selector: u8,
    /// `wLength`.
    pub length: u16,
}

impl ClassRequest {
    /// Decode a SETUP as a video class request to an interface: `None`
    /// for anything else, or a direction that contradicts the request.
    #[must_use]
    pub const fn decode(s: SetupPacket) -> Option<Self> {
        if s.request_type & 0x7f != TYPE_CLASS | RECIP_INTERFACE {
            return None;
        }
        let Some(query) = Query::from_code(s.request) else {
            return None;
        };
        if query.is_get() != s.is_in() {
            return None;
        }
        Some(Self {
            query,
            unit: (s.index >> 8) as u8,
            interface: s.index as u8,
            selector: (s.value >> 8) as u8,
            length: s.length,
        })
    }
}

/// VideoControl interface control selectors (A.9.1).
pub mod vc {
    /// `UVC_VC_VIDEO_POWER_MODE_CONTROL`.
    pub const VIDEO_POWER_MODE: u8 = 0x01;
    /// `UVC_VC_REQUEST_ERROR_CODE_CONTROL`.
    pub const REQUEST_ERROR_CODE: u8 = 0x02;
}

/// Selector unit control selectors (A.9.3).
pub mod su {
    /// `UVC_SU_INPUT_SELECT_CONTROL`.
    pub const INPUT_SELECT: u8 = 0x01;
}

/// Camera terminal control selectors (A.9.4).
pub mod ct {
    /// `UVC_CT_SCANNING_MODE_CONTROL`.
    pub const SCANNING_MODE: u8 = 0x01;
    /// `UVC_CT_AE_MODE_CONTROL`.
    pub const AE_MODE: u8 = 0x02;
    /// `UVC_CT_AE_PRIORITY_CONTROL`.
    pub const AE_PRIORITY: u8 = 0x03;
    /// `UVC_CT_EXPOSURE_TIME_ABSOLUTE_CONTROL`.
    pub const EXPOSURE_TIME_ABSOLUTE: u8 = 0x04;
    /// `UVC_CT_EXPOSURE_TIME_RELATIVE_CONTROL`.
    pub const EXPOSURE_TIME_RELATIVE: u8 = 0x05;
    /// `UVC_CT_FOCUS_ABSOLUTE_CONTROL`.
    pub const FOCUS_ABSOLUTE: u8 = 0x06;
    /// `UVC_CT_FOCUS_RELATIVE_CONTROL`.
    pub const FOCUS_RELATIVE: u8 = 0x07;
    /// `UVC_CT_FOCUS_AUTO_CONTROL`.
    pub const FOCUS_AUTO: u8 = 0x08;
    /// `UVC_CT_IRIS_ABSOLUTE_CONTROL`.
    pub const IRIS_ABSOLUTE: u8 = 0x09;
    /// `UVC_CT_IRIS_RELATIVE_CONTROL`.
    pub const IRIS_RELATIVE: u8 = 0x0a;
    /// `UVC_CT_ZOOM_ABSOLUTE_CONTROL`.
    pub const ZOOM_ABSOLUTE: u8 = 0x0b;
    /// `UVC_CT_ZOOM_RELATIVE_CONTROL`.
    pub const ZOOM_RELATIVE: u8 = 0x0c;
    /// `UVC_CT_PANTILT_ABSOLUTE_CONTROL`.
    pub const PANTILT_ABSOLUTE: u8 = 0x0d;
    /// `UVC_CT_PANTILT_RELATIVE_CONTROL`.
    pub const PANTILT_RELATIVE: u8 = 0x0e;
    /// `UVC_CT_ROLL_ABSOLUTE_CONTROL`.
    pub const ROLL_ABSOLUTE: u8 = 0x0f;
    /// `UVC_CT_ROLL_RELATIVE_CONTROL`.
    pub const ROLL_RELATIVE: u8 = 0x10;
    /// `UVC_CT_PRIVACY_CONTROL`.
    pub const PRIVACY: u8 = 0x11;
    /// `UVC_CT_REGION_OF_INTEREST_CONTROL`.
    pub const REGION_OF_INTEREST: u8 = 0x14;
}

/// Processing unit control selectors (A.9.5).
pub mod pu {
    /// `UVC_PU_BACKLIGHT_COMPENSATION_CONTROL`.
    pub const BACKLIGHT_COMPENSATION: u8 = 0x01;
    /// `UVC_PU_BRIGHTNESS_CONTROL`.
    pub const BRIGHTNESS: u8 = 0x02;
    /// `UVC_PU_CONTRAST_CONTROL`.
    pub const CONTRAST: u8 = 0x03;
    /// `UVC_PU_GAIN_CONTROL`.
    pub const GAIN: u8 = 0x04;
    /// `UVC_PU_POWER_LINE_FREQUENCY_CONTROL`.
    pub const POWER_LINE_FREQUENCY: u8 = 0x05;
    /// `UVC_PU_HUE_CONTROL`.
    pub const HUE: u8 = 0x06;
    /// `UVC_PU_SATURATION_CONTROL`.
    pub const SATURATION: u8 = 0x07;
    /// `UVC_PU_SHARPNESS_CONTROL`.
    pub const SHARPNESS: u8 = 0x08;
    /// `UVC_PU_GAMMA_CONTROL`.
    pub const GAMMA: u8 = 0x09;
    /// `UVC_PU_WHITE_BALANCE_TEMPERATURE_CONTROL`.
    pub const WHITE_BALANCE_TEMPERATURE: u8 = 0x0a;
    /// `UVC_PU_WHITE_BALANCE_TEMPERATURE_AUTO_CONTROL`.
    pub const WHITE_BALANCE_TEMPERATURE_AUTO: u8 = 0x0b;
    /// `UVC_PU_WHITE_BALANCE_COMPONENT_CONTROL`.
    pub const WHITE_BALANCE_COMPONENT: u8 = 0x0c;
    /// `UVC_PU_WHITE_BALANCE_COMPONENT_AUTO_CONTROL`.
    pub const WHITE_BALANCE_COMPONENT_AUTO: u8 = 0x0d;
    /// `UVC_PU_DIGITAL_MULTIPLIER_CONTROL`.
    pub const DIGITAL_MULTIPLIER: u8 = 0x0e;
    /// `UVC_PU_DIGITAL_MULTIPLIER_LIMIT_CONTROL`.
    pub const DIGITAL_MULTIPLIER_LIMIT: u8 = 0x0f;
    /// `UVC_PU_HUE_AUTO_CONTROL`.
    pub const HUE_AUTO: u8 = 0x10;
    /// `UVC_PU_ANALOG_VIDEO_STANDARD_CONTROL`.
    pub const ANALOG_VIDEO_STANDARD: u8 = 0x11;
    /// `UVC_PU_ANALOG_LOCK_STATUS_CONTROL`.
    pub const ANALOG_LOCK_STATUS: u8 = 0x12;
}

/// VideoStreaming interface control selectors (A.9.7).
pub mod vs {
    /// `UVC_VS_PROBE_CONTROL`.
    pub const PROBE: u8 = 0x01;
    /// `UVC_VS_COMMIT_CONTROL`.
    pub const COMMIT: u8 = 0x02;
    /// `UVC_VS_STILL_PROBE_CONTROL`.
    pub const STILL_PROBE: u8 = 0x03;
    /// `UVC_VS_STILL_COMMIT_CONTROL`.
    pub const STILL_COMMIT: u8 = 0x04;
    /// `UVC_VS_STILL_IMAGE_TRIGGER_CONTROL`.
    pub const STILL_IMAGE_TRIGGER: u8 = 0x05;
    /// `UVC_VS_STREAM_ERROR_CODE_CONTROL`.
    pub const STREAM_ERROR_CODE: u8 = 0x06;
    /// `UVC_VS_GENERATE_KEY_FRAME_CONTROL`.
    pub const GENERATE_KEY_FRAME: u8 = 0x07;
    /// `UVC_VS_UPDATE_FRAME_SEGMENT_CONTROL`.
    pub const UPDATE_FRAME_SEGMENT: u8 = 0x08;
    /// `UVC_VS_SYNC_DELAY_CONTROL`.
    pub const SYNC_DELAY: u8 = 0x09;
}

/// `GET_INFO` capability bits (4.1.2, `UVC_CONTROL_CAP_*`).
pub mod cap {
    /// `UVC_CONTROL_CAP_GET`.
    pub const GET: u8 = 1 << 0;
    /// `UVC_CONTROL_CAP_SET`.
    pub const SET: u8 = 1 << 1;
    /// `UVC_CONTROL_CAP_DISABLED`.
    pub const DISABLED: u8 = 1 << 2;
    /// `UVC_CONTROL_CAP_AUTOUPDATE`.
    pub const AUTOUPDATE: u8 = 1 << 3;
    /// `UVC_CONTROL_CAP_ASYNCHRONOUS`.
    pub const ASYNCHRONOUS: u8 = 1 << 4;
}

/// `bRequestErrorCode` (4.2.1.2), what `uvc_query_ctrl` reads after a
/// stall, with the errno Linux maps each to.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Hash)]
pub enum RequestError {
    /// 0: "No error" (after a stall; Linux `-EPIPE`).
    None,
    /// 1: Not ready (`-EBUSY`).
    NotReady,
    /// 2: Wrong state (`-EACCES`).
    WrongState,
    /// 3: Power (`-EREMOTE`).
    Power,
    /// 4: Out of range (`-ERANGE`).
    OutOfRange,
    /// 5: Invalid unit (`-EIO`).
    InvalidUnit,
    /// 6: Invalid control (`-EIO`).
    InvalidControl,
    /// 7: Invalid request (`-EIO`).
    InvalidRequest,
    /// 8: Invalid value within range (`-EINVAL`).
    InvalidValue,
    /// Reserved or unknown (`-EPIPE`).
    Unknown(u8),
}

impl RequestError {
    /// From the error code byte.
    #[must_use]
    pub const fn from_code(c: u8) -> Self {
        match c {
            0 => Self::None,
            1 => Self::NotReady,
            2 => Self::WrongState,
            3 => Self::Power,
            4 => Self::OutOfRange,
            5 => Self::InvalidUnit,
            6 => Self::InvalidControl,
            7 => Self::InvalidRequest,
            8 => Self::InvalidValue,
            c => Self::Unknown(c),
        }
    }
    /// The code byte.
    #[must_use]
    pub const fn code(self) -> u8 {
        match self {
            Self::None => 0,
            Self::NotReady => 1,
            Self::WrongState => 2,
            Self::Power => 3,
            Self::OutOfRange => 4,
            Self::InvalidUnit => 5,
            Self::InvalidControl => 6,
            Self::InvalidRequest => 7,
            Self::InvalidValue => 8,
            Self::Unknown(c) => c,
        }
    }
}

impl core::fmt::Display for RequestError {
    fn fmt(&self, f: &mut core::fmt::Formatter<'_>) -> core::fmt::Result {
        match self {
            Self::None => f.write_str("stall without an error code"),
            Self::NotReady => f.write_str("not ready"),
            Self::WrongState => f.write_str("wrong state"),
            Self::Power => f.write_str("power"),
            Self::OutOfRange => f.write_str("out of range"),
            Self::InvalidUnit => f.write_str("invalid unit"),
            Self::InvalidControl => f.write_str("invalid control"),
            Self::InvalidRequest => f.write_str("invalid request"),
            Self::InvalidValue => f.write_str("invalid value within range"),
            Self::Unknown(c) => write!(f, "error code {c}"),
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use proptest::prelude::*;

    #[test]
    fn probe_setup() {
        // GET_CUR(VS_PROBE_CONTROL) on interface 1, 34 bytes.
        let s = setup(Query::GetCur, 0, 1, vs::PROBE, 34);
        assert_eq!(s.to_bytes(), [0xa1, 0x81, 0, 1, 1, 0, 34, 0]);
        let s = setup(Query::SetCur, 2, 0, pu::BRIGHTNESS, 2);
        assert_eq!(s.to_bytes(), [0x21, 0x01, 0, 2, 0, 2, 2, 0]);
    }

    proptest! {
        /// Every request built decodes to itself; error codes round-trip.
        #[test]
        fn roundtrip(q in 0usize..8, unit: u8, intf: u8, cs: u8, len: u16, code: u8) {
            let query = Query::ALL[q];
            let r = ClassRequest::decode(setup(query, unit, intf, cs, len)).unwrap();
            prop_assert_eq!(r, ClassRequest { query, unit, interface: intf, selector: cs, length: len });
            prop_assert_eq!(RequestError::from_code(code).code(), code);
        }
    }
}
