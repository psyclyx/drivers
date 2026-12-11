//! Request and response framing, completion codes, netfn and command
//! numbers (`include/uapi/linux/ipmi_msgdefs.h`).

use core::fmt;

/// `IPMI_MAX_MSG_LENGTH`: the longest message either state machine carries
/// ("the BT interface on high-end HP systems supports up to 255 bytes ...
/// use the full 256, plus NetFn/LUN, Cmd, cCode, plus some overhead").
pub const IPMI_MAX_MSG_LENGTH: usize = 272;

/// Network function codes (`IPMI_NETFN_*`). Requests are even, the matching
/// response is the request plus one.
pub mod netfn {
    /// `IPMI_NETFN_SENSOR_EVENT_REQUEST`.
    pub const SENSOR_EVENT_REQUEST: u8 = 0x04;
    /// `IPMI_NETFN_SENSOR_EVENT_RESPONSE`.
    pub const SENSOR_EVENT_RESPONSE: u8 = 0x05;
    /// `IPMI_NETFN_APP_REQUEST`.
    pub const APP_REQUEST: u8 = 0x06;
    /// `IPMI_NETFN_APP_RESPONSE`.
    pub const APP_RESPONSE: u8 = 0x07;
    /// `IPMI_NETFN_FIRMWARE_REQUEST`.
    pub const FIRMWARE_REQUEST: u8 = 0x08;
    /// `IPMI_NETFN_FIRMWARE_RESPONSE`.
    pub const FIRMWARE_RESPONSE: u8 = 0x09;
    /// `IPMI_NETFN_STORAGE_REQUEST`.
    pub const STORAGE_REQUEST: u8 = 0x0a;
    /// `IPMI_NETFN_STORAGE_RESPONSE`.
    pub const STORAGE_RESPONSE: u8 = 0x0b;
}

/// Command numbers (`IPMI_*_CMD`), under the netfn they belong to.
pub mod cmd {
    /// `IPMI_GET_DEVICE_ID_CMD` (App).
    pub const GET_DEVICE_ID: u8 = 0x01;
    /// `IPMI_COLD_RESET_CMD` (App).
    pub const COLD_RESET: u8 = 0x02;
    /// `IPMI_WARM_RESET_CMD` (App).
    pub const WARM_RESET: u8 = 0x03;
    /// Get Self Test Results (App, IPMI 2.0 §20.4).
    pub const GET_SELF_TEST_RESULTS: u8 = 0x04;
    /// `IPMI_GET_DEVICE_GUID_CMD` (App).
    pub const GET_DEVICE_GUID: u8 = 0x08;
    /// Reset Watchdog Timer (App, §27.5).
    pub const RESET_WATCHDOG: u8 = 0x22;
    /// Set Watchdog Timer (App, §27.6).
    pub const SET_WATCHDOG: u8 = 0x24;
    /// Get Watchdog Timer (App, §27.7).
    pub const GET_WATCHDOG: u8 = 0x25;
    /// `IPMI_SET_BMC_GLOBAL_ENABLES_CMD` (App).
    pub const SET_BMC_GLOBAL_ENABLES: u8 = 0x2e;
    /// `IPMI_GET_BMC_GLOBAL_ENABLES_CMD` (App).
    pub const GET_BMC_GLOBAL_ENABLES: u8 = 0x2f;
    /// `IPMI_CLEAR_MSG_FLAGS_CMD` (App).
    pub const CLEAR_MSG_FLAGS: u8 = 0x30;
    /// `IPMI_GET_MSG_FLAGS_CMD` (App).
    pub const GET_MSG_FLAGS: u8 = 0x31;
    /// `IPMI_GET_MSG_CMD` (App).
    pub const GET_MSG: u8 = 0x33;
    /// `IPMI_SEND_MSG_CMD` (App).
    pub const SEND_MSG: u8 = 0x34;
    /// `IPMI_READ_EVENT_MSG_BUFFER_CMD` (App).
    pub const READ_EVENT_MSG_BUFFER: u8 = 0x35;
    /// Get BT Interface Capabilities (App, §22.10; `GetBT_CAP` in `bt_detect`).
    pub const GET_BT_INTERFACE_CAPABILITIES: u8 = 0x36;
    /// `IPMI_GET_CHANNEL_INFO_CMD` (App).
    pub const GET_CHANNEL_INFO: u8 = 0x42;
    /// `IPMI_GET_EVENT_RECEIVER_CMD` (Sensor/Event).
    pub const GET_EVENT_RECEIVER: u8 = 0x01;
    /// `IPMI_ADD_SEL_ENTRY_CMD` (Storage).
    pub const ADD_SEL_ENTRY: u8 = 0x44;
}

/// Bits of the BMC Global Enables byte (`IPMI_BMC_*`).
pub mod global_enables {
    /// `IPMI_BMC_RCV_MSG_INTR`.
    pub const RCV_MSG_INTR: u8 = 0x01;
    /// `IPMI_BMC_EVT_MSG_INTR`.
    pub const EVT_MSG_INTR: u8 = 0x02;
    /// `IPMI_BMC_EVT_MSG_BUFF`.
    pub const EVT_MSG_BUFF: u8 = 0x04;
    /// `IPMI_BMC_SYS_LOG`.
    pub const SYS_LOG: u8 = 0x08;
}

/// `IPMI_BMC_SLAVE_ADDR`: the BMC's default IPMB address.
pub const BMC_SLAVE_ADDR: u8 = 0x20;

/// A completion code (IPMI 2.0 table 5-2; `IPMI_*_ERR` in `ipmi_msgdefs.h`).
#[derive(Debug, Clone, Copy, PartialEq, Eq, Hash, Default)]
#[repr(transparent)]
pub struct CompletionCode(pub u8);

impl CompletionCode {
    /// `IPMI_CC_NO_ERROR`.
    pub const NO_ERROR: Self = Self(0x00);
    /// `IPMI_NODE_BUSY_ERR`.
    pub const NODE_BUSY: Self = Self(0xc0);
    /// `IPMI_INVALID_COMMAND_ERR`.
    pub const INVALID_COMMAND: Self = Self(0xc1);
    /// `IPMI_TIMEOUT_ERR` (`IPMI_TIMEOUT_COMPLETION_CODE`).
    pub const TIMEOUT: Self = Self(0xc3);
    /// `IPMI_ERR_MSG_TRUNCATED`.
    pub const MSG_TRUNCATED: Self = Self(0xc6);
    /// `IPMI_REQ_LEN_INVALID_ERR`.
    pub const REQ_LEN_INVALID: Self = Self(0xc7);
    /// `IPMI_REQ_LEN_EXCEEDED_ERR`.
    pub const REQ_LEN_EXCEEDED: Self = Self(0xc8);
    /// `IPMI_DEVICE_IN_FW_UPDATE_ERR`.
    pub const DEVICE_IN_FW_UPDATE: Self = Self(0xd1);
    /// `IPMI_DEVICE_IN_INIT_ERR`.
    pub const DEVICE_IN_INIT: Self = Self(0xd2);
    /// `IPMI_NOT_IN_MY_STATE_ERR` (IPMI 2.0).
    pub const NOT_IN_MY_STATE: Self = Self(0xd5);
    /// `IPMI_LOST_ARBITRATION_ERR`.
    pub const LOST_ARBITRATION: Self = Self(0x81);
    /// `IPMI_BUS_ERR`.
    pub const BUS_ERR: Self = Self(0x82);
    /// `IPMI_NAK_ON_WRITE_ERR`.
    pub const NAK_ON_WRITE: Self = Self(0x83);
    /// `IPMI_ERR_UNSPECIFIED`.
    pub const UNSPECIFIED: Self = Self(0xff);

    /// Did the command succeed?
    #[inline(always)]
    #[must_use]
    pub const fn is_ok(self) -> bool {
        self.0 == 0
    }

    /// The spec's name for the code, where this crate has one.
    #[must_use]
    pub const fn name(self) -> &'static str {
        match self.0 {
            0x00 => "success",
            0xc0 => "node busy",
            0xc1 => "invalid command",
            0xc3 => "timeout",
            0xc6 => "message truncated",
            0xc7 => "request length invalid",
            0xc8 => "request length exceeded",
            0xd1 => "device in firmware update",
            0xd2 => "device in initialisation",
            0xd5 => "not in my state",
            0x81 => "lost arbitration",
            0x82 => "bus error",
            0x83 => "NAK on write",
            0xff => "unspecified error",
            _ => "?",
        }
    }
}

impl fmt::Display for CompletionCode {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        write!(f, "{:#04x} ({})", self.0, self.name())
    }
}

/// The netfn/LUN byte: netfn in bits 7:2, LUN in bits 1:0.
#[inline(always)]
#[must_use]
pub const fn netfn_lun(netfn: u8, lun: u8) -> u8 {
    (netfn << 2) | (lun & 0x03)
}

/// Split a netfn/LUN byte.
#[inline(always)]
#[must_use]
pub const fn split_netfn_lun(byte: u8) -> (u8, u8) {
    (byte >> 2, byte & 0x03)
}

/// Why a message would not encode.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum EncodeError {
    /// The output buffer is shorter than the message.
    BufferTooSmall {
        /// Bytes required.
        need: usize,
        /// Bytes supplied.
        have: usize,
    },
    /// The message would exceed `IPMI_MAX_MSG_LENGTH`.
    TooLong {
        /// Its length.
        len: usize,
    },
    /// A netfn above 0x3f or a LUN above 3.
    FieldOutOfRange,
}

/// A request to the BMC: netfn, LUN, command and its data.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct Request<'a> {
    /// Network function (6 bits, even).
    pub netfn: u8,
    /// Logical unit (2 bits; 0 for the BMC).
    pub lun: u8,
    /// Command.
    pub cmd: u8,
    /// Request data.
    pub data: &'a [u8],
}

impl<'a> Request<'a> {
    /// A request with no data to LUN 0.
    #[must_use]
    pub const fn new(netfn: u8, cmd: u8) -> Self {
        Self {
            netfn,
            lun: 0,
            cmd,
            data: &[],
        }
    }

    /// With request data.
    #[must_use]
    pub const fn with_data(self, data: &'a [u8]) -> Self {
        Self { data, ..self }
    }

    /// Get Device ID (`try_get_dev_id`: `IPMI_NETFN_APP_REQUEST << 2`,
    /// `IPMI_GET_DEVICE_ID_CMD`).
    pub const GET_DEVICE_ID: Request<'static> =
        Request::new(netfn::APP_REQUEST, cmd::GET_DEVICE_ID);
    /// Get BT Interface Capabilities (`bt_detect`: `{ 0x18, 0x36 }`).
    pub const GET_BT_CAPABILITIES: Request<'static> =
        Request::new(netfn::APP_REQUEST, cmd::GET_BT_INTERFACE_CAPABILITIES);
    /// Get Self Test Results.
    pub const GET_SELF_TEST_RESULTS: Request<'static> =
        Request::new(netfn::APP_REQUEST, cmd::GET_SELF_TEST_RESULTS);
    /// Get BMC Global Enables (`get_global_enables`).
    pub const GET_BMC_GLOBAL_ENABLES: Request<'static> =
        Request::new(netfn::APP_REQUEST, cmd::GET_BMC_GLOBAL_ENABLES);
    /// Get Message Flags (`start_get_flags`).
    pub const GET_MSG_FLAGS: Request<'static> =
        Request::new(netfn::APP_REQUEST, cmd::GET_MSG_FLAGS);
    /// Get Watchdog Timer.
    pub const GET_WATCHDOG: Request<'static> = Request::new(netfn::APP_REQUEST, cmd::GET_WATCHDOG);

    /// Encoded length: two header bytes plus the data.
    #[inline(always)]
    #[must_use]
    pub const fn len(&self) -> usize {
        2 + self.data.len()
    }

    /// Never empty: the header is two bytes.
    #[inline(always)]
    #[must_use]
    pub const fn is_empty(&self) -> bool {
        false
    }

    /// Are the fields in range and the message within `IPMI_MAX_MSG_LENGTH`?
    #[must_use]
    pub const fn is_valid(&self) -> bool {
        self.netfn < 0x40 && self.lun < 4 && self.len() <= IPMI_MAX_MSG_LENGTH
    }

    /// Encode into `out`, returning the length.
    pub fn encode(&self, out: &mut [u8]) -> Result<usize, EncodeError> {
        if self.netfn >= 0x40 || self.lun >= 4 {
            return Err(EncodeError::FieldOutOfRange);
        }
        let need = self.len();
        if need > IPMI_MAX_MSG_LENGTH {
            return Err(EncodeError::TooLong { len: need });
        }
        if out.len() < need {
            return Err(EncodeError::BufferTooSmall {
                need,
                have: out.len(),
            });
        }
        out[0] = netfn_lun(self.netfn, self.lun);
        out[1] = self.cmd;
        out[2..need].copy_from_slice(self.data);
        Ok(need)
    }

    /// Decode a request from its bytes (two header bytes at least).
    #[must_use]
    pub fn decode(bytes: &'a [u8]) -> Option<Self> {
        if bytes.len() < 2 || bytes.len() > IPMI_MAX_MSG_LENGTH {
            return None;
        }
        let (netfn, lun) = split_netfn_lun(bytes[0]);
        Some(Self {
            netfn,
            lun,
            cmd: bytes[1],
            data: &bytes[2..],
        })
    }

    /// The netfn a response to this request carries.
    #[inline(always)]
    #[must_use]
    pub const fn response_netfn(&self) -> u8 {
        self.netfn | 1
    }
}

/// A response from the BMC: netfn, LUN, command, completion code and data.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct Response<'a> {
    /// Network function (the request's plus one).
    pub netfn: u8,
    /// Logical unit.
    pub lun: u8,
    /// The command answered.
    pub cmd: u8,
    /// Completion code.
    pub completion: CompletionCode,
    /// Response data after the completion code.
    pub data: &'a [u8],
}

impl<'a> Response<'a> {
    /// Decode a response from the bytes a state machine's `get_result`
    /// produced: at least netfn/LUN, command and completion code.
    #[must_use]
    pub fn decode(bytes: &'a [u8]) -> Option<Self> {
        if bytes.len() < 3 || bytes.len() > IPMI_MAX_MSG_LENGTH {
            return None;
        }
        let (netfn, lun) = split_netfn_lun(bytes[0]);
        Some(Self {
            netfn,
            lun,
            cmd: bytes[1],
            completion: CompletionCode(bytes[2]),
            data: &bytes[3..],
        })
    }

    /// Encoded length: three header bytes plus the data.
    #[inline(always)]
    #[must_use]
    pub const fn len(&self) -> usize {
        3 + self.data.len()
    }

    /// Never empty.
    #[inline(always)]
    #[must_use]
    pub const fn is_empty(&self) -> bool {
        false
    }

    /// Encode into `out` (what a BMC model does), returning the length.
    pub fn encode(&self, out: &mut [u8]) -> Result<usize, EncodeError> {
        if self.netfn >= 0x40 || self.lun >= 4 {
            return Err(EncodeError::FieldOutOfRange);
        }
        let need = self.len();
        if need > IPMI_MAX_MSG_LENGTH {
            return Err(EncodeError::TooLong { len: need });
        }
        if out.len() < need {
            return Err(EncodeError::BufferTooSmall {
                need,
                have: out.len(),
            });
        }
        out[0] = netfn_lun(self.netfn, self.lun);
        out[1] = self.cmd;
        out[2] = self.completion.0;
        out[3..need].copy_from_slice(self.data);
        Ok(need)
    }

    /// Does this response answer `req` (`ipmi_demangle_device_id`'s check:
    /// response netfn and command match)?
    #[inline]
    #[must_use]
    pub fn answers(&self, req: &Request<'_>) -> bool {
        self.netfn == req.response_netfn() && self.cmd == req.cmd
    }

    /// Did the command succeed?
    #[inline(always)]
    #[must_use]
    pub const fn is_ok(&self) -> bool {
        self.completion.is_ok()
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use proptest::prelude::*;

    #[test]
    fn get_device_id_is_linux_bytes() {
        let mut out = [0u8; 4];
        assert_eq!(Request::GET_DEVICE_ID.encode(&mut out), Ok(2));
        // try_get_dev_id: msg[0] = IPMI_NETFN_APP_REQUEST << 2; msg[1] = IPMI_GET_DEVICE_ID_CMD
        assert_eq!(&out[..2], &[0x18, 0x01]);
        assert_eq!(Request::GET_BT_CAPABILITIES.encode(&mut out), Ok(2));
        assert_eq!(&out[..2], &[0x18, 0x36]);
        assert_eq!(
            Request::new(0x40, 1).encode(&mut out),
            Err(EncodeError::FieldOutOfRange)
        );
        assert_eq!(
            Request::new(6, 1).with_data(&[1, 2, 3]).encode(&mut out),
            Err(EncodeError::BufferTooSmall { need: 5, have: 4 })
        );
        let big = [0u8; IPMI_MAX_MSG_LENGTH];
        let mut out = [0u8; IPMI_MAX_MSG_LENGTH + 4];
        assert_eq!(
            Request::new(6, 1).with_data(&big).encode(&mut out),
            Err(EncodeError::TooLong {
                len: IPMI_MAX_MSG_LENGTH + 2
            })
        );
        assert!(Request::decode(&[0x18]).is_none());
        let r = Request::decode(&[0x1a, 0x36, 9]).unwrap();
        assert_eq!((r.netfn, r.lun, r.cmd, r.data), (6, 2, 0x36, &[9][..]));
    }

    #[test]
    fn response_decode_and_match() {
        assert!(Response::decode(&[0x1c, 0x01]).is_none());
        let r = Response::decode(&[0x1c, 0x01, 0x00, 0x20, 0x01]).unwrap();
        assert_eq!(r.netfn, netfn::APP_RESPONSE);
        assert_eq!(r.cmd, cmd::GET_DEVICE_ID);
        assert!(r.is_ok());
        assert_eq!(r.data, &[0x20, 0x01]);
        assert!(r.answers(&Request::GET_DEVICE_ID));
        assert!(!r.answers(&Request::GET_BT_CAPABILITIES));
        let r = Response::decode(&[0x1c, 0x01, 0xc1]).unwrap();
        assert_eq!(r.completion, CompletionCode::INVALID_COMMAND);
        assert_eq!(std::format!("{}", r.completion), "0xc1 (invalid command)");
        assert_eq!(CompletionCode(0x42).name(), "?");
        assert_eq!(r.len(), 3);
        assert!(!r.is_empty() && !Request::GET_DEVICE_ID.is_empty());
    }

    proptest! {
        #[test]
        fn request_roundtrip(netfn in 0u8..0x40, lun in 0u8..4, cmd: u8, data in prop::collection::vec(any::<u8>(), 0..270)) {
            let req = Request { netfn, lun, cmd, data: &data };
            let mut out = [0u8; IPMI_MAX_MSG_LENGTH];
            let n = req.encode(&mut out).unwrap();
            prop_assert_eq!(n, 2 + data.len());
            prop_assert_eq!(Request::decode(&out[..n]).unwrap(), req);
            prop_assert_eq!(out[0] >> 2, netfn);
            prop_assert_eq!(out[0] & 3, lun);
        }

        #[test]
        fn response_roundtrip(netfn in 0u8..0x40, lun in 0u8..4, cmd: u8, cc: u8, data in prop::collection::vec(any::<u8>(), 0..269)) {
            let rsp = Response { netfn, lun, cmd, completion: CompletionCode(cc), data: &data };
            let mut out = [0u8; IPMI_MAX_MSG_LENGTH];
            let n = rsp.encode(&mut out).unwrap();
            prop_assert_eq!(Response::decode(&out[..n]).unwrap(), rsp);
            prop_assert_eq!(rsp.is_ok(), cc == 0);
        }

        #[test]
        fn any_bytes_decode_or_are_short(bytes in prop::collection::vec(any::<u8>(), 0..300)) {
            let r = Response::decode(&bytes);
            prop_assert_eq!(r.is_some(), bytes.len() >= 3 && bytes.len() <= IPMI_MAX_MSG_LENGTH);
            if let Some(r) = r {
                prop_assert_eq!(r.data.len() + 3, bytes.len());
                prop_assert_eq!(netfn_lun(r.netfn, r.lun), bytes[0]);
            }
        }
    }
}
