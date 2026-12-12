//! The error buffer's elements (`struct pqi_raid_error_info`,
//! `struct pqi_aio_error_info`) and what Linux makes of them
//! (`pqi_process_raid_io_error()`, `pqi_process_aio_io_error()`,
//! `pqi_process_raid_io_error_synchronous()`), as pure decisions.

use hw::ByteSource;
use scsi::{Sense, SenseKey, Status};

/// Bytes of sense/response data an element carries.
pub const ERROR_DATA_BYTES: usize = 256;
/// Where the data starts in a RAID element.
pub const RAID_DATA_OFFSET: usize = 0x14;
/// Where the data starts in an AIO element.
pub const AIO_DATA_OFFSET: usize = 0xc;
/// `SCSI_SENSE_BUFFERSIZE`: what Linux copies to the mid-layer.
pub const SCSI_SENSE_BUFFERSIZE: u16 = 96;

/// `PQI_DATA_IN_OUT_*`.
pub mod data_result {
    /// `GOOD`.
    pub const GOOD: u8 = 0x0;
    /// `UNDERFLOW`.
    pub const UNDERFLOW: u8 = 0x1;
    /// `BUFFER_ERROR`.
    pub const BUFFER_ERROR: u8 = 0x40;
    /// `BUFFER_OVERFLOW`.
    pub const BUFFER_OVERFLOW: u8 = 0x41;
    /// `ERROR`.
    pub const ERROR: u8 = 0xf0;
    /// `PROTOCOL_ERROR`.
    pub const PROTOCOL_ERROR: u8 = 0xf1;
    /// `HARDWARE_ERROR`.
    pub const HARDWARE_ERROR: u8 = 0xf2;
    /// `UNSOLICITED_ABORT`.
    pub const UNSOLICITED_ABORT: u8 = 0xf3;
    /// `ABORTED`.
    pub const ABORTED: u8 = 0xf4;
    /// `TIMEOUT`.
    pub const TIMEOUT: u8 = 0xf5;
}

/// `PQI_AIO_SERV_RESPONSE_*`.
pub mod aio_service {
    /// `COMPLETE`.
    pub const COMPLETE: u8 = 0;
    /// `FAILURE`.
    pub const FAILURE: u8 = 1;
    /// `TMF_COMPLETE`.
    pub const TMF_COMPLETE: u8 = 2;
    /// `TMF_SUCCEEDED`.
    pub const TMF_SUCCEEDED: u8 = 3;
    /// `TMF_REJECTED`.
    pub const TMF_REJECTED: u8 = 4;
    /// `TMF_INCORRECT_LUN`.
    pub const TMF_INCORRECT_LUN: u8 = 5;
}

/// `PQI_AIO_STATUS_*`.
pub mod aio_status {
    /// `IO_ERROR`.
    pub const IO_ERROR: u8 = 0x1;
    /// `IO_ABORTED`.
    pub const IO_ABORTED: u8 = 0x2;
    /// `NO_PATH_TO_DEVICE`.
    pub const NO_PATH_TO_DEVICE: u8 = 0x3;
    /// `INVALID_DEVICE`.
    pub const INVALID_DEVICE: u8 = 0x4;
    /// `AIO_PATH_DISABLED`.
    pub const AIO_PATH_DISABLED: u8 = 0xe;
    /// `UNDERRUN`.
    pub const UNDERRUN: u8 = 0x51;
    /// `OVERRUN`.
    pub const OVERRUN: u8 = 0x75;
}

/// `ASC_LU_HAS_NOT_SELF_CONFIGURED_YET`.
pub const ASC_LU_HAS_NOT_SELF_CONFIGURED_YET: u8 = 0x3e;
/// `LU_FAILURE` (`sense_code` 0x3e01).
pub const LU_FAILURE: u16 = 0x3e01;

/// `struct pqi_raid_error_info`'s header.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Default)]
pub struct RaidErrorInfo {
    /// `data_in_result`.
    pub data_in_result: u8,
    /// `data_out_result` (Linux decides on this one for both directions).
    pub data_out_result: u8,
    /// `status`: the SCSI status.
    pub status: u8,
    /// `status_qualifier`.
    pub status_qualifier: u16,
    /// `sense_data_length`.
    pub sense_data_length: u16,
    /// `response_data_length`.
    pub response_data_length: u16,
    /// `data_in_transferred`.
    pub data_in_transferred: u32,
    /// `data_out_transferred`.
    pub data_out_transferred: u32,
}

impl RaidErrorInfo {
    /// Decode the first 20 bytes of an element.
    #[must_use]
    pub fn parse<B: ByteSource + ?Sized>(b: &B) -> Self {
        Self {
            data_in_result: b.u8_at(0),
            data_out_result: b.u8_at(1),
            status: b.u8_at(5),
            status_qualifier: b.u16_at(6),
            sense_data_length: b.u16_at(8),
            response_data_length: b.u16_at(0xa),
            data_in_transferred: b.u32_at(0xc),
            data_out_transferred: b.u32_at(0x10),
        }
    }
    /// Encode the header (for the model).
    #[must_use]
    pub fn encode(&self) -> [u8; RAID_DATA_OFFSET] {
        let mut b = [0u8; RAID_DATA_OFFSET];
        b[0] = self.data_in_result;
        b[1] = self.data_out_result;
        b[5] = self.status;
        b[6..8].copy_from_slice(&self.status_qualifier.to_le_bytes());
        b[8..10].copy_from_slice(&self.sense_data_length.to_le_bytes());
        b[0xa..0xc].copy_from_slice(&self.response_data_length.to_le_bytes());
        b[0xc..0x10].copy_from_slice(&self.data_in_transferred.to_le_bytes());
        b[0x10..0x14].copy_from_slice(&self.data_out_transferred.to_le_bytes());
        b
    }
    /// Bytes of data to read as sense: `sense_data_length`, else
    /// `response_data_length`, at most 256.
    #[must_use]
    pub const fn data_len(&self) -> u16 {
        let n = if self.sense_data_length != 0 {
            self.sense_data_length
        } else {
            self.response_data_length
        };
        if n as usize > ERROR_DATA_BYTES {
            ERROR_DATA_BYTES as u16
        } else {
            n
        }
    }
}

/// `struct pqi_aio_error_info`'s header.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Default)]
pub struct AioErrorInfo {
    /// `status`.
    pub status: u8,
    /// `service_response`.
    pub service_response: u8,
    /// `data_present`.
    pub data_present: bool,
    /// `residual_count`.
    pub residual_count: u32,
    /// `data_length`.
    pub data_length: u16,
}

impl AioErrorInfo {
    /// Decode the first 12 bytes of an element.
    #[must_use]
    pub fn parse<B: ByteSource + ?Sized>(b: &B) -> Self {
        Self {
            status: b.u8_at(0),
            service_response: b.u8_at(1),
            data_present: b.u8_at(2) != 0,
            residual_count: b.u32_at(4),
            data_length: b.u16_at(8),
        }
    }
    /// Encode the header (for the model).
    #[must_use]
    pub fn encode(&self) -> [u8; AIO_DATA_OFFSET] {
        let mut b = [0u8; AIO_DATA_OFFSET];
        b[0] = self.status;
        b[1] = self.service_response;
        b[2] = u8::from(self.data_present);
        b[4..8].copy_from_slice(&self.residual_count.to_le_bytes());
        b[8..10].copy_from_slice(&self.data_length.to_le_bytes());
        b
    }
    /// Bytes of sense data (`data_present` and `data_length`, at most 256).
    #[must_use]
    pub const fn data_len(&self) -> u16 {
        if !self.data_present {
            0
        } else if self.data_length as usize > ERROR_DATA_BYTES {
            ERROR_DATA_BYTES as u16
        } else {
            self.data_length
        }
    }
}

/// The host byte Linux sets (`DID_*`).
#[derive(Debug, Clone, Copy, PartialEq, Eq, Hash)]
pub enum Host {
    /// `DID_OK`.
    Ok,
    /// `DID_ABORT`.
    Abort,
    /// `DID_TIME_OUT`.
    TimeOut,
    /// `DID_ERROR`.
    Error,
    /// `DID_NO_CONNECT`: the device is gone or offline.
    NoConnect,
    /// `DID_IMM_RETRY`: the AIO path is disabled for the device; send the
    /// command again on the RAID path.
    Retry,
    /// `DID_RESET`: failed by a LUN reset or a controller going offline.
    Reset,
}

/// A command's result.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct Outcome {
    /// SCSI status.
    pub status: Status,
    /// Host byte.
    pub host: Host,
    /// Bytes not transferred (`scsi_set_resid`). Linux reports an
    /// underflow below the mid-layer's `underflow` as `DID_SOFT_ERROR`;
    /// that threshold is the caller's, so the residual is reported as is.
    pub residual: u32,
    /// Sense bytes in the command's error element
    /// ([`crate::io::ErrorBuffer::sense`]), at most 256 (Linux copies at
    /// most [`SCSI_SENSE_BUFFERSIZE`] of them).
    pub sense_len: u16,
    /// Linux takes the device offline and rescans (`pqi_take_device_offline()`).
    pub device_offline: bool,
    /// The AIO path is disabled for this device (`pqi_aio_path_disabled()`:
    /// `aio_enabled` and `raid_bypass_enabled` cleared).
    pub aio_disabled: bool,
}

impl Outcome {
    /// Success (`PQI_RESPONSE_IU_*_SUCCESS`).
    pub const GOOD: Self = Self {
        status: Status::Good,
        host: Host::Ok,
        residual: 0,
        sense_len: 0,
        device_offline: false,
        aio_disabled: false,
    };
    /// `PQI_RESPONSE_IU_AIO_PATH_DISABLED`: retry on the RAID path.
    pub const AIO_DISABLED: Self = Self {
        host: Host::Retry,
        aio_disabled: true,
        ..Self::GOOD
    };
    /// What `pqi_fail_all_outstanding_requests()` reports for a command
    /// lost to an offline controller (`DID_NO_CONNECT`).
    pub const NO_CONNECT: Self = Self {
        host: Host::NoConnect,
        ..Self::GOOD
    };
    /// GOOD status and `DID_OK`?
    #[must_use]
    pub const fn is_good(&self) -> bool {
        matches!(self.status, Status::Good) && matches!(self.host, Host::Ok)
    }
}

/// `pqi_process_raid_io_error()`: `info` and the first bytes of its sense
/// data, for a command of `buffer_length` bytes.
#[must_use]
pub fn raid_outcome<B: ByteSource + ?Sized>(
    info: &RaidErrorInfo,
    sense: &B,
    buffer_length: u32,
) -> Outcome {
    let mut residual = 0;
    let mut host = match info.data_out_result {
        data_result::GOOD => Host::Ok,
        data_result::UNDERFLOW => {
            residual = buffer_length.saturating_sub(info.data_out_transferred);
            Host::Ok
        }
        data_result::UNSOLICITED_ABORT | data_result::ABORTED => Host::Abort,
        data_result::TIMEOUT => Host::TimeOut,
        _ => Host::Error,
    };
    let status = Status::from_raw(info.status);
    let len = info.data_len();
    let mut offline = false;
    if len != 0 && matches!(status, Status::CheckCondition) {
        let n = usize::from(len).min(sense.len());
        if let Some(s) = Sense::normalize(&Window(sense, n))
            && matches!(s.sense_key, SenseKey::HardwareError)
            && s.asc == ASC_LU_HAS_NOT_SELF_CONFIGURED_YET
            && s.sense_code() == LU_FAILURE
        {
            host = Host::NoConnect;
            offline = true;
        }
    }
    Outcome {
        status,
        host,
        residual,
        sense_len: len,
        device_offline: offline,
        aio_disabled: false,
    }
}

/// `pqi_process_aio_io_error()` for a command of `buffer_length` bytes;
/// `bypass` is a RAID bypass (whose lost drive does not take the volume
/// offline).
#[must_use]
pub const fn aio_outcome(info: &AioErrorInfo, buffer_length: u32, bypass: bool) -> Outcome {
    let mut o = Outcome {
        status: Status::CheckCondition,
        host: Host::Ok,
        residual: 0,
        sense_len: info.data_len(),
        device_offline: false,
        aio_disabled: false,
    };
    match info.service_response {
        aio_service::COMPLETE => o.status = Status::from_raw(info.status),
        aio_service::FAILURE => match info.status {
            aio_status::IO_ABORTED => o.status = Status::TaskAborted,
            aio_status::UNDERRUN => {
                o.status = Status::Good;
                o.residual = if info.residual_count < buffer_length {
                    info.residual_count
                } else {
                    buffer_length
                };
            }
            aio_status::OVERRUN => o.status = Status::Good,
            aio_status::AIO_PATH_DISABLED => {
                o.status = Status::Good;
                o.host = Host::Retry;
                o.aio_disabled = true;
            }
            aio_status::NO_PATH_TO_DEVICE | aio_status::INVALID_DEVICE if !bypass => {
                o.device_offline = true;
                o.host = Host::NoConnect;
            }
            _ => {}
        },
        aio_service::TMF_COMPLETE | aio_service::TMF_SUCCEEDED => o.status = Status::Good,
        _ => {}
    }
    o
}

/// `pqi_process_raid_io_error_synchronous()`: does a synchronous request
/// that came back with an error element count as success? (`Some(true)`:
/// yes; `Some(false)`: `-EIO`; `None`: aborted.)
#[must_use]
pub const fn synchronous_ok(info: &RaidErrorInfo) -> Option<bool> {
    match info.data_out_result {
        data_result::GOOD => Some(info.status == 0),
        data_result::UNDERFLOW => Some(info.status == 0 || info.status == 2),
        data_result::ABORTED => None,
        _ => Some(false),
    }
}

/// The first `n` bytes of a source.
struct Window<'a, B: ?Sized>(&'a B, usize);

impl<B: ByteSource + ?Sized> ByteSource for Window<'_, B> {
    fn len(&self) -> usize {
        self.1
    }
    fn read_into(&self, offset: usize, dst: &mut [u8]) {
        self.0.read_into(offset, dst);
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use proptest::prelude::*;

    #[test]
    fn raid_rules() {
        let none: [u8; 0] = [];
        let u = RaidErrorInfo {
            data_out_result: data_result::UNDERFLOW,
            data_out_transferred: 100,
            ..RaidErrorInfo::default()
        };
        let o = raid_outcome(&u, &none[..], 512);
        assert_eq!((o.host, o.residual), (Host::Ok, 412));
        let a = RaidErrorInfo {
            data_out_result: data_result::ABORTED,
            ..RaidErrorInfo::default()
        };
        assert_eq!(raid_outcome(&a, &none[..], 0).host, Host::Abort);
        let sense = scsi::fixed_sense(SenseKey::HardwareError, 0x3e, 0x01);
        let c = RaidErrorInfo {
            status: 2,
            sense_data_length: 18,
            ..RaidErrorInfo::default()
        };
        let o = raid_outcome(&c, &sense[..], 0);
        assert!(o.device_offline);
        assert_eq!(o.host, Host::NoConnect);
        assert_eq!(o.sense_len, 18);
        let s2 = scsi::fixed_sense(SenseKey::MediumError, 0x11, 0);
        let o = raid_outcome(&c, &s2[..], 0);
        assert_eq!(
            (o.status, o.host, o.device_offline),
            (Status::CheckCondition, Host::Ok, false)
        );
        assert_eq!(synchronous_ok(&u), Some(true));
        assert_eq!(synchronous_ok(&a), None);
        assert_eq!(synchronous_ok(&c), Some(false));
    }

    #[test]
    fn aio_rules() {
        let i = |sr, st| AioErrorInfo {
            status: st,
            service_response: sr,
            ..AioErrorInfo::default()
        };
        let o = aio_outcome(
            &i(aio_service::FAILURE, aio_status::AIO_PATH_DISABLED),
            512,
            false,
        );
        assert!(o.aio_disabled);
        assert_eq!(o.host, Host::Retry);
        let o = aio_outcome(
            &i(aio_service::FAILURE, aio_status::NO_PATH_TO_DEVICE),
            512,
            false,
        );
        assert!(o.device_offline);
        let o = aio_outcome(
            &i(aio_service::FAILURE, aio_status::NO_PATH_TO_DEVICE),
            512,
            true,
        );
        assert!(!o.device_offline);
        assert_eq!(o.status, Status::CheckCondition);
        let o = aio_outcome(&i(aio_service::FAILURE, aio_status::IO_ABORTED), 512, false);
        assert_eq!(o.status, Status::TaskAborted);
        let o = aio_outcome(&i(aio_service::COMPLETE, 0x08), 512, false);
        assert_eq!(o.status, Status::Busy);
    }

    proptest! {
        #[test]
        fn residual_never_exceeds_length(xfer: u32, len: u32, r: u32, res: u8) {
            let u = RaidErrorInfo { data_out_result: data_result::UNDERFLOW, data_out_transferred: xfer, ..RaidErrorInfo::default() };
            let none: [u8; 0] = [];
            prop_assert!(raid_outcome(&u, &none[..], len).residual <= len);
            let a = AioErrorInfo { service_response: aio_service::FAILURE, status: aio_status::UNDERRUN, residual_count: r, ..AioErrorInfo::default() };
            prop_assert!(aio_outcome(&a, len, false).residual <= len);
            let any = RaidErrorInfo { data_out_result: res, ..u };
            prop_assert!(raid_outcome(&any, &none[..], len).sense_len as usize <= ERROR_DATA_BYTES);
        }

        #[test]
        fn headers_round_trip(a: u8, b: u8, st: u8, q: u16, sl: u16, rl: u16, i: u32, o: u32) {
            let r = RaidErrorInfo { data_in_result: a, data_out_result: b, status: st, status_qualifier: q, sense_data_length: sl, response_data_length: rl, data_in_transferred: i, data_out_transferred: o };
            prop_assert_eq!(RaidErrorInfo::parse(&r.encode()[..]), r);
            let x = AioErrorInfo { status: a, service_response: b, data_present: st & 1 == 1, residual_count: i, data_length: sl };
            prop_assert_eq!(AioErrorInfo::parse(&x.encode()[..]), x);
        }
    }
}
