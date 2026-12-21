//! SLIMbus satellite control service v01.
//!
//! linux: drivers/slimbus/slim-msm.c and qcom-ngd-ctrl.c. All requests
//! return the common QMI result. Deferred power transitions require both
//! the original response and a successful [`Request::DeferredStatus`].
use crate::{
    Builder, Header, Kind, Message, RESPONSE, ServiceError, ServiceResult, Status, service,
};

/// SLIMBUS_QMI_SVC_ID.
pub const SERVICE: u32 = 0x301;
/// Service major version.
pub const VERSION: u8 = 1;
/// Default service instance, independent of the selected hardware bus.
pub const INSTANCE: u32 = 0;
/// Host hardware selection.
pub const SELECT: u16 = 0x20;
/// Active or inactive vote.
pub const POWER: u16 = 0x21;
/// Verify the current framer.
pub const CHECK_FRAMER: u16 = 0x22;
/// Flush deferred power replies.
pub const DEFERRED_STATUS: u16 = 0x23;
/// Longest request including its QMI header.
pub const REQUEST: usize = crate::HEADER + 14;
/// Status reply including its QMI header.
pub const REPLY: usize = crate::HEADER + 7;

/// Management role of the remote DSP. linux: qcom_slim_qmi_init.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
#[repr(u32)]
pub enum Mode {
    /// The host manages the bus.
    Satellite = 1,
    /// The DSP manages the bus for the host satellite.
    Master = 2,
}
/// Controller power vote.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
#[repr(u32)]
pub enum Power {
    /// Release active vote.
    Inactive = 1,
    /// Request active clocks.
    Active = 2,
}
/// Reply timing for a power request.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
#[repr(u32)]
pub enum Response {
    /// Reply immediately.
    Synchronous = 1,
    /// Defer until the host requests status.
    Deferred = 2,
}

/// A request to the SLIMbus resource manager.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum Request {
    /// Select a local hardware instance and optional role.
    Select {
        /// Hardware instance number.
        instance: u32,
        /// Override server default role.
        mode: Option<Mode>,
    },
    /// Vote on the selected hardware.
    Power {
        /// Requested state.
        power: Power,
        /// Optional reply timing.
        response: Option<Response>,
    },
    /// Check that the framer can serve traffic.
    CheckFramer,
    /// Query suspended power operations.
    DeferredStatus,
}
fn known(id: u16) -> bool {
    matches!(id, SELECT | POWER | CHECK_FRAMER | DEFERRED_STATUS)
}
fn choice<T>(msg: Message<'_>, tag: u8, first: T, second: T) -> ServiceResult<T> {
    match msg.u32(tag)? {
        1 => Ok(first),
        2 => Ok(second),
        _ => Err(ServiceError::Value(tag)),
    }
}
impl Request {
    /// Wire message identifier.
    #[must_use]
    pub const fn id(self) -> u16 {
        match self {
            Self::Select { .. } => SELECT,
            Self::Power { .. } => POWER,
            Self::CheckFramer => CHECK_FRAMER,
            Self::DeferredStatus => DEFERRED_STATUS,
        }
    }
    /// Encode a complete QRTR payload with explicit transaction ID.
    pub fn write(self, dst: &mut [u8], transaction: u16) -> ServiceResult<usize> {
        let mut out = Builder::new(dst, Header::request(transaction, self.id()))?;
        let fields = match self {
            Self::Select { instance, mode } => Some((instance, mode.map(|m| m as u32))),
            Self::Power { power, response } => Some((power as u32, response.map(|r| r as u32))),
            Self::CheckFramer | Self::DeferredStatus => None,
        };
        if let Some((value, option)) = fields {
            out.u32(1, value)?;
            if let Some(extra) = option {
                out.u32(0x10, extra)?;
            }
        }
        Ok(out.finish()?)
    }
    /// Check the complete field schema and enum ranges.
    pub fn parse(msg: Message<'_>) -> ServiceResult<Self> {
        if msg.header.kind != Kind::Request || !known(msg.header.id) {
            return Err(ServiceError::Unexpected(msg.header));
        }
        if matches!(msg.header.id, CHECK_FRAMER | DEFERRED_STATUS) {
            msg.validate(&[], &[])?;
            return Ok(if msg.header.id == CHECK_FRAMER {
                Self::CheckFramer
            } else {
                Self::DeferredStatus
            });
        }
        msg.validate(&[1], &[0x10])?;
        let optional = msg.get(0x10)?;
        if msg.header.id == SELECT {
            Ok(Self::Select {
                instance: msg.u32(1)?,
                mode: optional
                    .map(|_| choice(msg, 0x10, Mode::Satellite, Mode::Master))
                    .transpose()?,
            })
        } else {
            Ok(Self::Power {
                power: choice(msg, 1, Power::Inactive, Power::Active)?,
                response: optional
                    .map(|_| choice(msg, 0x10, Response::Synchronous, Response::Deferred))
                    .transpose()?,
            })
        }
    }
}
/// Validate a status reply. The caller verifies transaction correlation.
pub fn status(msg: Message<'_>) -> ServiceResult<Status> {
    if !known(msg.header.id) {
        return Err(ServiceError::Unexpected(msg.header));
    }
    service::expect(msg, Kind::Response, msg.header.id)?;
    msg.validate(&[RESPONSE], &[])?;
    Ok(msg.status()?)
}
/// Encode a matching reply with the common service result.
pub fn respond(dst: &mut [u8], request: Header, result: Status) -> ServiceResult<usize> {
    if request.kind != Kind::Request || !known(request.id) {
        return Err(ServiceError::Unexpected(request));
    }
    let mut out = Builder::new(dst, request.response())?;
    out.status(result)?;
    Ok(out.finish()?)
}

#[cfg(kani)]
mod proofs {
    use super::*;
    #[kani::proof]
    #[kani::unwind(8)]
    fn selection() {
        let instance: u32 = kani::any();
        let txn: u16 = kani::any();
        let role = if kani::any() {
            Mode::Master
        } else {
            Mode::Satellite
        };
        roundtrip(instance, txn, Some(role));
        roundtrip(instance, txn, None);
    }
    fn roundtrip(instance: u32, txn: u16, mode: Option<Mode>) {
        let request = Request::Select { instance, mode };
        let mut bytes = [0; REQUEST];
        let n = request.write(&mut bytes, txn).unwrap();
        let msg = Message::parse(&bytes[..n]).unwrap();
        assert_eq!(msg.header, Header::request(txn, SELECT));
        assert_eq!(Request::parse(msg), Ok(request));
    }
    #[kani::proof]
    #[kani::unwind(8)]
    fn power_values() {
        let power: u32 = kani::any();
        let reply: u32 = kani::any();
        let mut bytes = [0; REQUEST];
        let mut out = Builder::new(&mut bytes, Header::request(3, POWER)).unwrap();
        out.u32(1, power).unwrap();
        out.u32(0x10, reply).unwrap();
        let n = out.finish().unwrap();
        let msg = Message::parse(&bytes[..n]).unwrap();
        assert_eq!(
            Request::parse(msg).is_ok(),
            matches!(power, 1 | 2) && matches!(reply, 1 | 2)
        );
    }
}
