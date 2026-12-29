//! Subsystem Control Service v2 messages.
//!
//! linux: drivers/soc/qcom/sysmon-qmi.c, include/soc/qcom/sysmon.h,
//! drivers/remoteproc/qcom_sysmon.c. The service can indicate shutdown
//! readiness separately from the ordinary command response.
use crate::{
    Builder, Header, Kind, Message, RESPONSE, ServiceError, ServiceResult, Status, service,
};
/// QRTR subsystem-control service.
pub const SERVICE: u32 = 0x2b;
/// SSCTL service version.
pub const VERSION: u8 = 2;
/// Graceful shutdown request, reply and readiness indication.
pub const SHUTDOWN: u16 = 0x21;
/// Last failure reason.
pub const GET_FAILURE_REASON: u16 = 0x22;
/// Peer subsystem lifecycle notification.
pub const SUBSYS_EVENT: u16 = 0x23;
/// The same with the count of stops of the processor it goes to. Linux 6.12
/// sends it to SM8850 and goes back to [`SUBSYS_EVENT`] on a rejection.
/// linux: SSCTL_SUBSYS_EVENT_WITH_TID_REQ in drivers/remoteproc/qcom_sysmon.c
pub const SUBSYS_EVENT_COUNTED: u16 = 0x25;
/// Maximum subsystem name length in bytes.
pub const MAX_NAME: u8 = 15;
/// Maximum failure reason length in bytes.
pub const MAX_REASON: u8 = 90;
/// Largest request including its QMI header.
pub const MAX_REQUEST: usize = crate::HEADER + 4 + MAX_NAME as usize + 7 + 7 + 7;
/// Largest response including its QMI header.
pub const MAX_RESPONSE: usize = crate::HEADER + 7 + 4 + MAX_REASON as usize;

/// Lifecycle stage reported to other processors.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
#[repr(u32)]
pub enum Stage {
    /// About to boot.
    BeforePowerup = 0,
    /// Boot completed.
    AfterPowerup = 1,
    /// About to shut down.
    BeforeShutdown = 2,
    /// Shutdown completed.
    AfterShutdown = 3,
}

impl Stage {
    /// Parse the QMI signed enumeration field.
    pub const fn parse(value: u32) -> ServiceResult<Self> {
        match value {
            0 => Ok(Self::BeforePowerup),
            1 => Ok(Self::AfterPowerup),
            2 => Ok(Self::BeforeShutdown),
            3 => Ok(Self::AfterShutdown),
            _ => Err(ServiceError::Value(2)),
        }
    }
}
/// Transition source.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
#[repr(u32)]
pub enum Driven {
    /// Forced transition.
    Forced = 0,
    /// Planned transition.
    Graceful = 1,
}

impl Driven {
    /// Parse the optional source enumeration.
    pub const fn parse(value: u32) -> ServiceResult<Self> {
        match value {
            0 => Ok(Self::Forced),
            1 => Ok(Self::Graceful),
            _ => Err(ServiceError::Value(0x10)),
        }
    }
}
/// Lifecycle notification.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Event<'a> {
    /// Counted subsystem label without a terminator.
    pub name: &'a [u8],
    /// Transition stage.
    pub stage: Stage,
    /// Optional source classification.
    pub driven: Option<Driven>,
}

fn name(bytes: &[u8]) -> ServiceResult<&[u8]> {
    if bytes.is_empty() || bytes.contains(&0) || bytes.len() > usize::from(MAX_NAME) {
        return Err(ServiceError::Value(1));
    }
    Ok(bytes)
}
/// SSCTL client request.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Request<'a> {
    /// Ask the remote processor to stop gracefully.
    Shutdown,
    /// Request the last failure description.
    FailureReason,
    /// Report an external processor transition.
    Event(Event<'a>),
    /// The same with how often the receiver has been stopped.
    /// linux: ssctl_send_event, whose count sysmon_stop raises
    Counted(Event<'a>, u32),
}

impl<'a> Request<'a> {
    /// QMI service message ID.
    pub const fn id(self) -> u16 {
        match self {
            Self::Shutdown => SHUTDOWN,
            Self::FailureReason => GET_FAILURE_REASON,
            Self::Event(_) => SUBSYS_EVENT,
            Self::Counted(..) => SUBSYS_EVENT_COUNTED,
        }
    }
    /// Encode a complete request using a client transaction ID.
    pub fn write(self, dst: &mut [u8], transaction: u16) -> ServiceResult<usize> {
        let mut w = Builder::new(dst, Header::request(transaction, self.id()))?;
        if let Self::Event(event) | Self::Counted(event, _) = self {
            let label = name(event.name)?;
            service::reserve_array(&mut w, 1, MAX_NAME, 1, label.len())?.copy_from_slice(label);
            w.u32(2, event.stage as u32)?;
            if let Self::Counted(_, count) = self {
                w.u32(3, count)?;
            }
            if let Some(value) = event.driven {
                w.u32(0x10, value as u32)?;
            }
        }
        Ok(w.finish()?)
    }
    /// Parse one complete request.
    pub fn parse(message: Message<'a>) -> ServiceResult<Self> {
        service::expect(message, Kind::Request, message.header.id)?;
        match message.header.id {
            SHUTDOWN | GET_FAILURE_REASON => {
                message.validate(&[], &[])?;
                Ok(if message.header.id == SHUTDOWN {
                    Self::Shutdown
                } else {
                    Self::FailureReason
                })
            }
            id @ (SUBSYS_EVENT | SUBSYS_EVENT_COUNTED) => {
                let counted = id == SUBSYS_EVENT_COUNTED;
                let needed: &[u8] = if counted { &[1, 2, 3] } else { &[1, 2] };
                message.validate(needed, &[0x10])?;
                let label = service::counted(message.bytes(1)?, 1, MAX_NAME, 1)?;
                let driven = if message.get(0x10)?.is_some() {
                    Some(Driven::parse(message.u32(0x10)?)?)
                } else {
                    None
                };
                let event = Event {
                    name: name(label)?,
                    stage: Stage::parse(message.u32(2)?)?,
                    driven,
                };
                Ok(if counted {
                    Self::Counted(event, message.u32(3)?)
                } else {
                    Self::Event(event)
                })
            }
            _ => Err(ServiceError::Unexpected(message.header)),
        }
    }
}
/// Status and optional counted failure description.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Response<'a> {
    /// Common QMI result.
    pub status: Status,
    /// Binary-safe failure description for GET_FAILURE_REASON.
    pub reason: Option<&'a [u8]>,
}

fn supported(header: Header) -> ServiceResult<()> {
    if matches!(
        header.id,
        SHUTDOWN | GET_FAILURE_REASON | SUBSYS_EVENT | SUBSYS_EVENT_COUNTED
    ) {
        Ok(())
    } else {
        Err(ServiceError::Unexpected(header))
    }
}
impl<'a> Response<'a> {
    /// Parse an SSCTL response. Peer identity and transaction matching
    /// belong to the transport and request owner.
    pub fn parse(message: Message<'a>) -> ServiceResult<Self> {
        supported(message.header)?;
        service::expect(message, Kind::Response, message.header.id)?;
        message.validate(&[RESPONSE], &[0x10])?;
        let reason = if message.header.id == GET_FAILURE_REASON {
            message
                .get(0x10)?
                .map(|v| service::counted(v, 0x10, MAX_REASON, 1))
                .transpose()?
        } else {
            None
        };
        Ok(Self {
            status: message.status()?,
            reason,
        })
    }
    /// Write a response to a specific request. Reason data is valid only
    /// in a failure-reason exchange.
    pub fn write(self, dst: &mut [u8], request: Header) -> ServiceResult<usize> {
        supported(request)?;
        if request.kind != Kind::Request {
            return Err(ServiceError::Unexpected(request));
        }
        let mut w = Builder::new(dst, request.response())?;
        w.status(self.status)?;
        if let Some(reason) = self.reason {
            if request.id != GET_FAILURE_REASON {
                return Err(ServiceError::Value(0x10));
            }
            service::reserve_array(&mut w, 0x10, MAX_REASON, 1, reason.len())?
                .copy_from_slice(reason);
        }
        Ok(w.finish()?)
    }
}
/// Encode a shutdown-ready indication.
pub fn ready(dst: &mut [u8]) -> ServiceResult<usize> {
    Ok(Header::indication(SHUTDOWN).write(dst, 0)?)
}
/// Check a shutdown-ready indication, including the empty mandatory field set.
pub fn shutdown_ready(message: Message<'_>) -> ServiceResult<()> {
    service::expect(message, Kind::Indication, SHUTDOWN)?;
    Ok(message.validate(&[], &[])?)
}
