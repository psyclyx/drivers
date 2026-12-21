//! QSH session envelopes. Every frame occupies one complete port packet.
//! References are sns_client_api_v01.c, sns_client_glink.proto and
//! sns_client_ipc.proto. Byte-array lengths in this QMI service are u16.
use crate::{
    Batch, Error, Fault, Request, Result, Unsupported,
    error::{ENVELOPE, LENGTH, STATE, STORAGE, decode, encode, frame, head},
};
use protobuf::{Message, Value, Writer};
use qmi::{Header, Kind, Message as Qmi, Status};

/// Request or response.
pub const COMMAND: u16 = 0x20;
/// Standard report indication.
pub const REPORT: u16 = 0x21;
/// Jumbo report indication.
pub const JUMBO: u16 = 0x22;
/// Version request or response.
pub const VERSION: u16 = 0x24;
/// Largest SNS QMI request payload.
pub const MAX_REQUEST: usize = 1000;
/// Largest ordinary report payload.
pub const MAX_REPORT: usize = 1000;
/// Largest jumbo report payload.
pub const MAX_JUMBO: usize = 10240;
/// QMI request including overhead and jumbo flag.
pub const REQUEST_BYTES: usize = MAX_REQUEST + 16;
/// QMI report including overhead.
pub const REPORT_BYTES: usize = MAX_REPORT + 23;
/// Jumbo report including overhead.
pub const JUMBO_BYTES: usize = MAX_JUMBO + 23;
/// QRTR service for SNS client API version one. The caller selects
/// the remote subsystem and a 24-bit instance during discovery.
pub const fn service(instance: u32) -> Option<qrtr::Service> {
    qrtr::Service::qmi(400, 1, instance)
}

/// Framing on a dedicated service endpoint.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Protocol {
    /// SNS client service via QMI over QRTR.
    Qmi {
        /// Ask for reports up to [`MAX_JUMBO`].
        jumbo: bool,
    },
    /// Direct sns_client_glink protocol.
    Glink,
    /// Direct sns_client_ipc protocol with version requests.
    Ipc,
}

/// Direct connection acknowledgement.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Link {
    /// Zero signals refusal.
    pub handle: u32,
    /// Negotiated maximum request.
    pub request: Option<u32>,
    /// Negotiated maximum indication.
    pub indication: Option<u32>,
}

/// Request completion.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Reply {
    /// QMI transaction, absent on ordered direct channels.
    pub transaction: Option<u16>,
    /// Transport service status.
    pub status: Status,
    /// Client identifier if present.
    pub client: Option<u64>,
    /// Sensor error code, zero for success.
    pub result: Option<u32>,
}

impl Reply {
    /// Report either a QMI service failure or a sensor-specific failure.
    pub fn check(self) -> Result<()> {
        if !self.status.is_ok() {
            return Err(Error::Device(Fault::Service(self.status.error)));
        }
        if let Some(n) = self.result.filter(|n| *n != 0) {
            return Err(Error::Device(Fault::Rejected(n)));
        }
        Ok(())
    }
}
/// sns_client_version_response_msg.
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq)]
pub struct Version {
    /// Service major version.
    pub major: Option<u32>,
    /// Service minor version.
    pub minor: Option<u32>,
    /// Service patch version.
    pub patch: Option<u32>,
    /// Sensor major version.
    pub sensor_major: Option<u32>,
    /// Sensor minor version.
    pub sensor_minor: Option<u32>,
    /// Sensor patch version.
    pub sensor_patch: Option<u32>,
}

impl Version {
    fn parse(m: Message<'_>) -> protobuf::Result<Self> {
        let read = |slot| m.get(slot).map(Value::uint32).transpose();
        Ok(Self {
            major: read(1)?,
            minor: read(2)?,
            patch: read(3)?,
            sensor_major: read(4)?,
            sensor_minor: read(5)?,
            sensor_patch: read(6)?,
        })
    }
}
/// Version request completion.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Versions {
    /// QMI transaction.
    pub transaction: Option<u16>,
    /// Transport service status.
    pub status: Status,
    /// Returned version fields.
    pub version: Version,
}

/// One indication on an established session.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Report<'a> {
    /// Session identifier.
    pub client: u64,
    /// Sensor event list.
    pub batch: Batch<'a>,
    /// Jumbo QMI format.
    pub jumbo: bool,
}

/// Server-to-client packet.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Incoming<'a> {
    /// Direct channel acknowledgement.
    Connected(Link),
    /// Sensor request completion.
    Reply(Reply),
    /// Version request completion.
    Version(Versions),
    /// One event indication.
    Report(Report<'a>),
}

impl Protocol {
    /// Direct channels require a connection handshake.
    pub const fn direct(self) -> bool {
        !matches!(self, Self::Qmi { .. })
    }
    /// Encode a direct session connect or disconnect. Supply the handle for
    /// disconnect. Neither operation is a QMI sensor service message.
    pub fn connection(self, dst: &mut [u8], handle: Option<u32>) -> Result<usize> {
        if !self.direct() || handle == Some(0) {
            return Err(STATE);
        }
        let mut w = Writer::new(dst);
        if let Some(h) = handle {
            w.message(2, |w| w.fixed32(1, h))
        } else {
            w.bytes(1, &[])
        }
        .map_err(encode)?;
        Ok(w.len())
    }
    /// Encode a version query. The direct GLINK schema has no version request.
    pub fn version(self, dst: &mut [u8], transaction: u16) -> Result<usize> {
        match self {
            Self::Qmi { .. } => {
                let mut w =
                    qmi::Builder::new(dst, Header::request(transaction, VERSION)).map_err(head)?;
                w.bytes(0x10, &[0, 0]).map_err(head)?;
                w.finish().map_err(head)
            }
            Self::Ipc => {
                let mut w = Writer::new(dst);
                w.message(4, |w| w.bytes(1, &[])).map_err(encode)?;
                Ok(w.len())
            }
            Self::Glink => Err(Error::Unsupported(Unsupported::Version)),
        }
    }
    /// Encode a complete command. Direct channels use the connection handle.
    /// QMI uses the transaction number and ignores the handle.
    pub fn request(
        self,
        dst: &mut [u8],
        transaction: u16,
        handle: u32,
        request: Request<'_>,
    ) -> Result<usize> {
        request.validate()?;
        if let Self::Qmi { jumbo } = self {
            return qmi_request(dst, transaction, jumbo, request);
        }
        if handle == 0 {
            return Err(STATE);
        }
        let mut w = Writer::new(dst);
        w.message(3, |w| {
            w.fixed32(1, handle)?;
            w.message(2, |w| request.write(w))
        })
        .map_err(encode)?;
        Ok(w.len())
    }
    /// Decode a single service packet, including report envelope validation.
    pub fn parse(self, data: &[u8]) -> Result<Incoming<'_>> {
        match self {
            Self::Qmi { jumbo } => qmi_packet(data, jumbo),
            Self::Glink | Self::Ipc => direct_packet(data, self),
        }
    }
}

// Backfill the variable-length QMI field after writing its protobuf
// directly to the final caller buffer. No second maximum-sized payload.
fn qmi_request(
    dst: &mut [u8],
    transaction: u16,
    jumbo: bool,
    request: Request<'_>,
) -> Result<usize> {
    const OFFSET: usize = qmi::HEADER + qmi::TLV_HEADER + 2;
    let n = {
        let mut w = Writer::new(dst.get_mut(OFFSET..).ok_or(STORAGE)?);
        request.write(&mut w).map_err(encode)?;
        w.len()
    };
    if n > MAX_REQUEST {
        return Err(LENGTH);
    }
    let count = n as u16;
    let end = OFFSET + n;
    dst[7] = 1;
    dst[8..10].copy_from_slice(&(count + 2).to_le_bytes());
    dst[10..12].copy_from_slice(&count.to_le_bytes());
    dst.get_mut(end..end + 4)
        .ok_or(STORAGE)?
        .copy_from_slice(&[0x10, 1, 0, u8::from(jumbo)]);
    Header::request(transaction, COMMAND)
        .write(dst, end + 4 - qmi::HEADER)
        .map_err(head)
}
pub(crate) fn counted(data: &[u8], limit: usize) -> Result<&[u8]> {
    let &[lo, hi, ref body @ ..] = data else {
        return Err(ENVELOPE);
    };
    if body.len() > limit || body.len() != usize::from(u16::from_le_bytes([lo, hi])) {
        return Err(ENVELOPE);
    }
    Ok(body)
}
fn qmi_packet(data: &[u8], jumbo: bool) -> Result<Incoming<'_>> {
    let msg = Qmi::parse(data).map_err(frame)?;
    let transaction = Some(msg.header.transaction);
    match (msg.header.kind, msg.header.id) {
        (Kind::Response, COMMAND) => {
            msg.validate(&[2], &[0x10, 0x11]).map_err(frame)?;
            Ok(Incoming::Reply(Reply {
                transaction,
                status: msg.status().map_err(frame)?,
                client: msg
                    .get(0x10)
                    .map_err(frame)?
                    .map(|_| msg.u64(0x10))
                    .transpose()
                    .map_err(frame)?,
                result: msg
                    .get(0x11)
                    .map_err(frame)?
                    .map(|_| msg.u32(0x11))
                    .transpose()
                    .map_err(frame)?,
            }))
        }
        (Kind::Response, VERSION) => {
            // v01 defines only the optional version payload. A QMI framework
            // error such as an unsupported message carries the standard status.
            msg.validate(&[], &[2, 0x10]).map_err(frame)?;
            let status = if msg.get(2).map_err(frame)?.is_some() {
                msg.status().map_err(frame)?
            } else {
                Status::OK
            };
            let version = if let Some(v) = msg.get(0x10).map_err(frame)? {
                Version::parse(Message::parse(counted(v, MAX_REQUEST)?).map_err(decode)?)
                    .map_err(decode)?
            } else {
                Version::default()
            };
            Ok(Incoming::Version(Versions {
                transaction,
                status,
                version,
            }))
        }
        (Kind::Indication, REPORT | JUMBO) => {
            let large = msg.header.id == JUMBO;
            if large && !jumbo {
                return Err(ENVELOPE);
            }
            msg.validate(&[1, 2], &[]).map_err(frame)?;
            let client = msg.u64(1).map_err(frame)?;
            let bytes = counted(
                msg.bytes(2).map_err(frame)?,
                if large { MAX_JUMBO } else { MAX_REPORT },
            )?;
            Ok(Incoming::Report(Report {
                client,
                batch: Batch::parse(bytes).map_err(decode)?,
                jumbo: large,
            }))
        }
        _ => Err(ENVELOPE),
    }
}
fn direct_packet(data: &[u8], protocol: Protocol) -> Result<Incoming<'_>> {
    let mut fields = Message::parse(data).map_err(decode)?.fields();
    let f = fields.next().ok_or(ENVELOPE)?;
    if fields.next().is_some() {
        return Err(ENVELOPE);
    }
    let m = f.value.message().map_err(decode)?;
    let fixed = |slot| {
        m.unique(slot)
            .and_then(|v| v.map(Value::fixed32).transpose())
            .map_err(decode)
    };
    let handle = || fixed(1)?.ok_or(ENVELOPE);
    Ok(match f.number {
        0x40 => {
            let glink = protocol == Protocol::Glink;
            Incoming::Connected(Link {
                handle: handle()?,
                request: if glink { fixed(2)? } else { None },
                indication: if glink { fixed(3)? } else { None },
            })
        }
        0x41 => Incoming::Reply(Reply {
            transaction: None,
            status: Status::OK,
            client: Some(u64::from(handle()?)),
            result: m
                .unique(2)
                .and_then(|v| v.map(Value::uint32).transpose())
                .map_err(decode)?,
        }),
        0x42 => {
            let batch = m
                .unique(2)
                .map_err(decode)?
                .ok_or(ENVELOPE)?
                .bytes()
                .map_err(decode)?;
            Incoming::Report(Report {
                client: u64::from(handle()?),
                batch: Batch::parse(batch).map_err(decode)?,
                jumbo: false,
            })
        }
        0x43 if protocol == Protocol::Ipc => {
            let v = m
                .unique(1)
                .map_err(decode)?
                .ok_or(ENVELOPE)?
                .message()
                .map_err(decode)?;
            Incoming::Version(Versions {
                transaction: None,
                status: Status::OK,
                version: Version::parse(v).map_err(decode)?,
            })
        }
        _ => return Err(ENVELOPE),
    })
}
