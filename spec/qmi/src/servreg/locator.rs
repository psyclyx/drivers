//! Domain locator and registry database messages.
use super::name;
use crate::{
    Builder, Error, Header, Kind, Message, RESPONSE, ServiceError, ServiceResult, Status, service,
};
/// Locator QRTR service ID.
pub const SERVICE: u32 = 0x40;
/// Locator instance for applications processors.
pub const APPS: u32 = 1;
/// Subscribe to database changes.
pub const INDICATIONS: u16 = 0x20;
/// Fetch a page of domains offering a service.
pub const LOOKUP: u16 = 0x21;
/// Register a domain's services.
pub const REGISTER: u16 = 0x22;
/// Database changed indication.
pub const UPDATED: u16 = 0x23;
/// Maximum entries per message.
pub const MAX_ENTRIES: usize = 32;
/// Largest client lookup request, including QMI header.
pub const MAX_QUERY: usize = crate::HEADER + 74;
/// Largest service registration request.
pub const MAX_REQUEST: usize = crate::HEADER + 2439;
/// Largest reply to a domain list query.
pub const MAX_RESPONSE: usize = crate::HEADER + 2389;
/// One service or protection-domain record.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Entry<'a> {
    /// Service name or domain path.
    pub name: &'a [u8],
    /// Corresponding QRTR instance.
    pub instance: u32,
    /// Optional opaque service data.
    pub data: Option<u32>,
}
impl<'a> Entry<'a> {
    fn read(bytes: &'a [u8], tag: u8) -> ServiceResult<(Self, &'a [u8])> {
        let (&len, rest) = bytes.split_first().ok_or(Error::Width(tag))?;
        let (label, rest) = rest
            .split_at_checked(usize::from(len))
            .ok_or(Error::Width(tag))?;
        let (fields, tail) = rest.split_at_checked(9).ok_or(Error::Width(tag))?;
        let entry = Self {
            name: name(label, tag)?,
            instance: u32::from_le_bytes([fields[0], fields[1], fields[2], fields[3]]),
            data: service::boolean(fields[4], tag)?
                .then(|| u32::from_le_bytes([fields[5], fields[6], fields[7], fields[8]])),
        };
        Ok((entry, tail))
    }
    fn write(self, dst: &mut [u8]) {
        let n = self.name.len();
        dst[0] = n as u8;
        dst[1..=n].copy_from_slice(self.name);
        dst[1 + n..5 + n].copy_from_slice(&self.instance.to_le_bytes());
        dst[5 + n] = u8::from(self.data.is_some());
        dst[6 + n..10 + n].copy_from_slice(&self.data.unwrap_or(0).to_le_bytes());
    }
}
#[derive(Clone, Copy, Debug)]
enum Source<'a> {
    Host(&'a [Entry<'a>]),
    Wire(&'a [u8], u8),
}
/// A checked entry list backed by an input slice or borrowed TLV data.
/// The iterator decodes one record at a time without retaining a table.
#[derive(Clone, Copy, Debug)]
pub struct List<'a> {
    source: Source<'a>,
    count: usize,
}
impl<'a> List<'a> {
    /// Validate a list for service registration or a lookup response.
    pub fn new(entries: &'a [Entry<'a>]) -> ServiceResult<Self> {
        if entries.len() > MAX_ENTRIES {
            return Err(ServiceError::Value(2));
        }
        for entry in entries {
            name(entry.name, 2)?;
        }
        Ok(Self {
            source: Source::Host(entries),
            count: entries.len(),
        })
    }
    fn parse(bytes: &'a [u8], tag: u8) -> ServiceResult<Self> {
        let (&n, data) = bytes.split_first().ok_or(Error::Width(tag))?;
        let count = usize::from(n);
        if count > MAX_ENTRIES {
            return Err(ServiceError::Value(tag));
        }
        let mut rest = data;
        for _ in 0..count {
            rest = Entry::read(rest, tag)?.1;
        }
        if !rest.is_empty() {
            return Err(Error::Width(tag).into());
        }
        Ok(Self {
            source: Source::Wire(data, tag),
            count,
        })
    }
    /// Number of domain records.
    pub const fn len(self) -> usize {
        self.count
    }
    /// Whether the list has no records.
    pub const fn is_empty(self) -> bool {
        self.count == 0
    }
    /// Iterate decoded entries.
    pub fn iter(self) -> impl ExactSizeIterator<Item = Entry<'a>> {
        let mut source = self.source;
        (0..self.count).map(move |i| match source {
            Source::Host(entries) => entries[i],
            Source::Wire(bytes, tag) => {
                // parse() has validated every record and the exact terminal offset.
                let (entry, next) = Entry::read(bytes, tag).expect("validated list");
                source = Source::Wire(next, tag);
                entry
            }
        })
    }
    fn write(self, w: &mut Builder<'_>, tag: u8) -> ServiceResult<()> {
        let n = self.iter().map(|e| 10 + e.name.len()).sum::<usize>();
        let dst = w.reserve(tag, 1 + n)?;
        dst[0] = self.count as u8;
        let mut at = 1;
        for entry in self.iter() {
            let end = at + 10 + entry.name.len();
            entry.write(&mut dst[at..end]);
            at = end;
        }
        Ok(())
    }
}
impl PartialEq for List<'_> {
    fn eq(&self, other: &Self) -> bool {
        self.iter().eq(other.iter())
    }
}
impl Eq for List<'_> {}
/// Locator request.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Request<'a> {
    /// Change database indication registration. None omits the optional field.
    Indications(Option<bool>),
    /// Fetch a page starting at an optional absolute record index.
    Lookup {
        /// Service name.
        service: &'a [u8],
        /// Index of the first record.
        offset: Option<u32>,
    },
    /// Announce the services in this domain.
    Register {
        /// Domain path.
        domain: &'a [u8],
        /// Services offered by this domain.
        services: List<'a>,
    },
}
impl<'a> Request<'a> {
    /// Message number.
    pub const fn id(self) -> u16 {
        match self {
            Self::Indications(_) => INDICATIONS,
            Self::Lookup { .. } => LOOKUP,
            Self::Register { .. } => REGISTER,
        }
    }
    /// Write a complete locator request.
    pub fn write(self, dst: &mut [u8], transaction: u16) -> ServiceResult<usize> {
        let mut w = Builder::new(dst, Header::request(transaction, self.id()))?;
        match self {
            Self::Indications(value) => {
                if let Some(enable) = value {
                    w.u8(0x10, u8::from(enable))?;
                }
            }
            Self::Lookup { service, offset } => {
                w.bytes(1, name(service, 1)?)?;
                if let Some(at) = offset {
                    w.u32(0x10, at)?;
                }
            }
            Self::Register { domain, services } => {
                w.bytes(1, name(domain, 1)?)?;
                services.write(&mut w, 2)?;
            }
        }
        Ok(w.finish()?)
    }
    /// Decode and validate a request and all nested records.
    pub fn parse(msg: Message<'a>) -> ServiceResult<Self> {
        service::expect(msg, Kind::Request, msg.header.id)?;
        Ok(match msg.header.id {
            INDICATIONS => {
                msg.validate(&[], &[0x10])?;
                Self::Indications(if msg.get(0x10)?.is_some() {
                    Some(service::boolean(msg.u8(0x10)?, 0x10)?)
                } else {
                    None
                })
            }
            LOOKUP => {
                msg.validate(&[1], &[0x10])?;
                Self::Lookup {
                    service: name(msg.bytes(1)?, 1)?,
                    offset: msg.get(0x10)?.map(|_| msg.u32(0x10)).transpose()?,
                }
            }
            REGISTER => {
                msg.validate(&[1, 2], &[])?;
                Self::Register {
                    domain: name(msg.bytes(1)?, 1)?,
                    services: List::parse(msg.bytes(2)?, 2)?,
                }
            }
            _ => return Err(ServiceError::Unexpected(msg.header)),
        })
    }
}
/// Common result and optional lookup fields. The caller checks pagination
/// and revision consistency across messages.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Response<'a> {
    /// Common result.
    pub status: Status,
    /// Total number of matching domains.
    pub total: Option<u16>,
    /// Database revision for this page.
    pub revision: Option<u16>,
    /// Current page.
    pub domains: Option<List<'a>>,
}
fn lookup(header: Header) -> ServiceResult<bool> {
    match header.id {
        LOOKUP => Ok(true),
        INDICATIONS | REGISTER => Ok(false),
        _ => Err(ServiceError::Unexpected(header)),
    }
}
impl<'a> Response<'a> {
    /// Construct a reply with only a status.
    pub const fn status(status: Status) -> Self {
        Self {
            status,
            total: None,
            revision: None,
            domains: None,
        }
    }
    /// Encode a response with the same transaction and message ID.
    pub fn write(self, dst: &mut [u8], request: Header) -> ServiceResult<usize> {
        if request.kind != Kind::Request
            || !lookup(request)?
                && (self.total.is_some() || self.revision.is_some() || self.domains.is_some())
        {
            return Err(ServiceError::Unexpected(request));
        }
        let mut w = Builder::new(dst, request.response())?;
        w.status(self.status)?;
        if let Some(n) = self.total {
            w.u16(0x10, n)?;
        }
        if let Some(n) = self.revision {
            w.u16(0x11, n)?;
        }
        if let Some(list) = self.domains {
            list.write(&mut w, 0x12)?;
        }
        Ok(w.finish()?)
    }
    /// Decode a response and all present records.
    pub fn parse(msg: Message<'a>) -> ServiceResult<Self> {
        service::expect(msg, Kind::Response, msg.header.id)?;
        if !lookup(msg.header)? {
            msg.validate(&[RESPONSE], &[])?;
            return Ok(Self::status(msg.status()?));
        }
        msg.validate(&[RESPONSE], &[0x10, 0x11, 0x12])?;
        Ok(Self {
            status: msg.status()?,
            total: msg.get(0x10)?.map(|_| msg.u16(0x10)).transpose()?,
            revision: msg.get(0x11)?.map(|_| msg.u16(0x11)).transpose()?,
            domains: msg.get(0x12)?.map(|b| List::parse(b, 0x12)).transpose()?,
        })
    }
}
/// Write a database change indication.
pub fn update(dst: &mut [u8], transaction: u16) -> ServiceResult<usize> {
    Ok(Header {
        transaction,
        ..Header::indication(UPDATED)
    }
    .write(dst, 0)?)
}
/// Validate a database change indication.
pub fn updated(msg: Message<'_>) -> ServiceResult<()> {
    service::expect(msg, Kind::Indication, UPDATED)?;
    Ok(msg.validate(&[], &[])?)
}
