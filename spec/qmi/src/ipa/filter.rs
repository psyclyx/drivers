//! Embedded filter installation, notifications and uplink firewall requests.
//! linux: ipa_v3/ipa_qmi_service_v01.c. The QMI v01 family and action
//! fields are raw enum values because firmware also uses hardware encodings.
mod matches;
mod notify;
mod offload;
use super::{ADD, EXTENDED, INSTALL, put, word};
use crate::{
    Builder, Error, Header, Kind, Message, RESPONSE, ServiceError, ServiceResult, Status,
    packed::{Array, Record, Words},
    service,
};
pub use matches::{Masked, Matches, Range, Wide};
pub use notify::Installed;
pub use offload::{Add, Firewall, FirewallRule, FirewallRules, FirewallStatus, Remove};

/// Classifier specification.
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq)]
pub struct Rule {
    /// IP type, convention selected by the negotiated service ABI.
    pub family: u32,
    /// Filter comparisons.
    pub matches: Matches,
    /// Filter action.
    pub action: u32,
    /// Route table index.
    pub route: Option<u32>,
    /// Multiplexer ID.
    pub mux: Option<u32>,
    /// Rule ID or filter identifier in legacy requests.
    pub id: u32,
    /// Hashable rule.
    pub hashed: bool,
}

/// Pre-extension filter, with identifier before the classifier.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Legacy(pub Rule);
impl Rule {
    fn read_common(b: &[u8; 168], tag: u8) -> ServiceResult<Self> {
        let matches = Matches::read(b[4..154].try_into().map_err(|_| Error::Width(tag))?, tag)?;
        let rule = Self {
            family: word(b, 0),
            matches,
            action: word(b, 154),
            route: service::boolean(b[158], tag)?.then(|| word(b, 159)),
            mux: service::boolean(b[163], tag)?.then(|| word(b, 164)),
            id: 0,
            hashed: false,
        };
        rule.validate(tag)?;
        Ok(rule)
    }
    fn validate(&self, tag: u8) -> ServiceResult<()> {
        if self.family > 3 || self.action > 4 || self.mux.is_some_and(|m| m > 255) {
            return Err(ServiceError::Value(tag));
        }
        Ok(())
    }
    fn common(&self, b: &mut [u8; 168], tag: u8) -> ServiceResult<()> {
        self.validate(tag)?;
        b.fill(0);
        put(b, 0, self.family);
        self.matches.write(
            (&mut b[4..154]).try_into().map_err(|_| Error::Width(tag))?,
            tag,
        )?;
        put(b, 154, self.action);
        if let Some(v) = self.route {
            b[158] = 1;
            put(b, 159, v);
        }
        if let Some(v) = self.mux {
            b[163] = 1;
            put(b, 164, v);
        }
        Ok(())
    }
}
impl Record<173> for Rule {
    fn read(b: &[u8; 173], tag: u8) -> ServiceResult<Self> {
        Ok(Self {
            id: word(b, 168),
            hashed: service::boolean(b[172], tag)?,
            ..Self::read_common(b.first_chunk().ok_or(Error::Width(tag))?, tag)?
        })
    }
    fn write(&self, b: &mut [u8; 173], tag: u8) -> ServiceResult<()> {
        self.common(b.first_chunk_mut().ok_or(Error::Width(tag))?, tag)?;
        put(b, 168, self.id);
        b[172] = u8::from(self.hashed);
        Ok(())
    }
}
impl Record<172> for Legacy {
    fn read(b: &[u8; 172], tag: u8) -> ServiceResult<Self> {
        Ok(Self(Rule {
            id: word(b, 0),
            ..Rule::read_common(b.last_chunk().ok_or(Error::Width(tag))?, tag)?
        }))
    }
    fn write(&self, b: &mut [u8; 172], tag: u8) -> ServiceResult<()> {
        if self.0.hashed {
            return Err(ServiceError::Value(tag));
        }
        put(b, 0, self.0.id);
        self.0
            .common(b.last_chunk_mut().ok_or(Error::Width(tag))?, tag)
    }
}
/// Extended rule list.
pub type Rules<'a> = Array<'a, Rule, 173>;
/// Mutually exclusive filter list representations.
#[derive(Clone, Copy, Debug)]
pub enum List<'a> {
    /// Filter handles, no hashability flag.
    Legacy(Array<'a, Legacy, 172>),
    /// Extended rule with optional hashability.
    Extended(Rules<'a>),
    /// Extended rule with explicit pure ACK support.
    PureAck(Rules<'a>),
}
impl<'a> List<'a> {
    /// Number of filter specifications.
    pub const fn len(self) -> usize {
        match self {
            Self::Legacy(a) => a.len(),
            Self::Extended(a) | Self::PureAck(a) => a.len(),
        }
    }
    /// Empty installation list.
    pub const fn is_empty(self) -> bool {
        self.len() == 0
    }
    /// Access a validated rule independent of its original representation.
    pub fn get(self, index: usize) -> Option<Rule> {
        match self {
            Self::Legacy(a) => a.get(index).map(|v| v.0),
            Self::Extended(a) | Self::PureAck(a) => a.get(index),
        }
    }
    /// Iterate by value without allocating rule storage.
    pub fn iter(self) -> impl Iterator<Item = Rule> + 'a {
        (0..self.len()).filter_map(move |i| self.get(i))
    }
}
/// Filter installation request.
#[derive(Clone, Copy, Debug)]
pub struct Install<'a> {
    /// Use the extended message number.
    pub extended: bool,
    /// Filter specifications.
    pub list: List<'a>,
    /// Source endpoint.
    pub source: Option<u32>,
    /// IPv4 filter count.
    pub ipv4: Option<u32>,
    /// IPv6 filter count.
    pub ipv6: Option<u32>,
    /// Rules applying to translated packets.
    pub xlat: Option<Words<'a>>,
    /// Rules selected for the uplink firewall.
    pub firewall: Option<Words<'a>>,
}

fn indices(values: Option<Words<'_>>, count: usize, tag: u8) -> ServiceResult<()> {
    if let Some(v) = values
        && (v.len() > count || v.iter().any(|i| i as usize >= count))
    {
        return Err(ServiceError::Value(tag));
    }
    Ok(())
}
impl<'a> Install<'a> {
    /// Basic installation with a single list.
    pub const fn new(list: List<'a>) -> Self {
        Self {
            extended: false,
            list,
            source: None,
            ipv4: None,
            ipv6: None,
            xlat: None,
            firewall: None,
        }
    }
    /// Service-local request number.
    pub const fn id(self) -> u16 {
        if self.extended { EXTENDED } else { INSTALL }
    }
    fn validate(self) -> ServiceResult<()> {
        indices(self.xlat, self.list.len(), 0x14)?;
        indices(
            self.firewall,
            self.list.len(),
            if self.extended { 0x16 } else { 0x17 },
        )?;
        Ok(())
    }
    /// Build an installation request. A present zero-length list removes filters.
    pub fn write(self, dst: &mut [u8], transaction: u16) -> ServiceResult<usize> {
        self.validate()?;
        let mut w = Builder::new(dst, Header::request(transaction, self.id()))?;
        match (self.list, self.extended) {
            (List::Legacy(a), false) => a.write(&mut w, 0x10, 64)?,
            (List::Legacy(_), true) => return Err(ServiceError::Value(0x10)),
            (List::Extended(a), true) => a.write(&mut w, 0x10, 128)?,
            _ => {}
        }
        if let Some(v) = self.source {
            w.u32(0x11, v)?;
        }
        if let Some(v) = self.ipv4 {
            w.u32(0x12, v)?;
        }
        if let Some(v) = self.ipv6 {
            w.u32(0x13, v)?;
        }
        if let Some(v) = self.xlat {
            v.write(&mut w, 0x14, if self.extended { 128 } else { 64 })?;
        }
        match (self.list, self.extended) {
            (List::Extended(a), false) | (List::PureAck(a), true) => a.write(&mut w, 0x15, 64)?,
            (List::PureAck(a), false) => a.write(&mut w, 0x16, 64)?,
            _ => {}
        }
        if let Some(v) = self.firewall {
            v.write(&mut w, if self.extended { 0x16 } else { 0x17 }, 64)?;
        }
        Ok(w.finish()?)
    }
    /// Borrow a complete, validated installation. Reject competing list versions.
    pub fn parse(msg: Message<'a>) -> ServiceResult<Self> {
        service::expect(msg, Kind::Request, msg.header.id)?;
        let extended = match msg.header.id {
            EXTENDED => true,
            INSTALL => false,
            _ => return Err(ServiceError::Unexpected(msg.header)),
        };
        msg.validate(&[], &[0x10, 0x11, 0x12, 0x13, 0x14, 0x15, 0x16, 0x17])?;
        let list = match (
            msg.get(0x10)?,
            msg.get(0x15)?,
            if extended { None } else { msg.get(0x16)? },
        ) {
            (Some(v), None, None) if extended => List::Extended(Rules::parse(v, 0x10, 128)?),
            (Some(v), None, None) => List::Legacy(Array::parse(v, 0x10, 64)?),
            (None, Some(v), None) if extended => List::PureAck(Rules::parse(v, 0x15, 64)?),
            (None, Some(v), None) => List::Extended(Rules::parse(v, 0x15, 64)?),
            (None, None, Some(v)) => List::PureAck(Rules::parse(v, 0x16, 64)?),
            _ => return Err(ServiceError::Value(0x10)),
        };
        let request = Self {
            extended,
            list,
            source: msg.optional_u32(0x11)?,
            ipv4: msg.optional_u32(0x12)?,
            ipv6: msg.optional_u32(0x13)?,
            xlat: Words::optional(msg, 0x14, if extended { 128 } else { 64 })?,
            firewall: Words::optional(msg, if extended { 0x16 } else { 0x17 }, 64)?,
        };
        request.validate()?;
        Ok(request)
    }
}
/// Identifier to handle mapping.
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq)]
pub struct Handle {
    /// Original filter identifier.
    pub id: u32,
    /// Assigned handle.
    pub handle: u32,
}
impl Record<8> for Handle {
    fn read(b: &[u8; 8], _: u8) -> ServiceResult<Self> {
        Ok(Self {
            id: word(b, 0),
            handle: word(b, 4),
        })
    }
    fn write(&self, b: &mut [u8; 8], _: u8) -> ServiceResult<()> {
        put(b, 0, self.id);
        put(b, 4, self.handle);
        Ok(())
    }
}
/// A counted array of identifier to handle mapping records.
pub type Handles<'a> = Array<'a, Handle, 8>;

/// Handle to table index mapping.
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq)]
pub struct Index {
    /// Assigned handle.
    pub handle: u32,
    /// Hardware filter index.
    pub index: u32,
}
impl Record<8> for Index {
    fn read(b: &[u8; 8], _: u8) -> ServiceResult<Self> {
        Ok(Self {
            handle: word(b, 0),
            index: word(b, 4),
        })
    }
    fn write(&self, b: &mut [u8; 8], _: u8) -> ServiceResult<()> {
        put(b, 0, self.handle);
        put(b, 4, self.index);
        Ok(())
    }
}
/// A counted array of handle to table index mapping records.
pub type Indices<'a> = Array<'a, Index, 8>;

/// Reply to INSTALL, EXTENDED or ADD.
#[derive(Clone, Copy, Debug)]
pub struct Response<'a> {
    /// Common result.
    pub status: Status,
    /// Handles paired with caller identifiers.
    pub handles: Option<Handles<'a>>,
    /// Accepted rule IDs.
    pub ids: Option<Words<'a>>,
}
impl<'a> Response<'a> {
    /// Emit an installation result.
    pub fn write(self, dst: &mut [u8], req: Header) -> ServiceResult<usize> {
        let mut w = super::response(dst, req, req.id, self.status)?;
        match req.id {
            INSTALL | ADD => {
                if let Some(v) = self.handles {
                    v.write(&mut w, 0x10, 64)?;
                }
                if let Some(v) = self.ids {
                    if req.id == ADD {
                        return Err(ServiceError::Value(0x11));
                    }
                    v.write(&mut w, 0x11, 64)?;
                }
            }
            EXTENDED => {
                if self.handles.is_some() {
                    return Err(ServiceError::Value(0x10));
                }
                if let Some(v) = self.ids {
                    v.write(&mut w, 0x10, 128)?;
                }
            }
            _ => return Err(ServiceError::Unexpected(req)),
        }
        Ok(w.finish()?)
    }
    /// Inspect an installation result.
    pub fn parse(msg: Message<'a>) -> ServiceResult<Self> {
        service::expect(msg, Kind::Response, msg.header.id)?;
        msg.validate(&[RESPONSE], &[0x10, 0x11])?;
        let (handles, ids) = match msg.header.id {
            INSTALL => (
                Handles::optional(msg, 0x10, 64)?,
                Words::optional(msg, 0x11, 64)?,
            ),
            ADD => (Handles::optional(msg, 0x10, 64)?, None),
            EXTENDED => (None, Words::optional(msg, 0x10, 128)?),
            _ => return Err(ServiceError::Unexpected(msg.header)),
        };
        Ok(Self {
            status: msg.status()?,
            handles,
            ids,
        })
    }
}
