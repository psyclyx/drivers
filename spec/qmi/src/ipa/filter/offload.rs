//! Uplink firewall and connection offload.
use super::{Handles, Matches, Rules, indices};
use crate::{
    Builder, Error, Header, Kind, Message, ServiceError, ServiceResult,
    ipa::{self, ADD, FIREWALL, REMOVE, put, word},
    packed::{Array, Record, Words},
    service,
};
/// Uplink firewall classifier.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct FirewallRule {
    /// IP family.
    pub family: u32,
    /// Packet comparison fields.
    pub matches: Matches,
}

impl Record<154> for FirewallRule {
    fn read(b: &[u8; 154], tag: u8) -> ServiceResult<Self> {
        Ok(Self {
            family: word(b, 0),
            matches: Matches::read(b.last_chunk().ok_or(Error::Width(tag))?, tag)?,
        })
    }
    fn write(&self, b: &mut [u8; 154], tag: u8) -> ServiceResult<()> {
        put(b, 0, self.family);
        self.matches
            .write(b.last_chunk_mut().ok_or(Error::Width(tag))?, tag)
    }
}
/// Uplink firewall entries.
pub type FirewallRules<'a> = Array<'a, FirewallRule, 154>;
/// Uplink firewall change request.
#[derive(Clone, Copy, Debug)]
pub struct Firewall<'a> {
    /// Firewall rules.
    pub rules: FirewallRules<'a>,
    /// Multiplexer ID.
    pub mux: u32,
    /// Disable firewall.
    pub disable: Option<bool>,
    /// Rules select blocked traffic.
    pub blacklist: Option<bool>,
}

impl<'a> Firewall<'a> {
    /// Encode a firewall request.
    pub fn write(self, dst: &mut [u8], transaction: u16) -> ServiceResult<usize> {
        let mut w = Builder::new(dst, Header::request(transaction, FIREWALL))?;
        self.rules.write(&mut w, 1, 64)?;
        w.u32(2, self.mux)?;
        if let Some(v) = self.disable {
            w.u8(0x10, u8::from(v))?;
        }
        if let Some(v) = self.blacklist {
            w.u8(0x11, u8::from(v))?;
        }
        Ok(w.finish()?)
    }
    /// Decode a firewall request.
    pub fn parse(msg: Message<'a>) -> ServiceResult<Self> {
        service::expect(msg, Kind::Request, FIREWALL)?;
        msg.validate(&[1, 2], &[0x10, 0x11])?;
        Ok(Self {
            rules: FirewallRules::parse(msg.bytes(1)?, 1, 64)?,
            mux: msg.u32(2)?,
            disable: ipa::flag(msg, 0x10)?,
            blacklist: ipa::flag(msg, 0x11)?,
        })
    }
}
/// Asynchronous firewall installation result.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct FirewallStatus {
    /// Installation succeeded.
    pub success: bool,
    /// Multiplexer ID.
    pub mux: u32,
}

impl FirewallStatus {
    /// Emit the final status indication.
    pub fn indicate(self, dst: &mut [u8], transaction: u16) -> ServiceResult<usize> {
        let mut w = Builder::new(
            dst,
            Header {
                kind: Kind::Indication,
                transaction,
                id: FIREWALL,
            },
        )?;
        let bytes = w.reserve(1, 8)?;
        put(bytes, 0, u32::from(!self.success));
        put(bytes, 4, self.mux);
        Ok(w.finish()?)
    }
    /// Read the final status indication.
    pub fn parse(msg: Message<'_>) -> ServiceResult<Self> {
        service::expect(msg, Kind::Indication, FIREWALL)?;
        msg.validate(&[1], &[])?;
        let b = msg.array::<8>(1)?;
        Ok(Self {
            success: match word(&b, 0) {
                0 => true,
                1 => false,
                _ => return Err(ServiceError::Value(1)),
            },
            mux: word(&b, 4),
        })
    }
}
/// Connection offload request.
#[derive(Clone, Copy, Debug, Default)]
pub struct Add<'a> {
    /// IPv4 filter count.
    pub ipv4: Option<u32>,
    /// IPv6 filter count.
    pub ipv6: Option<u32>,
    /// Translation rule indices.
    pub xlat: Option<Words<'a>>,
    /// Connection rules.
    pub rules: Option<Rules<'a>>,
    /// Multiplexer ID.
    pub mux: Option<u32>,
    /// Request the default MHI path.
    pub default_mhi: Option<bool>,
}

impl<'a> Add<'a> {
    fn check(self) -> ServiceResult<()> {
        indices(self.xlat, self.rules.map_or(0, Rules::len), 0x12)
    }
    /// Build an offload request.
    pub fn write(self, dst: &mut [u8], transaction: u16) -> ServiceResult<usize> {
        self.check()?;
        let mut w = Builder::new(dst, Header::request(transaction, ADD))?;
        if let Some(v) = self.ipv4 {
            w.u32(0x10, v)?;
        }
        if let Some(v) = self.ipv6 {
            w.u32(0x11, v)?;
        }
        if let Some(v) = self.xlat {
            v.write(&mut w, 0x12, 64)?;
        }
        if let Some(v) = self.rules {
            v.write(&mut w, 0x13, 64)?;
        }
        if let Some(v) = self.mux {
            w.u32(0x14, v)?;
        }
        if let Some(v) = self.default_mhi {
            w.u8(0x15, u8::from(v))?;
        }
        Ok(w.finish()?)
    }
    /// Parse an offload request.
    pub fn parse(msg: Message<'a>) -> ServiceResult<Self> {
        service::expect(msg, Kind::Request, ADD)?;
        msg.validate(&[], &[0x10, 0x11, 0x12, 0x13, 0x14, 0x15])?;
        let request = Self {
            ipv4: msg.optional_u32(0x10)?,
            ipv6: msg.optional_u32(0x11)?,
            xlat: Words::optional(msg, 0x12, 64)?,
            rules: Rules::optional(msg, 0x13, 64)?,
            mux: msg.optional_u32(0x14)?,
            default_mhi: ipa::flag(msg, 0x15)?,
        };
        request.check()?;
        Ok(request)
    }
}
/// Connection offload removal request.
#[derive(Clone, Copy, Debug, Default)]
pub struct Remove<'a> {
    /// Connections to remove.
    pub handles: Option<Handles<'a>>,
    /// Withdraw every connection.
    pub all: Option<bool>,
}

impl<'a> Remove<'a> {
    /// Build an offload removal request.
    pub fn write(self, dst: &mut [u8], transaction: u16) -> ServiceResult<usize> {
        let mut w = Builder::new(dst, Header::request(transaction, REMOVE))?;
        if let Some(v) = self.handles {
            v.write(&mut w, 0x10, 64)?;
        }
        if let Some(v) = self.all {
            w.u8(0x11, u8::from(v))?;
        }
        Ok(w.finish()?)
    }
    /// Read an offload removal request.
    pub fn parse(msg: Message<'a>) -> ServiceResult<Self> {
        service::expect(msg, Kind::Request, REMOVE)?;
        msg.validate(&[], &[0x10, 0x11])?;
        Ok(Self {
            handles: Handles::optional(msg, 0x10, 64)?,
            all: ipa::flag(msg, 0x11)?,
        })
    }
}
