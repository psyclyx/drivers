//! Firmware installation acknowledgments with optional extended rule IDs.
use super::Indices;
use crate::{
    Builder, Header, Kind, Message, ServiceError, ServiceResult,
    ipa::{self, NOTIFY},
    packed::Words,
    service,
};
/// Filter installation notification.
#[derive(Clone, Copy, Debug)]
pub struct Installed<'a> {
    /// Source endpoint.
    pub source: u32,
    /// Installation succeeded.
    pub success: bool,
    /// Legacy handle and index pairs.
    pub indices: Indices<'a>,
    /// Embedded pipe.
    pub embedded: Option<u32>,
    /// Retain packet header.
    pub retain: Option<bool>,
    /// Embedded call multiplexing ID.
    pub mux: Option<u32>,
    /// Number of IPv4 filters.
    pub ipv4: Option<u32>,
    /// Number of IPv6 filters.
    pub ipv6: Option<u32>,
    /// Start of IPv4 filters.
    pub start_v4: Option<u32>,
    /// Start of IPv6 filters.
    pub start_v6: Option<u32>,
    /// Installed rule IDs, up to 64.
    pub ids: Option<Words<'a>>,
    /// Destination endpoint IDs.
    pub destinations: Option<Words<'a>>,
    /// Extended installed rule IDs, up to 256.
    pub extended: Option<Words<'a>>,
}

impl<'a> Installed<'a> {
    /// Successful notification with an initially empty handle list.
    pub const fn new(source: u32) -> Self {
        Self {
            source,
            success: true,
            indices: Indices::new(&[]),
            embedded: None,
            retain: None,
            mux: None,
            ipv4: None,
            ipv6: None,
            start_v4: None,
            start_v6: None,
            ids: None,
            destinations: None,
            extended: None,
        }
    }
    /// Write a notification request, preserving the mandatory empty list when unused.
    pub fn write(self, dst: &mut [u8], transaction: u16) -> ServiceResult<usize> {
        let mut w = Builder::new(dst, Header::request(transaction, NOTIFY))?;
        w.u32(1, self.source)?;
        w.u16(2, u16::from(!self.success))?;
        self.indices.write(&mut w, 3, 64)?;
        if let Some(v) = self.embedded {
            w.u32(0x10, v)?;
        }
        if let Some(v) = self.retain {
            w.u8(0x11, u8::from(v))?;
        }
        for (tag, value) in [
            (0x12, self.mux),
            (0x13, self.ipv4),
            (0x14, self.ipv6),
            (0x15, self.start_v4),
            (0x16, self.start_v6),
        ] {
            if let Some(v) = value {
                w.u32(tag, v)?;
            }
        }
        if let Some(v) = self.ids {
            v.write(&mut w, 0x17, 64)?;
        }
        if let Some(v) = self.destinations {
            v.write(&mut w, 0x18, 8)?;
        }
        if let Some(v) = self.extended {
            v.write(&mut w, 0x19, 256)?;
        }
        Ok(w.finish()?)
    }
    /// Parse a filter installation notification.
    pub fn parse(msg: Message<'a>) -> ServiceResult<Self> {
        service::expect(msg, Kind::Request, NOTIFY)?;
        msg.validate(
            &[1, 2, 3],
            &[0x10, 0x11, 0x12, 0x13, 0x14, 0x15, 0x16, 0x17, 0x18, 0x19],
        )?;
        Ok(Self {
            source: msg.u32(1)?,
            success: match msg.u16(2)? {
                0 => true,
                1 => false,
                _ => return Err(ServiceError::Value(2)),
            },
            indices: Indices::parse(msg.bytes(3)?, 3, 64)?,
            embedded: msg.optional_u32(0x10)?,
            retain: ipa::flag(msg, 0x11)?,
            mux: msg.optional_u32(0x12)?,
            ipv4: msg.optional_u32(0x13)?,
            ipv6: msg.optional_u32(0x14)?,
            start_v4: msg.optional_u32(0x15)?,
            start_v6: msg.optional_u32(0x16)?,
            ids: Words::optional(msg, 0x17, 64)?,
            destinations: Words::optional(msg, 0x18, 8)?,
            extended: Words::optional(msg, 0x19, 256)?,
        })
    }
}
