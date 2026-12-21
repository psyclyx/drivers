//! CHRE endpoint discovery, sessions and delivery reports.
use super::{Delivery, HubInfo, Item, Sequence};
use flatbuffers::{Builder, Error, Field, Offset, Result, Table};

/// Vendor hub description.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct VendorHub<'a> {
    /// Hub name bytes.
    pub name: &'a [u8],
    /// Version.
    pub version: u32,
    /// Additional vendor fields.
    pub extended: &'a [u8],
}
impl<'a> Item<'a> for VendorHub<'a> {
    fn read(t: Table<'a>) -> Result<Self> {
        Ok(Self {
            name: t.bytes(0)?.unwrap_or_default(),
            version: t.scalar(1, 0)?,
            extended: t.bytes(2)?.unwrap_or_default(),
        })
    }
    fn write(self, b: &mut Builder<'_>) -> Result<Offset> {
        let name = b.bytes(self.name)?;
        let extended = b.bytes(self.extended)?;
        b.table(&[
            name.into(),
            Field::U32(self.version).when(self.version != 0),
            extended.into(),
        ])
    }
}

/// Hub details union.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Details<'a> {
    /// No description.
    None,
    /// CHRE platform.
    Chre(HubInfo<'a>),
    /// Vendor-specific hub.
    Vendor(VendorHub<'a>),
}
/// Message hub identity.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Hub<'a> {
    /// Hub ID.
    pub id: i64,
    /// Platform details.
    pub details: Details<'a>,
}
impl<'a> Item<'a> for Hub<'a> {
    fn read(t: Table<'a>) -> Result<Self> {
        let details = match t.scalar(1, 0u8)? {
            0 if !t.has(2)? => Details::None,
            1 => Details::Chre(HubInfo::read(t.required_table(2)?)?),
            2 => Details::Vendor(VendorHub::read(t.required_table(2)?)?),
            _ => return Err(Error::Identifier),
        };
        Ok(Self {
            id: t.scalar(0, 0)?,
            details,
        })
    }
    fn write(self, b: &mut Builder<'_>) -> Result<Offset> {
        let (tag, data) = match self.details {
            Details::None => (0, None),
            Details::Chre(v) => (1, Some(v.write(b)?)),
            Details::Vendor(v) => (2, Some(v.write(b)?)),
        };
        b.table(&[
            Field::I64(self.id),
            Field::U8(tag).when(tag != 0),
            data.into(),
        ])
    }
}
/// Endpoint within a hub.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct EndpointId {
    /// Hub ID.
    pub hub: i64,
    /// Hub-local endpoint ID.
    pub endpoint: i64,
}
impl<'a> Item<'a> for EndpointId {
    fn read(t: Table<'a>) -> Result<Self> {
        Ok(Self {
            hub: t.scalar(0, 0)?,
            endpoint: t.scalar(1, 0)?,
        })
    }
    fn write(self, b: &mut Builder<'_>) -> Result<Offset> {
        b.table(&[
            Field::I64(self.hub).when(self.hub != 0),
            Field::I64(self.endpoint).when(self.endpoint != 0),
        ])
    }
}

/// Endpoint kind. Unknown values retain the wire byte.
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq)]
#[repr(transparent)]
pub struct EndpointType(pub u8);
impl EndpointType {
    /// Invalid.
    pub const INVALID: Self = Self(0);
    /// Host framework.
    pub const FRAMEWORK: Self = Self(1);
    /// Android application.
    pub const APP: Self = Self(2);
    /// Native process.
    pub const NATIVE: Self = Self(3);
    /// CHRE nanoapp.
    pub const NANOAPP: Self = Self(4);
    /// Generic endpoint.
    pub const GENERIC: Self = Self(5);
}

/// RPC descriptor format. Unknown values retain the wire byte.
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq)]
#[repr(transparent)]
pub struct Format(pub u8);
impl Format {
    /// Custom.
    pub const CUSTOM: Self = Self(0);
    /// Stable AIDL.
    pub const AIDL: Self = Self(1);
    /// Pigweed RPC.
    pub const PW_RPC: Self = Self(2);
}

/// Endpoint service descriptor.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Service<'a> {
    /// RPC format.
    pub format: Format,
    /// Binary service descriptor.
    pub descriptor: &'a [u8],
    /// Major interface version.
    pub major: u32,
    /// Minor interface version.
    pub minor: u32,
}
impl<'a> Item<'a> for Service<'a> {
    fn read(t: Table<'a>) -> Result<Self> {
        Ok(Self {
            format: Format(t.scalar(0, 0)?),
            descriptor: t.bytes(1)?.unwrap_or_default(),
            major: t.scalar(2, 0)?,
            minor: t.scalar(3, 0)?,
        })
    }
    fn write(self, b: &mut Builder<'_>) -> Result<Offset> {
        let descriptor = b.bytes(self.descriptor)?;
        b.table(&[
            Field::U8(self.format.0).when(self.format.0 != 0),
            descriptor.into(),
            Field::U32(self.major).when(self.major != 0),
            Field::U32(self.minor).when(self.minor != 0),
        ])
    }
}

/// Registered endpoint.
#[derive(Clone, Copy, Debug)]
pub struct Endpoint<'a> {
    /// Full endpoint ID.
    pub id: EndpointId,
    /// Endpoint type.
    pub kind: EndpointType,
    /// Name bytes.
    pub name: &'a [u8],
    /// Endpoint version.
    pub version: u32,
    /// Required permissions.
    pub permissions: u32,
    /// Service descriptors.
    pub services: Sequence<'a, Service<'a>>,
}
impl<'a> Item<'a> for Endpoint<'a> {
    fn read(t: Table<'a>) -> Result<Self> {
        Ok(Self {
            id: EndpointId::read(t.required_table(0)?)?,
            kind: EndpointType(t.scalar(1, 0)?),
            name: t.bytes(2)?.unwrap_or_default(),
            version: t.scalar(3, 0)?,
            permissions: t.scalar(4, 0)?,
            services: Sequence::read(t, 5, false)?,
        })
    }
    fn write(self, b: &mut Builder<'_>) -> Result<Offset> {
        let id = self.id.write(b)?;
        let name = b.bytes(self.name)?;
        let services = self.services.write(b)?;
        b.table(&[
            id.into(),
            Field::U8(self.kind.0).when(self.kind.0 != 0),
            name.into(),
            Field::U32(self.version).when(self.version != 0),
            Field::U32(self.permissions).when(self.permissions != 0),
            services.into(),
        ])
    }
}

/// Known message hubs and endpoints.
#[derive(Clone, Copy, Debug)]
pub struct Directory<'a> {
    /// Advertised message hubs.
    pub hubs: Sequence<'a, Hub<'a>>,
    /// Advertised endpoints.
    pub endpoints: Sequence<'a, Endpoint<'a>>,
}
impl<'a> Item<'a> for Directory<'a> {
    fn read(t: Table<'a>) -> Result<Self> {
        Ok(Self {
            hubs: Sequence::read(t, 0, false)?,
            endpoints: Sequence::read(t, 1, false)?,
        })
    }
    fn write(self, b: &mut Builder<'_>) -> Result<Offset> {
        let hubs = self.hubs.write(b)?;
        let endpoints = self.endpoints.write(b)?;
        b.table(&[hubs.into(), endpoints.into()])
    }
}

/// Request an endpoint session.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct OpenSession<'a> {
    /// Session ID.
    pub id: u16,
    /// Initiator.
    pub from: EndpointId,
    /// Recipient.
    pub to: EndpointId,
    /// Requested service descriptor.
    pub descriptor: &'a [u8],
}
impl<'a> Item<'a> for OpenSession<'a> {
    fn read(t: Table<'a>) -> Result<Self> {
        Ok(Self {
            id: t.scalar(0, 0)?,
            from: EndpointId::read(t.required_table(1)?)?,
            to: EndpointId::read(t.required_table(2)?)?,
            descriptor: t.bytes(3)?.unwrap_or_default(),
        })
    }
    fn write(self, b: &mut Builder<'_>) -> Result<Offset> {
        let from = self.from.write(b)?;
        let to = self.to.write(b)?;
        let descriptor = b.bytes(self.descriptor)?;
        b.table(&[
            Field::U16(self.id).when(self.id != 0),
            from.into(),
            to.into(),
            descriptor.into(),
        ])
    }
}

/// Session termination reason. Unknown values retain the wire byte.
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq)]
#[repr(transparent)]
pub struct Reason(pub u8);
impl Reason {
    /// Unspecified reason.
    pub const UNSPECIFIED: Self = Self(0);
    /// No memory.
    pub const NO_MEMORY: Self = Self(1);
    /// Timed out.
    pub const TIMEOUT: Self = Self(2);
    /// Open request rejected.
    pub const REJECTED: Self = Self(3);
    /// Close requested.
    pub const CLOSED: Self = Self(4);
    /// Invalid endpoint.
    pub const INVALID: Self = Self(5);
    /// Endpoint disappeared.
    pub const GONE: Self = Self(6);
    /// Endpoint crashed.
    pub const CRASHED: Self = Self(7);
    /// Hub reset.
    pub const RESET: Self = Self(8);
}

/// Closed session or rejected request.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct SessionClosed {
    /// Session ID.
    pub id: u16,
    /// Close reason.
    pub reason: Reason,
}
impl<'a> Item<'a> for SessionClosed {
    fn read(t: Table<'a>) -> Result<Self> {
        Ok(Self {
            id: t.scalar(0, 0)?,
            reason: Reason(t.scalar(1, 0)?),
        })
    }
    fn write(self, b: &mut Builder<'_>) -> Result<Offset> {
        b.table(&[
            Field::U16(self.id).when(self.id != 0),
            Field::U8(self.reason.0).when(self.reason.0 != 0),
        ])
    }
}

/// Endpoint session data.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct SessionMessage<'a> {
    /// Session ID.
    pub id: u16,
    /// Endpoint-defined message number.
    pub kind: u32,
    /// Required permissions.
    pub permissions: u32,
    /// Application data.
    pub data: &'a [u8],
    /// Delivery flags.
    pub flags: u32,
    /// Sequence number.
    pub sequence: u32,
}
impl<'a> Item<'a> for SessionMessage<'a> {
    fn read(t: Table<'a>) -> Result<Self> {
        Ok(Self {
            id: t.scalar(0, 0)?,
            kind: t.scalar(1, 0)?,
            permissions: t.scalar(2, 0)?,
            data: t.bytes(3)?.unwrap_or_default(),
            flags: t.scalar(4, 0)?,
            sequence: t.scalar(5, 0)?,
        })
    }
    fn write(self, b: &mut Builder<'_>) -> Result<Offset> {
        let data = b.bytes(self.data)?;
        b.table(&[
            Field::U16(self.id).when(self.id != 0),
            Field::U32(self.kind).when(self.kind != 0),
            Field::U32(self.permissions).when(self.permissions != 0),
            data.into(),
            Field::U32(self.flags).when(self.flags != 0),
            Field::U32(self.sequence).when(self.sequence != 0),
        ])
    }
}

impl SessionMessage<'_> {
    /// Request a delivery status within one second.
    pub const ACK: u32 = 1;
    /// Whether this message requires a delivery report.
    pub const fn reliable(self) -> bool {
        self.flags & Self::ACK != 0
    }
}
/// Endpoint delivery status.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct SessionDelivery {
    /// Session ID.
    pub id: u16,
    /// Reliable message result.
    pub delivery: Delivery,
}
impl<'a> Item<'a> for SessionDelivery {
    fn read(t: Table<'a>) -> Result<Self> {
        Ok(Self {
            id: t.scalar(0, 0)?,
            delivery: Delivery::read(t.required_table(1)?)?,
        })
    }
    fn write(self, b: &mut Builder<'_>) -> Result<Offset> {
        let delivery = self.delivery.write(b)?;
        b.table(&[Field::U16(self.id).when(self.id != 0), delivery.into()])
    }
}
