//! Service discovery and follow-up frames. The over-the-air attribute
//! list uses an octet ID and a little-endian length with no padding.
use crate::{Invalid, Result};
use eth::MacAddr;
use hw::ByteSource;

/// One checked Wi-Fi Aware attribute.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Attribute<'a> {
    /// Attribute type.
    pub id: u8,
    /// Payload, excluding its three-byte header.
    pub data: &'a [u8],
}

/// Service descriptor including optional binding, filters and payload.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Descriptor<'a> {
    /// Service hash.
    pub hash: [u8; 6],
    /// Sender's service ID.
    pub instance: u8,
    /// Requesting service ID.
    pub requestor: u8,
    /// Service control including frame type in bits 0 and 1.
    pub control: u8,
    /// Optional binding bitmap.
    pub binding: Option<u16>,
    /// Optional matching filter.
    pub matching: Option<&'a [u8]>,
    /// Optional response filter.
    pub response: Option<&'a [u8]>,
    /// Optional service-specific information.
    pub info: Option<&'a [u8]>,
    /// Any remaining extension bytes.
    pub extension: &'a [u8],
}

fn field<'a>(data: &mut &'a [u8], enabled: bool) -> Result<Option<&'a [u8]>> {
    if !enabled {
        return Ok(None);
    }
    let (&n, bytes) = data.split_first().ok_or(Invalid::Event)?;
    let (v, rest) = bytes
        .split_at_checked(usize::from(n))
        .ok_or(Invalid::Event)?;
    *data = rest;
    Ok(Some(v))
}

impl<'a> Attribute<'a> {
    /// Parse NAN_ATTR_SVC_DESCRIPTOR. Return `None` for other attributes.
    pub fn descriptor(self) -> Result<Option<Descriptor<'a>>> {
        if self.id != 3 {
            return Ok(None);
        }
        let (v, mut rest) = self.data.split_at_checked(9).ok_or(Invalid::Event)?;
        let control = v[8];
        if control & 3 == 3 {
            return Err(Invalid::Event.into());
        }
        let binding = if control & 0x40 == 0 {
            None
        } else {
            let (bitmap, tail) = rest.split_at_checked(2).ok_or(Invalid::Event)?;
            rest = tail;
            Some(bitmap.u16_at(0))
        };
        Ok(Some(Descriptor {
            hash: v[..6].try_into().map_err(|_| Invalid::Event)?,
            instance: v[6],
            requestor: v[7],
            control,
            binding,
            matching: field(&mut rest, control & 4 != 0)?,
            response: field(&mut rest, control & 8 != 0)?,
            info: field(&mut rest, control & 16 != 0)?,
            extension: rest,
        }))
    }
}

/// The complete, prevalidated attribute list.
#[derive(Clone, Debug, PartialEq, Eq)]
pub struct Attributes<'a> {
    data: &'a [u8],
    count: u8,
}
impl<'a> Attributes<'a> {
    fn extract(&mut self) -> Option<Attribute<'a>> {
        let (head, tail) = self.data.split_at_checked(3)?;
        let (data, rest) = tail.split_at_checked(usize::from(head.u16_at(1)))?;
        self.data = rest;
        self.count -= 1;
        Some(Attribute { id: head[0], data })
    }

    /// Check that all declared records fit, including the optional
    /// fields of every service descriptor.
    pub fn parse(data: &'a [u8], count: u8) -> Result<Self> {
        let list = Self { data, count };
        let mut cursor = list.clone();
        while cursor.count != 0 {
            cursor.extract().ok_or(Invalid::Event)?.descriptor()?;
        }
        if !cursor.data.is_empty() {
            return Err(Invalid::Event.into());
        }
        Ok(list)
    }
}
impl<'a> Iterator for Attributes<'a> {
    type Item = Attribute<'a>;
    fn next(&mut self) -> Option<Self::Item> {
        if self.count == 0 {
            return None;
        }
        self.extract()
    }
    fn size_hint(&self) -> (usize, Option<usize>) {
        let n = usize::from(self.count);
        (n, Some(n))
    }
}
impl ExactSizeIterator for Attributes<'_> {}
impl core::iter::FusedIterator for Attributes<'_> {}

/// A match or peer follow-up including the original attributes.
#[derive(Clone, Debug, PartialEq, Eq)]
pub struct Message<'a> {
    /// Local service ID.
    pub local: u8,
    /// Peer service ID.
    pub remote: u8,
    /// Peer management address.
    pub peer: MacAddr,
    /// Received signal strength in dBm.
    pub rssi: i8,
    /// Original discovery frame attributes.
    pub attributes: Attributes<'a>,
}

impl<'a> Message<'a> {
    pub(super) fn parse(data: &'a [u8], follow: bool) -> Result<Self> {
        let (v, rest) = data.split_at_checked(12).ok_or(Invalid::Event)?;
        let (local, remote, addr) = if follow {
            (v[6], v[7], 0)
        } else {
            (v[1], v[0], 2)
        };
        let len = usize::from(v.u16_at(10));
        if len != rest.len() {
            return Err(Invalid::Event.into());
        }
        Ok(Self {
            local,
            remote,
            peer: super::mac(v, addr)?,
            rssi: v[8].cast_signed(),
            attributes: Attributes::parse(rest, v[9])?,
        })
    }
}
