//! Owned service registry paths, kept independently of the response.
use crate::{Result, error::NAME};
use qmi::servreg::{self, locator::Entry};
/// Nonempty counted domain or service name without a terminator.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Name {
    bytes: [u8; servreg::NAME],
    len: u8,
}
impl Name {
    const EMPTY: Self = Self {
        bytes: [0; servreg::NAME],
        len: 0,
    };
    /// Validate and retain a lookup name.
    pub fn new(name: &[u8]) -> Result<Self> {
        let name = servreg::name(name, 1).map_err(|_| NAME)?;
        let mut value = Self::EMPTY;
        value.bytes[..name.len()].copy_from_slice(name);
        value.len = name.len() as u8;
        Ok(value)
    }
    /// Original name bytes, including all path components.
    pub fn bytes(&self) -> &[u8] {
        &self.bytes[..usize::from(self.len)]
    }
}
/// One resolved service location.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Domain {
    /// Protection-domain path.
    pub name: Name,
    /// Service notification instance, before QRTR packing.
    pub instance: u32,
    /// Optional registration-specific value.
    pub data: Option<u32>,
}

impl Domain {
    /// Unfilled caller storage. A listener requires a nonempty path.
    pub const EMPTY: Self = Self {
        name: Name::EMPTY,
        instance: 0,
        data: None,
    };
    /// Copy a validated reply or create a previously resolved domain.
    pub fn new(entry: Entry<'_>) -> Result<Self> {
        Ok(Self {
            name: Name::new(entry.name)?,
            instance: entry.instance,
            data: entry.data,
        })
    }
    /// Borrow the wire-level record fields.
    pub fn entry(&self) -> Entry<'_> {
        Entry {
            name: self.name.bytes(),
            instance: self.instance,
            data: self.data,
        }
    }
}
