//! Registry properties. The integration supplies all paths, scripts,
//! platform filters and policy for marking initialization complete.
use crate::{
    Result,
    error::{ENVELOPE, decode},
    sensor::string,
};
use core::ffi::CStr;
use flatbuffers::{Builder, Offset, Table, Tables};

/// One registry property.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Property<'a> {
    /// Key.
    pub name: &'a CStr,
    /// Value.
    pub value: &'a CStr,
}

impl Property<'_> {
    pub(crate) fn write(self, b: &mut Builder<'_>) -> flatbuffers::Result<Offset> {
        let name = b.bytes(self.name.to_bytes_with_nul())?;
        let value = b.bytes(self.value.to_bytes_with_nul())?;
        b.table(&[name.into(), value.into()])
    }
}
/// A borrowed registry node. Unknown fields remain accessible through
/// the original table.
#[derive(Clone, Copy, Debug)]
pub struct Properties<'a> {
    root: Table<'a>,
    entries: Option<Tables<'a>>,
}
impl<'a> Properties<'a> {
    /// Parse a RegistryGet response.
    pub fn parse(payload: &'a [u8]) -> Result<Self> {
        let root = Table::root(payload).map_err(decode)?;
        Ok(Self {
            root,
            entries: root.tables(0).map_err(decode)?,
        })
    }
    /// Original response payload for additional firmware fields.
    pub const fn table(self) -> Table<'a> {
        self.root
    }
    /// Number of properties.
    pub fn len(self) -> usize {
        self.entries.map_or(0, Tables::len)
    }
    /// Whether there are no properties.
    pub fn is_empty(self) -> bool {
        self.len() == 0
    }
    /// Decode one property.
    pub fn get(self, index: usize) -> Result<Property<'a>> {
        let t = self.entries.ok_or(ENVELOPE)?.get(index).map_err(decode)?;
        Ok(Property {
            name: string(t, 0)?,
            value: string(t, 1)?,
        })
    }
    /// Find a named property.
    pub fn lookup(self, name: &CStr) -> Result<Option<&'a CStr>> {
        for i in 0..self.len() {
            let p = self.get(i)?;
            if p.name == name {
                return Ok(Some(p.value));
            }
        }
        Ok(None)
    }
    /// Read the startup marker on the registry root.
    pub fn loaded(self) -> Result<bool> {
        Ok(self.lookup(c"loaded")? == Some(c"1"))
    }
}
