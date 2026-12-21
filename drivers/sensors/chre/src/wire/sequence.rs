//! Borrowed table vectors for app lists, metrics and endpoint discovery.
use flatbuffers::{Builder, Error, Offset, Result, Table, Tables};

/// A CHRE schema table.
pub trait Item<'a>: Copy {
    /// Read a single table, checking each known field. Sub-lists remain lazy.
    fn read(t: Table<'a>) -> Result<Self>;
    /// Write the table and return its local offset.
    fn write(self, b: &mut Builder<'_>) -> Result<Offset>;
}
/// Ordered tables from a typed caller slice or a received packet.
/// Each iterator step decodes one row without copying nested vectors.
#[derive(Clone, Copy, Debug)]
pub struct Sequence<'a, T> {
    data: &'a [T],
    wire: Option<Tables<'a>>,
}
impl<'a, T: Item<'a>> Sequence<'a, T> {
    /// Construct an outgoing list.
    pub const fn new(data: &'a [T]) -> Self {
        Self { data, wire: None }
    }
    /// Decode a vector field. For optional fields, absence is an empty list.
    pub fn read(t: Table<'a>, slot: u16, required: bool) -> Result<Self> {
        let wire = t.tables(slot)?;
        if required && wire.is_none() {
            return Err(Error::Missing);
        }
        Ok(Self { data: &[], wire })
    }
    /// Number of rows.
    pub fn len(self) -> usize {
        self.wire.map_or(self.data.len(), Tables::len)
    }
    /// Whether the list contains no rows.
    pub fn is_empty(self) -> bool {
        self.len() == 0
    }
    /// Get one row by zero-based index.
    pub fn get(self, index: usize) -> Result<T> {
        if let Some(t) = self.wire {
            T::read(t.get(index)?)
        } else {
            self.data.get(index).copied().ok_or(Error::Index)
        }
    }
    /// Walk the rows in order.
    pub fn iter(self) -> impl DoubleEndedIterator<Item = Result<T>> + ExactSizeIterator + 'a {
        (0..self.len()).map(move |i| self.get(i))
    }
    /// Build a vector, including any nested fields in each row.
    pub fn write(self, b: &mut Builder<'_>) -> Result<Offset> {
        b.tables_with(self.len(), |child, index| self.get(index)?.write(child))
    }
}
impl<'a, T: Item<'a>> Default for Sequence<'a, T> {
    fn default() -> Self {
        Self::new(&[])
    }
}
