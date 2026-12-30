//! Audio calibration database (ACDB) of an AudioReach phone.
//!
//! The file holds everything about sound that is not in the DSP: which
//! graph belongs to a use case, how its sub-graphs connect, the settings of
//! each module and the libraries that the DSP has to load. A use case is a
//! list of [`Key`]s, as in Qualcomm's key value files.
//!
//! [`Database`] borrows the file and copies nothing. What it returns goes to
//! the DSP as it is, see `audioreach`.
//!
//! linux: none. Follows audioreach-graphservices `acdb/src/{acdb_file_mgr.c,
//! acdb_command.c,acdb_data_proc.c}` (user space, BSD-3-Clause-Clear).
#![no_std]
#![forbid(unsafe_code)]
#![warn(missing_docs)]
mod calibration;
mod graph;
mod modules;
mod view;

pub use graph::{Graph, SubGraph};
pub use modules::{Registration, Registrations};
use view::View;
pub use view::{Params, Words};

/// Why there is no answer.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum Error {
    /// Not such a file.
    Magic,
    /// A table points out of the file or its chunk, or its counts differ.
    Malformed,
    /// The file has no such chunk, use case, sub-graph or key values.
    Missing,
}
/// Result with [`Error`].
pub type Result<T> = core::result::Result<T, Error>;

/// One key of a use case, a calibration or a tag, and its value.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct Key {
    /// Identifier.
    pub id: u32,
    /// Value.
    pub value: u32,
}
/// The value of a key in a vector.
fn value(keys: &[Key], id: u32) -> Option<u32> {
    keys.iter().find(|k| k.id == id).map(|k| k.value)
}
/// Settings of one module instance.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct Param<'a> {
    /// Module instance on the DSP.
    pub instance: u32,
    /// Parameter GUID.
    pub id: u32,
    /// Payload without padding.
    pub data: &'a [u8],
}

const HEADER: usize = 12;
const POOL: [u8; 4] = *b"POOL";

/// A whole file.
#[derive(Debug, Clone, Copy)]
pub struct Database<'a> {
    file: &'a [u8],
}
impl<'a> Database<'a> {
    /// Check the header. Tables are checked when they are used.
    pub fn new(file: &'a [u8]) -> Result<Self> {
        let head = View(file).get(0, HEADER)?;
        if !head.0.starts_with(b"ACDB") {
            return Err(Error::Magic);
        }
        let len = head.word(8)? as usize;
        let file = file.get(..HEADER + len).ok_or(Error::Malformed)?;
        Ok(Self { file })
    }
    /// linux: AcdbFileManGetChunkInfo
    fn chunk(&self, name: [u8; 4]) -> Result<View<'a>> {
        let all = View(self.file);
        let mut at = HEADER;
        while at < self.file.len() {
            let len = all.word(at + 4)? as usize;
            let body = all.get(at + 8, len)?;
            if all.0[at..at + 4] == name {
                return Ok(body);
            }
            at += 8 + len;
        }
        Err(Error::Missing)
    }
    /// A payload in the pool, after its size.
    fn pooled(&self, at: u32) -> Result<&'a [u8]> {
        let pool = self.chunk(POOL)?;
        let len = pool.word(at as usize)? as usize;
        let data = pool.get((at as usize).checked_add(4).ok_or(Error::Malformed)?, len)?;
        Ok(data.0)
    }
    /// Pairs of a definition table with the payloads that the table of
    /// offsets has in the same order.
    fn pairs(
        &self,
        [ids, offsets]: [[u8; 4]; 2],
        [id_at, offset_at]: [u32; 2],
    ) -> Result<impl Iterator<Item = Result<Param<'a>>> + Clone + use<'a>> {
        let ids = self.chunk(ids)?.counted(id_at, 2)?;
        let offsets = self.chunk(offsets)?.counted(offset_at, 1)?;
        if ids.len() != offsets.len() {
            return Err(Error::Malformed);
        }
        let all = *self;
        Ok(ids.zip(offsets).map(move |(id, at)| {
            Ok(Param {
                instance: id.at(0),
                id: id.at(1),
                data: all.pooled(at.at(0))?,
            })
        }))
    }
}
