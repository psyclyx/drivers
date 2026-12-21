//! Two-level directories with relative byte offsets.
use crate::{Error, Matrix, Result, read::Read};

#[derive(Clone, Copy, Debug)]
pub(crate) enum Form {
    Named,
    Narrow,
    Wide,
}
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub(crate) enum Key<'a> {
    Name(&'a str),
    Number(u64),
}
impl Form {
    fn entry<'a>(self, src: &mut Read<'a>) -> Result<(Key<'a>, usize)> {
        let key = match self {
            Self::Named => Key::Name(src.name()?),
            Self::Narrow => Key::Number(u64::from(src.u32()?)),
            Self::Wide => Key::Number(src.u64()?),
        };
        Ok((key, src.count()?))
    }
}
#[derive(Clone, Copy, Debug)]
pub(crate) struct Index<'a> {
    parent: &'a [u8],
    keys: &'a [u8],
    form: Form,
}
impl<'a> Index<'a> {
    pub(crate) fn new(
        parent: &'a [u8],
        mut src: Read<'a>,
        count: usize,
        form: Form,
    ) -> Result<Self> {
        let start = src.0;
        let mut low = parent.len();
        for _ in 0..count {
            let (_, off) = form.entry(&mut src)?;
            if off >= parent.len() {
                return Err(Error::Offset);
            }
            low = low.min(off);
        }
        if low < parent.len().checked_sub(src.0.len()).ok_or(Error::Offset)? {
            return Err(Error::Offset);
        }
        Ok(Self {
            parent,
            keys: &start[..start.len() - src.0.len()],
            form,
        })
    }
    fn iter(self) -> impl Iterator<Item = (Key<'a>, usize)> {
        let mut src = Read(self.keys);
        core::iter::from_fn(move || self.form.entry(&mut src).ok())
    }
    fn names(self) -> impl Iterator<Item = &'a str> {
        self.iter().filter_map(|(k, _)| match k {
            Key::Name(s) => Some(s),
            Key::Number(_) => None,
        })
    }
    fn find(self, key: Key<'_>, prefix: &str) -> Result<&'a [u8]> {
        let mut start = None;
        for (k, off) in self.iter() {
            let equal = match (k, key) {
                (Key::Name(s), Key::Name(suffix)) => s.strip_prefix(prefix) == Some(suffix),
                _ => k == key,
            };
            if equal && start.replace(off).is_some() {
                return Err(Error::Duplicate);
            }
        }
        let start = start.ok_or(Error::Missing)?;
        let mut end = self.parent.len();
        let mut seen = false;
        for (_, off) in self.iter() {
            if off == start {
                if seen {
                    return Err(Error::Offset);
                }
                seen = true;
            } else if off > start {
                end = end.min(off);
            }
        }
        Ok(&self.parent[start..end])
    }
    pub(crate) fn numeric(self, id: u64) -> Result<Read<'a>> {
        self.find(Key::Number(id), "").map(Read)
    }
}

/// A block header and its bounded data. Unknown blocks can be skipped.
#[derive(Clone, Copy, Debug)]
pub struct Block<'a> {
    /// Parser revision.
    pub revision: u32,
    /// Four-byte data version.
    pub version: [u8; 4],
    /// Directory size or number of MR4 levels.
    pub count: usize,
    raw: &'a [u8],
    pub(crate) data: Read<'a>,
}
impl<'a> Block<'a> {
    pub(crate) fn index(self, form: Form) -> Result<Index<'a>> {
        Index::new(self.raw, self.data, self.count, form)
    }
    /// Enumerate entries in a named block. Timing and MR4 blocks use
    /// numeric keys or flat records instead.
    pub fn names(self) -> Result<impl Iterator<Item = &'a str>> {
        Ok(self.index(Form::Named)?.names())
    }
    /// Borrow a named record up to its next sibling or the block end.
    pub fn record(self, name: &str) -> Result<&'a [u8]> {
        self.index(Form::Named)?.find(Key::Name(name), "")
    }
    pub(crate) fn read(self, name: &str) -> Result<Read<'a>> {
        self.record(name).map(Read)
    }
}

/// Snapshot of an ECT binary and its top-level directory.
#[derive(Clone, Copy, Debug)]
pub struct Ect<'a> {
    /// Four-byte data version.
    pub version: [u8; 4],
    index: Index<'a>,
}
impl<'a> Ect<'a> {
    /// Check the PARA signature, restrict all reads to the declared
    /// extent and validate top-level names and offsets.
    pub fn new(image: &'a [u8]) -> Result<Self> {
        let mut src = Read(image);
        if &src.four()? != b"PARA" {
            return Err(Error::Header);
        }
        let version = src.four()?;
        let bytes = src.count()?;
        if bytes < 16 || bytes > image.len() {
            return Err(Error::Header);
        }
        let raw = &image[..bytes];
        let mut src = Read(&raw[12..]);
        let count = src.count()?;
        Ok(Self {
            version,
            index: Index::new(raw, src, count, Form::Named)?,
        })
    }
    /// Block names in firmware order.
    pub fn names(self) -> impl Iterator<Item = &'a str> {
        self.index.names()
    }
    /// Inspect a common block header.
    pub fn block(self, name: &str) -> Result<Block<'a>> {
        let raw = self.index.find(Key::Name(name), "")?;
        let mut data = Read(raw);
        let revision = data.u32()?;
        let version = data.four()?;
        let count = data.count()?;
        Ok(Block {
            revision,
            version,
            count,
            raw,
            data,
        })
    }
    pub(crate) fn named(self, block: &str, name: &str) -> Result<Read<'a>> {
        self.block(block)?.read(name)
    }
    /// GEN table, including signed coefficients stored as raw words.
    pub fn parameters(self, name: &str) -> Result<Matrix<'a>> {
        self.prefixed("", name)
    }
    pub(crate) fn prefixed(self, prefix: &str, name: &str) -> Result<Matrix<'a>> {
        let index = self.block("GEN")?.index(Form::Named)?;
        let mut src = Read(index.find(Key::Name(name), prefix)?);
        let cols = src.count()?;
        let rows = src.count()?;
        src.matrix(rows, cols)
    }
    /// Exact payload of a named BIN record, excluding any alignment bytes.
    pub fn binary(self, name: &str) -> Result<&'a [u8]> {
        let mut src = self.named("BIN", name)?;
        let n = src.count()?;
        src.take(n)
    }
}
