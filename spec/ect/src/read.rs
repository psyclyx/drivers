//! Bounded little-endian fields and borrowed arrays.
use crate::{Error, Result};

pub(crate) fn span(count: usize, width: usize) -> Result<usize> {
    count.checked_mul(width).ok_or(Error::Overflow)
}
pub(crate) fn padded(n: usize) -> Result<usize> {
    // The stored count omits the terminator. Advance to the next word.
    n.checked_add(4).map(|n| n & !3).ok_or(Error::Overflow)
}
#[derive(Clone, Copy, Debug)]
pub(crate) struct Read<'a>(pub &'a [u8]);
impl<'a> Read<'a> {
    pub(crate) fn take(&mut self, n: usize) -> Result<&'a [u8]> {
        let (value, rest) = self.0.split_at_checked(n).ok_or(Error::Short)?;
        self.0 = rest;
        Ok(value)
    }
    pub(crate) fn four(&mut self) -> Result<[u8; 4]> {
        self.take(4)?.try_into().map_err(|_| Error::Short)
    }
    pub(crate) fn u32(&mut self) -> Result<u32> {
        Ok(u32::from_le_bytes(self.four()?))
    }
    pub(crate) fn count(&mut self) -> Result<usize> {
        Ok(self.u32()? as usize)
    }
    pub(crate) fn u64(&mut self) -> Result<u64> {
        Ok(u64::from(self.u32()?) | u64::from(self.u32()?) << 32)
    }
    pub(crate) fn name(&mut self) -> Result<&'a str> {
        let n = self.count()?;
        let bytes = self.take(padded(n)?)?;
        if bytes[n] != 0 || bytes[..n].contains(&0) {
            return Err(Error::Name);
        }
        core::str::from_utf8(&bytes[..n]).map_err(|_| Error::Name)
    }
    pub(crate) fn names(&mut self, n: usize) -> Result<Names<'a>> {
        let data = self.0;
        for _ in 0..n {
            self.name()?;
        }
        Ok(Names(&data[..data.len() - self.0.len()]))
    }
    pub(crate) fn array<const N: usize>(&mut self, n: usize) -> Result<&'a [[u8; N]]> {
        Ok(self.take(span(n, N)?)?.as_chunks::<N>().0)
    }
    pub(crate) fn words(&mut self, n: usize) -> Result<Words<'a>> {
        Ok(Words(self.array(n)?))
    }
    pub(crate) fn rows<const N: usize>(&mut self, n: usize) -> Result<Rows<'a, N>> {
        let data = self.words(span(n, N)?)?;
        Ok(Rows(data.0.as_chunks::<N>().0))
    }
    pub(crate) fn matrix(&mut self, rows: usize, cols: usize) -> Result<Matrix<'a>> {
        let data = self.words(span(rows, cols)?)?;
        Ok(Matrix { data, rows, cols })
    }
}
#[derive(Clone, Copy, Debug)]
pub(crate) struct Names<'a>(&'a [u8]);
impl<'a> Names<'a> {
    pub(crate) fn iter(self) -> impl Iterator<Item = &'a str> {
        let mut src = Read(self.0);
        core::iter::from_fn(move || src.name().ok())
    }
}

/// Immutable vector of little-endian words.
#[derive(Clone, Copy, Debug)]
pub struct Words<'a>(&'a [[u8; 4]]);
impl Words<'_> {
    /// Number of words.
    #[must_use]
    pub const fn len(self) -> usize {
        self.0.len()
    }
    /// Whether this vector is empty.
    #[must_use]
    pub const fn is_empty(self) -> bool {
        self.0.is_empty()
    }
    /// Decode one word.
    pub fn get(self, index: usize) -> Result<u32> {
        self.0
            .get(index)
            .copied()
            .map(u32::from_le_bytes)
            .ok_or(Error::Index)
    }
    /// Decode in wire order.
    pub fn iter(self) -> impl ExactSizeIterator<Item = u32> + DoubleEndedIterator {
        self.0.iter().copied().map(u32::from_le_bytes)
    }
}
/// Row-major table of 32-bit values.
#[derive(Clone, Copy, Debug)]
pub struct Matrix<'a> {
    data: Words<'a>,
    rows: usize,
    cols: usize,
}
impl<'a> Matrix<'a> {
    /// Row count.
    #[must_use]
    pub const fn rows(self) -> usize {
        self.rows
    }
    /// Columns per row.
    #[must_use]
    pub const fn columns(self) -> usize {
        self.cols
    }
    /// A complete row. The product of both dimensions was checked on input.
    pub fn row(self, row: usize) -> Result<Words<'a>> {
        if row >= self.rows {
            return Err(Error::Index);
        }
        let start = row * self.cols;
        Ok(Words(&self.data.0[start..start + self.cols]))
    }
    /// Cell at row and column.
    pub fn get(self, row: usize, col: usize) -> Result<u32> {
        self.row(row)?.get(col)
    }
}

#[derive(Clone, Copy, Debug)]
pub(crate) struct Rows<'a, const N: usize>(&'a [[[u8; 4]; N]]);
impl<'a, const N: usize> Rows<'a, N> {
    pub(crate) fn iter(self) -> impl ExactSizeIterator<Item = [u32; N]> + DoubleEndedIterator + 'a {
        self.0.iter().map(|r| r.map(u32::from_le_bytes))
    }
}
