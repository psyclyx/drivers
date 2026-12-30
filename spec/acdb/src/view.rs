//! Little endian words with checked places.
use crate::{Error, Param, Result};

#[derive(Debug, Clone, Copy)]
pub(crate) struct View<'a>(pub &'a [u8]);
impl<'a> View<'a> {
    pub(crate) fn get(&self, at: usize, len: usize) -> Result<View<'a>> {
        let end = at.checked_add(len).ok_or(Error::Malformed)?;
        self.0.get(at..end).map(View).ok_or(Error::Malformed)
    }
    pub(crate) fn from(&self, at: usize) -> Result<View<'a>> {
        self.0.get(at..).map(View).ok_or(Error::Malformed)
    }
    pub(crate) fn word(&self, at: usize) -> Result<u32> {
        let bytes = self.get(at, 4)?.0;
        Ok(bytes.iter().rev().fold(0, |n, b| n << 8 | u32::from(*b)))
    }
    pub(crate) fn half(&self, at: usize) -> Result<u16> {
        self.get(at, 2)
            .map(|v| u16::from(v.0[1]) << 8 | u16::from(v.0[0]))
    }
    /// So many rows of `wide` words each.
    pub(crate) fn rows(&self, at: usize, count: u32, wide: usize) -> Result<Rows<'a>> {
        let row = wide.checked_mul(4).ok_or(Error::Malformed)?;
        let len = row.checked_mul(count as usize).ok_or(Error::Malformed)?;
        Ok(Rows {
            left: self.get(at, len)?.0,
            row,
        })
    }
    /// The same after their number.
    pub(crate) fn counted(&self, at: u32, wide: usize) -> Result<Rows<'a>> {
        let at = at as usize;
        let rows = at.checked_add(4).ok_or(Error::Malformed)?;
        self.rows(rows, self.word(at)?, wide)
    }
}
/// Rows of a table.
#[derive(Debug, Clone)]
pub(crate) struct Rows<'a> {
    left: &'a [u8],
    row: usize,
}
impl<'a> Iterator for Rows<'a> {
    type Item = Words<'a>;
    fn next(&mut self) -> Option<Words<'a>> {
        if self.row == 0 {
            return None;
        }
        let (row, left) = self.left.split_at_checked(self.row)?;
        self.left = left;
        Some(Words(row))
    }
    fn size_hint(&self) -> (usize, Option<usize>) {
        let n = self.left.len().checked_div(self.row).unwrap_or(0);
        (n, Some(n))
    }
}
impl ExactSizeIterator for Rows<'_> {}
/// A list of words.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct Words<'a>(pub(crate) &'a [u8]);
impl Words<'_> {
    /// Zero after the end.
    pub(crate) fn at(&self, i: usize) -> u32 {
        self.iter().nth(i).unwrap_or(0)
    }
    /// All of them.
    pub fn iter(&self) -> impl ExactSizeIterator<Item = u32> + Clone {
        self.0.as_chunks().0.iter().map(|b| u32::from_le_bytes(*b))
    }
}
/// Settings one after another. It ends after an error.
#[derive(Debug, Clone)]
pub struct Params<'a>(pub(crate) &'a [u8]);
impl<'a> Iterator for Params<'a> {
    type Item = Result<Param<'a>>;
    fn next(&mut self) -> Option<Self::Item> {
        if self.0.is_empty() {
            return None;
        }
        let all = View(core::mem::take(&mut self.0));
        let one = || -> Result<(Param<'a>, View<'a>)> {
            let len = all.word(8)? as usize;
            let param = Param {
                instance: all.word(0)?,
                id: all.word(4)?,
                data: all.get(12, len)?.0,
            };
            // Payloads are padded, the last one not always.
            let next = 12 + len.next_multiple_of(8);
            Ok((param, View(all.0.get(next..).unwrap_or_default())))
        };
        Some(one().map(|(param, left)| {
            self.0 = left.0;
            param
        }))
    }
}
