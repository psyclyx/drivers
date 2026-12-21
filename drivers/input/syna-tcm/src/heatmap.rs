//! Google self channels and PTF run-length encoded mutual channels.
use crate::{Error, Fault, Invalid, Result};

/// A borrowed compressed heatmap.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct Heatmap<'a> {
    data: &'a [u8],
    rows: usize,
    cols: usize,
}
const BAD: Error = Error::Device(Fault::Heatmap);

impl<'a> Heatmap<'a> {
    /// Validate dimensions and the uncompressed self channel prefix.
    pub fn new(data: &'a [u8], rows: u16, cols: u16) -> Result<Self> {
        let (rows, cols) = (usize::from(rows), usize::from(cols));
        if rows == 0 || cols == 0 || !data.len().is_multiple_of(2) || data.len() / 2 < rows + cols {
            return Err(BAD);
        }
        Ok(Self { data, rows, cols })
    }
    /// Decode into caller buffers of rows + cols and rows × cols samples.
    /// Self data is rows first. Mutual data is column-major. On a corrupt
    /// stream discard both buffers.
    pub fn decode(self, channels: &mut [u16], matrix: &mut [u16]) -> Result<()> {
        if channels.len() != self.rows + self.cols || matrix.len() != self.rows * self.cols {
            return Err(Error::Invalid(Invalid::Output));
        }
        let mut words = self
            .data
            .as_chunks::<2>()
            .0
            .iter()
            .copied()
            .map(u16::from_le_bytes);
        let (rx, tx) = channels.split_at_mut(self.rows);
        for dst in tx.iter_mut().chain(rx) {
            *dst = words.next().ok_or(BAD)?;
        }
        let mut previous = 0;
        let mut n = 0;
        for word in words {
            let repeat = if word & 0xf000 == 0x8000 {
                usize::from(word & 0xfff)
            } else {
                previous = word;
                1
            };
            if repeat > matrix.len() - n {
                return Err(BAD);
            }
            for index in n..n + repeat {
                matrix[(index % self.cols) * self.rows + index / self.cols] = previous;
            }
            n += repeat;
        }
        if n != matrix.len() {
            return Err(BAD);
        }
        Ok(())
    }
}
