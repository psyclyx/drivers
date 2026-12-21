//! TIMING and NEWTIME memory parameters.
use crate::{Ect, Error, Matrix, Result, directory::Form, read::span};
/// Borrowed row-major timing values.
#[derive(Clone, Copy, Debug)]
pub enum Timing<'a> {
    /// Ordinary table, one word per parameter.
    Normal(Matrix<'a>),
    /// Extended table, low and high words interleaved.
    Extended(Matrix<'a>),
}
impl Timing<'_> {
    /// Number of levels and parameters per level.
    #[must_use]
    pub const fn dimensions(self) -> (usize, usize) {
        match self {
            Self::Normal(m) => (m.rows(), m.columns()),
            Self::Extended(m) => (m.rows(), m.columns() / 2),
        }
    }
    /// Return one complete parameter.
    pub fn get(self, level: usize, index: usize) -> Result<u64> {
        match self {
            Self::Normal(m) => m.get(level, index).map(u64::from),
            Self::Extended(m) => {
                if index >= m.columns() / 2 {
                    return Err(Error::Index);
                }
                let row = m.row(level)?;
                Ok(u64::from(row.get(index * 2)?) | u64::from(row.get(index * 2 + 1)?) << 32)
            }
        }
    }
}
impl<'a> Ect<'a> {
    /// TIMING, using the memory size for revisions before 3.
    pub fn timing(self, key: u64) -> Result<Matrix<'a>> {
        let b = self.block("TIMING")?;
        let mut src = b
            .index(if b.revision >= 3 {
                Form::Wide
            } else {
                Form::Narrow
            })?
            .numeric(key)?;
        let cols = src.count()?;
        let rows = src.count()?;
        src.matrix(rows, cols)
    }
    /// NEWTIME accepts a 64-bit key and either 32- or 64-bit payloads.
    pub fn new_timing(self, key: u64) -> Result<Timing<'a>> {
        let mut src = self.block("NEWTIME")?.index(Form::Wide)?.numeric(key)?;
        let mode = src.u32()?;
        let cols = src.count()?;
        let rows = src.count()?;
        match mode {
            1 => src.matrix(rows, cols).map(Timing::Normal),
            2 => src.matrix(rows, span(cols, 2)?).map(Timing::Extended),
            _ => Err(Error::Mode),
        }
    }
}
