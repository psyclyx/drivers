//! DSPP rounded corner SRAM. The caller supplies pre-encoded 36-bit words.
//! linux: sde_hw_rc.c, single mixer and full display ROI.
use crate::{
    Error, Invalid, Result,
    regs::{
        SDE_HW_RC_REG1, SDE_HW_RC_REG2, SDE_HW_RC_REG3, SDE_HW_RC_REG5, SDE_HW_RC_REG7,
        SDE_HW_RC_REG9, SDE_HW_RC_REG10, SDE_HW_RC_REG13,
    },
};
use hw::Mmio;
use scanout::Rect;
/// Capacity in 36-bit words.
pub const WORDS: usize = 2720;
/// One region of a corner mask.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Band {
    /// Last row of the upper region or first row of the lower.
    pub row: u16,
    /// Relative start of each segment in SRAM words.
    pub offsets: [u16; 4],
}

/// Full-screen two- or four-column coverage mask.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Mask<'a> {
    /// Two or four.
    pub columns: u8,
    /// Visible pixels in each column.
    pub widths: [u16; 4],
    /// Upper region.
    pub top: Option<Band>,
    /// Lower region.
    pub bottom: Option<Band>,
    /// SRAM word offset.
    pub base: u16,
    /// Coverage data in the low 36 bits of each word.
    pub data: &'a [u64],
}

impl Mask<'_> {
    /// Check the complete payload and every relative target.
    pub fn validate(&self, screen: Rect) -> Result<()> {
        let bad = Error::Invalid(Invalid::Corner);
        let n = usize::from(self.columns);
        if !matches!(n, 2 | 4)
            || self.data.is_empty()
            || self.data.len() > WORDS
            || usize::from(self.base) + self.data.len() > WORDS
            || self.data.iter().any(|v| v >> 36 != 0)
            || self.top.is_none() && self.bottom.is_none()
            || self
                .top
                .zip(self.bottom)
                .is_some_and(|(t, b)| t.row > b.row)
            || self.top.is_some_and(|t| t.row == 0)
        {
            return Err(bad);
        }
        for w in self.widths[..n].as_chunks::<2>().0 {
            if w[0] < 4
                || w[1] < 4
                || (u32::from(w[0]) + u32::from(w[1])) * (n as u32 / 2) != screen.width()
            {
                return Err(bad);
            }
        }
        for b in [self.top, self.bottom].into_iter().flatten() {
            if u32::from(b.row) >= screen.height()
                || b.offsets[..n].windows(2).any(|w| w[0] >= w[1])
                || usize::from(b.offsets[n - 1]) >= self.data.len()
            {
                return Err(bad);
            }
        }
        Ok(())
    }
    pub(crate) fn program(&self, m: &impl Mmio) {
        for (i, &word) in self.data.iter().enumerate() {
            let addr = if i == 0 {
                (1 << 30) | (u32::from(self.base) << 18)
            } else {
                0
            };
            m.write(SDE_HW_RC_REG10, addr | (word as u32 & 0x3ffff));
            m.write(SDE_HW_RC_REG10, (word >> 18) as u32);
        }
        m.write(
            SDE_HW_RC_REG2,
            self.top.map_or(0, |b| u32::from(b.row))
                | (self.bottom.map_or(0, |b| u32::from(b.row)) << 16),
        );
        let pack = |a: [u16; 4], off: u16, i: usize| {
            let v = |j| u32::from(a[j]) + u32::from(off);
            if self.columns == 4 {
                v(i * 2) | (v(i * 2 + 1) << 16)
            } else {
                v(i)
            }
        };
        for i in 0..2 {
            m.write(SDE_HW_RC_REG3.at(i, 4), pack(self.widths, 0, i));
            m.write(
                SDE_HW_RC_REG5.at(i, 4),
                self.top.map_or(0, |b| pack(b.offsets, self.base, i)),
            );
            m.write(
                SDE_HW_RC_REG7.at(i, 4),
                self.bottom.map_or(0, |b| pack(b.offsets, self.base, i)),
            );
        }
        m.write(SDE_HW_RC_REG9, 0);
        m.write(SDE_HW_RC_REG13, 0);
        let columns = if self.columns == 4 { 0xf00 } else { 0x500 };
        m.write(
            SDE_HW_RC_REG1,
            columns | u32::from(self.top.is_some()) | (u32::from(self.bottom.is_some()) << 4),
        );
    }
}
