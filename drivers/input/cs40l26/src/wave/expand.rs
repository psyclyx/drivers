//! Resolve resident source lengths and flatten one nested composite,
//! following cs40l26_ncw_refactor_data and cs40l26_composite_upload.
use super::{BAD, Entry, FULL, Result, Section, Table, composite, length, visit, word};

/// Available source tables for an upload. Each table selects its own
/// bank. With no tables, only delay sections are valid.
#[derive(Clone, Copy, Debug, Default)]
pub struct Banks<'a> {
    rom: Option<Table<'a>>,
    ram: Option<Table<'a>>,
}

impl<'a> Banks<'a> {
    /// Add or replace the table for its bank.
    #[must_use]
    pub const fn with(mut self, table: Table<'a>) -> Self {
        if table.rom {
            self.rom = Some(table);
        } else {
            self.ram = Some(table);
        }
        self
    }
    fn get(self, s: Section) -> Result<Entry<'a>> {
        if !s.valid() {
            return Err(BAD);
        }
        let table = if s.rom { self.rom } else { self.ram };
        table.ok_or(BAD)?.entry(s.index)
    }
    /// Fill sample lengths from the supplied tables. Expand one level of
    /// resident composites with percentage scaling and trailing delays.
    /// Parent duration caps and repeated nested groups are ambiguous and
    /// rejected. On failure, scratch may contain an incomplete prefix.
    pub fn expand<'b>(
        self,
        sections: &[Section],
        scratch: &'b mut [Section],
    ) -> Result<&'b [Section]> {
        if sections.len() > 255 {
            return Err(BAD);
        }
        let mut builder = Builder::new(self, scratch);
        for &s in sections {
            builder.expand(s)?;
        }
        let out = builder.finish();
        length(out, 0)?;
        Ok(out)
    }
    /// Resolve, expand and emit a complete type-10 upload. Input sample
    /// counts are ignored. The output is untouched on any error.
    pub fn compose<'b>(
        self,
        sections: &[Section],
        repeat: u8,
        scratch: &mut [Section],
        out: &'b mut [u8],
    ) -> Result<&'b [u8]> {
        composite(self.expand(sections, scratch)?, repeat, out)
    }
    /// Resolve the Linux custom composite payload in register byte order.
    /// Its first word carries padding, section count and global repeat,
    /// followed by exactly that many two- or three-word sections.
    pub fn custom<'b>(
        self,
        input: &[u8],
        scratch: &mut [Section],
        out: &'b mut [u8],
    ) -> Result<&'b [u8]> {
        let mut builder = Builder::new(self, scratch);
        let repeat = visit(input, |s| builder.expand(s))?;
        composite(builder.finish(), repeat, out)
    }
}
struct Builder<'a, 'b> {
    banks: Banks<'a>,
    scratch: &'b mut [Section],
    n: usize,
    looping: bool,
}
impl<'a, 'b> Builder<'a, 'b> {
    const fn new(banks: Banks<'a>, scratch: &'b mut [Section]) -> Self {
        Self {
            banks,
            scratch,
            n: 0,
            looping: false,
        }
    }
    fn append(&mut self, mut s: Section) -> Result<()> {
        if self.n == 255 {
            return Err(BAD);
        }
        s.samples = if s.index == 0 {
            Some(0)
        } else {
            self.banks.get(s)?.samples()?
        };
        s.length()?;
        *self.scratch.get_mut(self.n).ok_or(FULL)? = s;
        self.n += 1;
        Ok(())
    }
    fn expand(&mut self, parent: Section) -> Result<()> {
        if parent.index != 0 {
            let source = self.banks.get(parent)?;
            if source.kind == 10 {
                if parent.duration.is_some()
                    || parent.repeat != 0
                    || word(source.data, 1)? & 255 != 0
                {
                    return Err(BAD);
                }
                visit(&source.data[4..], |mut child| {
                    if self.looping && child.repeat != 0 {
                        return Err(BAD);
                    }
                    if child.index != 0 {
                        child.amplitude = scale(child.amplitude, parent.amplitude)?;
                    }
                    child.rom |= parent.rom;
                    self.append(child)
                })?;
                if parent.delay_ms > 0 {
                    self.append(Section::delay(parent.delay_ms))?;
                }
                return Ok(());
            }
        }
        if parent.repeat != 0 {
            self.looping = parent.repeat == 255;
        }
        self.append(parent)
    }
    fn finish(self) -> &'b [Section] {
        &self.scratch[..self.n]
    }
}
fn scale(child: u8, parent: u8) -> Result<u8> {
    if child > 100 || parent > 100 {
        return Err(BAD);
    }
    Ok((u16::from(child) * u16::from(parent)).div_ceil(100) as u8)
}

#[cfg(kani)]
#[kani::proof]
fn amplitude() {
    let child: u8 = kani::any();
    let parent: u8 = kani::any();
    if let Ok(v) = scale(child, parent) {
        assert!(v <= child && v <= parent);
        let scaled = 100 * u16::from(v);
        let product = u16::from(child) * u16::from(parent);
        assert!(scaled >= product && scaled - product < 100);
    }
}
