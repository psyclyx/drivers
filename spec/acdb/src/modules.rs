//! Which modules there are, by tag, and which the DSP has to load.
use crate::{Database, Error, Result, view::View};

/// A library with a module for a processor.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct Registration<'a> {
    /// Module GUID.
    pub module: u32,
    /// Type of the module.
    pub kind: u32,
    /// Its row for the DSP: interface, version, type, module, lengths, error
    /// and then the names. linux: acdb_spf_amdb_module_reg_info_t
    pub raw: &'a [u8],
    /// File name.
    pub file: &'a [u8],
    /// Prefix of its entry points.
    pub tag: &'a [u8],
}
/// All of a processor. It ends after an error.
#[derive(Debug, Clone)]
pub struct Registrations<'a> {
    left: View<'a>,
    /// How many there are.
    pub count: u32,
    /// Version of the rows.
    pub version: u32,
}
impl<'a> Iterator for Registrations<'a> {
    type Item = Result<Registration<'a>>;
    fn next(&mut self) -> Option<Self::Item> {
        if self.left.0.is_empty() {
            return None;
        }
        let all = core::mem::replace(&mut self.left, View(&[]));
        let one = || {
            let len = all.word(0)? as usize;
            let raw = all.get(4, len)?;
            let (file, tag) = (raw.half(12)?.into(), raw.half(14)?.into());
            let one = Registration {
                module: raw.word(8)?,
                kind: raw.word(4)?,
                raw: raw.0,
                file: raw.get(20, file)?.0,
                tag: raw.get(20 + file, tag)?.0,
            };
            Ok((one, all.from(4 + len)?))
        };
        Some(one().map(|(one, left)| {
            self.left = left;
            one
        }))
    }
}
impl<'a> Database<'a> {
    /// Libraries for a processor domain.
    /// linux: AcdbGetAmdbProcRegDeregData
    pub fn registrations(&self, domain: u32) -> Result<Registrations<'a>> {
        let all = self.chunk(*b"MODM")?;
        let mut at = 4;
        for _ in 0..all.word(0)? {
            let len = all.word(at)? as usize;
            let one = all.get(at + 4, len)?;
            if one.word(0)? == domain {
                return Ok(Registrations {
                    count: one.word(4)?,
                    version: one.word(8)?,
                    left: one.from(12)?,
                });
            }
            at += 4 + len;
        }
        Err(Error::Missing)
    }
    /// Those that it loads at once, by module.
    /// linux: AcdbGetAmdbBootLoadModuleData
    pub fn early(&self, domain: u32) -> Result<impl ExactSizeIterator<Item = u32> + use<'a>> {
        let all = self.chunk(*b"BTUP")?;
        let mut at = 4;
        for _ in 0..all.word(0)? {
            let (here, count) = (all.word(at)?, all.word(at + 4)?);
            let rows = all.rows(at + 8, count, 1)?;
            if here == domain {
                return Ok(rows.map(|row| row.at(0)));
            }
            at += 8 + 4 * count as usize;
        }
        Err(Error::Missing)
    }
    /// Modules and their instances in a sub-graph that have this tag.
    /// linux: AcdbCmdGetTaggedModules
    pub fn tagged(
        &self,
        id: u32,
        tag: u32,
    ) -> Result<impl ExactSizeIterator<Item = (u32, u32)> + use<'a>> {
        let mut all = self.chunk(*b"TMLU")?.counted(0, 3)?;
        let row = all.find(|row| (row.at(0), row.at(1)) == (id, tag));
        let at = row.ok_or(Error::Missing)?.at(2);
        let rows = self.chunk(*b"TMDE")?.counted(at, 2)?;
        Ok(rows.map(|row| (row.at(0), row.at(1))))
    }
}
