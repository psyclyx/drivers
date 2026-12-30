//! Settings of modules, by calibration keys and by tags.
use crate::{Database, Error, Key, Param, Result, Words, value, view::View};

const CALIBRATION: [[u8; 4]; 2] = [*b"CDDE", *b"CDDO"];
const TAGS: [[u8; 4]; 2] = [*b"MTDE", *b"MTDO"];

impl<'a> Database<'a> {
    /// Does the DSP keep only a pointer to this parameter? Then its memory
    /// has to stay while the graph is open.
    /// linux: IsPidPersistent
    pub fn is_persistent(&self, param: u32) -> Result<bool> {
        let mut all = self.chunk(*b"PPTC")?.counted(0, 1)?;
        Ok(all.any(|row| row.at(0) == param))
    }
    /// Where the settings of a sub-graph are for these keys: those of the
    /// entries whose keys all fit, and the ones without keys last.
    /// linux: AcdbFindModuleCKV
    fn entries(
        &self,
        id: u32,
        keys: &[Key],
    ) -> Result<impl Iterator<Item = Result<(bool, [u32; 2])>> + Clone> {
        let all = self.chunk(*b"CSLU")?;
        let (names, values) = (self.chunk(*b"CAKT")?, self.chunk(*b"CDLU")?);
        let mut at = 4;
        for _ in 0..all.word(0)? {
            let (here, count) = (all.word(at)?, all.word(at + 4)?);
            let rows = all.rows(at + 8, count, 2)?;
            at += 8 + 8 * count as usize;
            if here != id {
                continue;
            }
            let look = move |[name, table]: [u32; 2]| entry(names, values, keys, name, table);
            return Ok(rows.filter_map(move |row| look([row.at(0), row.at(1)]).transpose()));
        }
        Err(Error::Missing)
    }
    /// Which calibration keys a sub-graph knows, with one call for each list of
    /// identifiers and values.
    /// linux: AcdbCmdGetGraphCalKeyVectors
    pub fn choices(&self, id: u32, mut each: impl FnMut(Words<'a>, Words<'a>)) -> Result<()> {
        let all = self.chunk(*b"CSLU")?;
        let (names, values) = (self.chunk(*b"CAKT")?, self.chunk(*b"CDLU")?);
        let mut at = 4;
        for _ in 0..all.word(0)? {
            let (here, count) = (all.word(at)?, all.word(at + 4)?);
            let rows = all.rows(at + 8, count, 2)?;
            at += 8 + 8 * count as usize;
            if here != id {
                continue;
            }
            for row in rows {
                let (name, table) = (row.at(0) as usize, row.at(1) as usize);
                let n = names.word(name)? as usize;
                let ids = names.rows(name + 4, 1, n)?.next();
                for row in values.rows(table + 8, values.word(table + 4)?, n + 3)? {
                    each(ids.unwrap_or(Words(&[])), Words(&row.0[..n * 4]));
                }
            }
        }
        Ok(())
    }
    /// All settings of a sub-graph for these keys. What belongs to certain
    /// keys counts before what belongs to none. Without any this is empty.
    /// linux: AcdbCmdGetSubgraphCalDataNonPersist, AcdbGetSupbgraphCalPersist
    pub fn calibration(
        &self,
        id: u32,
        keys: &[Key],
        mut each: impl FnMut(Param<'a>) -> Result<()>,
    ) -> Result<()> {
        let entries = match self.entries(id, keys) {
            Err(Error::Missing) => return Ok(()),
            entries => entries?,
        };
        let special = entries.clone().filter(|e| !matches!(e, Ok((true, _))));
        for entry in special.clone() {
            for param in self.pairs(CALIBRATION, entry?.1)? {
                each(param?)?;
            }
        }
        for entry in entries {
            let (true, places) = entry? else { continue };
            for param in self.pairs(CALIBRATION, places)? {
                let param = param?;
                let mut known = false;
                for entry in special.clone() {
                    for other in self.pairs(CALIBRATION, entry?.1)? {
                        let other = other?;
                        known |= (other.instance, other.id) == (param.instance, param.id);
                    }
                }
                if !known {
                    each(param)?;
                }
            }
        }
        Ok(())
    }
    /// The settings behind a tag of a sub-graph for these values, for example
    /// a volume or a sample rate.
    /// linux: TagDataSearchKeyTable, TagDataSearchLut
    pub fn tag(
        &self,
        id: u32,
        tag: u32,
        keys: &[Key],
    ) -> Result<impl Iterator<Item = Result<Param<'a>>> + Clone + use<'a>> {
        let mut all = self.chunk(*b"MTKT")?.counted(0, 3)?;
        let row = all.find(|row| (row.at(0), row.at(1)) == (id, tag));
        let at = row.ok_or(Error::Missing)?.at(2) as usize;
        let names = self.tag_keys(tag)?;
        let values = self.chunk(*b"MTLU")?;
        let (n, rows) = (values.word(at)? as usize, values.word(at + 4)?);
        if n != names.len() || n != keys.len() {
            return Err(Error::Missing);
        }
        let mut rows = values.rows(at + 8, rows, n + 2)?;
        let row = rows.find(|row| {
            let mut pairs = names.clone().zip(row.iter());
            pairs.all(|(id, v)| value(keys, id) == Some(v))
        });
        let row = row.ok_or(Error::Missing)?;
        self.pairs(TAGS, [row.at(n), row.at(n + 1)])
    }
    /// linux: FindTagKeyList
    fn tag_keys(&self, tag: u32) -> Result<impl ExactSizeIterator<Item = u32> + Clone + use<'a>> {
        let mut all = self.chunk(*b"MTKL")?.counted(0, 2)?;
        let row = all.find(|row| row.at(0) == tag).ok_or(Error::Missing)?;
        // The size of the list comes before its length.
        let pool = self.chunk(crate::POOL)?;
        let at = row.at(1).checked_add(4).ok_or(Error::Malformed)?;
        Ok(pool.counted(at, 1)?.map(|row| row.at(0)))
    }
}
/// None if it is for other keys. Otherwise whether it is for none at all, and
/// its places.
fn entry(
    names: View,
    values: View,
    keys: &[Key],
    name: u32,
    table: u32,
) -> Result<Option<(bool, [u32; 2])>> {
    let names = names.counted(name, 1)?.map(|row| row.at(0));
    let n = names.len();
    let at = table as usize;
    if values.word(at)? as usize != n {
        return Err(Error::Malformed);
    }
    let mut rows = values.rows(at + 8, values.word(at + 4)?, n + 3)?;
    let row = rows.find(|row| {
        let mut pairs = names.clone().zip(row.iter());
        pairs.all(|(id, v)| value(keys, id) == Some(v))
    });
    Ok(row.map(|row| (n == 0, [row.at(n), row.at(n + 1)])))
}
