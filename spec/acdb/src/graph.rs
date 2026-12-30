//! Use cases and what they are made of.
use crate::{Database, Error, Key, POOL, Param, Params, Result, Words, value, view::View};

/// The sub-graphs of one use case.
#[derive(Debug, Clone, Copy)]
pub struct Graph<'a> {
    list: View<'a>,
    count: u32,
    properties: View<'a>,
}
/// One of them.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct SubGraph<'a> {
    /// Identifier.
    pub id: u32,
    /// Those that take what comes out of it.
    pub to: Words<'a>,
}
impl<'a> Database<'a> {
    /// The use case with exactly these keys, in any order.
    /// linux: DataProcSearchGkvKeyTable, DataProcSearchGkvLut
    pub fn graph(&self, keys: &[Key]) -> Result<Graph<'a>> {
        let tables = self.chunk(*b"GKVT")?;
        let values = self.chunk(*b"GKVL")?;
        let wide = keys.len();
        let mut at = 4;
        for _ in 0..tables.word(0)? {
            let (n, rows) = (tables.word(at)? as usize, tables.word(at + 4)?);
            let table = tables.rows(at + 8, rows, n.checked_add(1).ok_or(Error::Malformed)?)?;
            at += 8 + 4 * rows as usize * (n + 1);
            if n != wide {
                continue;
            }
            let same = |row: &Words| {
                let mut ids = row.iter().take(n);
                ids.all(|id| value(keys, id).is_some())
            };
            let Some(ids) = { table }.find(same) else {
                continue;
            };
            let place = ids.at(n) as usize;
            if values.word(place)? as usize != n {
                return Err(Error::Malformed);
            }
            let rows = values.word(place + 4)?;
            let mut rows = values.rows(place + 8, rows, n + 2)?;
            let found = rows.find(|row| {
                let mut pairs = ids.iter().take(n).zip(row.iter());
                pairs.all(|(id, v)| value(keys, id) == Some(v))
            });
            let row = found.ok_or(Error::Missing)?;
            return self.graph_at(row.at(n), row.at(n + 1));
        }
        Err(Error::Missing)
    }
    fn graph_at(&self, list: u32, properties: u32) -> Result<Graph<'a>> {
        let pool = self.chunk(POOL)?;
        let list = pool.from(list as usize)?;
        let len = (list.word(0)? as usize).checked_sub(4);
        let properties = pool.from(properties as usize)?;
        Ok(Graph {
            count: list.word(4)?,
            list: list.get(8, len.ok_or(Error::Malformed)?)?,
            properties,
        })
    }
    /// What joins two of its sub-graphs. Empty if nothing is needed.
    /// linux: AcdbGetSubgraphConnectionData
    pub fn connection(
        &self,
        from: u32,
        to: u32,
    ) -> Result<impl Iterator<Item = Result<Param<'a>>> + Clone + use<'a>> {
        let mut all = self.chunk(*b"SCLU")?.counted(0, 4)?;
        let row = all.find(|row| (row.at(0), row.at(1)) == (from, to));
        let row = row.ok_or(Error::Missing)?;
        self.pairs([*b"SCDE", *b"SCDO"], [row.at(2), row.at(3)])
    }
}
impl<'a> Graph<'a> {
    /// All sub-graphs in the order of the file. It ends after an error.
    pub fn sub_graphs(&self) -> impl Iterator<Item = Result<SubGraph<'a>>> + Clone + use<'a> {
        let (list, count) = (self.list, self.count);
        let mut at = Some(0);
        (0..count).map_while(move |_| {
            let here = at.take()?;
            let one = || {
                let len = (list.word(here + 4)? as usize).checked_mul(4);
                let to = list.get(here + 8, len.ok_or(Error::Malformed)?)?;
                let id = list.word(here)?;
                Ok(SubGraph {
                    id,
                    to: Words(to.0),
                })
            };
            let one = one();
            if let Ok(g) = one {
                at = Some(here + 8 + g.to.0.len());
            }
            Some(one)
        })
    }
    /// Containers, modules and links of one sub-graph, for the open command.
    /// linux: BuildSubgraphDataRsp
    pub fn properties(&self, id: u32) -> Result<Params<'a>> {
        let all = self.properties;
        let mut at = 8;
        for _ in 0..all.word(4)? {
            let len = all.word(at + 4)? as usize;
            if all.word(at)? == id {
                let one = all.get(at + 8, len)?;
                // What the driver has to know comes first.
                let spf = (one.word(0)? as usize).checked_add(4);
                let spf = spf.ok_or(Error::Malformed)?;
                let len = one.word(spf)? as usize;
                return Ok(Params(one.get(spf + 4, len)?.0));
            }
            at = (at + 8).checked_add(len).ok_or(Error::Malformed)?;
        }
        Err(Error::Missing)
    }
}
