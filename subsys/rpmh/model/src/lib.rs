//! RPMh endpoint that applies votes to a table and records requests.
#![forbid(unsafe_code)]
use core::future::{Future, ready};
use hw::{Diag, Kind, Sleep};
use rpmh::{Command, FastPath, PAYLOAD, Rpmh, Set, aoss::Aoss, crm};
use std::collections::BTreeMap;

/// One accepted request.
#[derive(Clone, Debug, PartialEq, Eq)]
pub struct Request {
    /// Power set.
    pub set: Set,
    /// The sender did not wait.
    pub posted: bool,
    /// Commands in order.
    pub commands: Vec<Command>,
}

/// Endpoint state.
#[derive(Default)]
pub struct Model {
    /// Requests in order of arrival.
    pub sent: Vec<Request>,
    /// Fail the request with this index, once.
    pub fail: Option<(usize, Kind)>,
    /// Refuse active requests.
    pub autonomous: bool,
    /// Commands of the fast path, with their last values.
    pub armed: Vec<Command>,
    /// Values that each fast request had, all of them.
    pub fired: Vec<Vec<u32>>,
    /// Fail the next fast request, which is then not sent.
    pub stuck: Option<Kind>,
    active: BTreeMap<u32, u32>,
    kept: [BTreeMap<u32, u32>; 2],
    batch: [Vec<Command>; 2],
}
impl Model {
    /// Value in force for a resource.
    pub fn active(&self, addr: u32) -> Option<u32> {
        self.active.get(&addr).copied()
    }
    /// Set the state a resource has before any request.
    pub fn preset(&mut self, addr: u32, value: u32) {
        self.active.insert(addr, value);
    }
    /// Value kept for the sleep or wake set.
    pub fn kept(&self, set: Set, addr: u32) -> Option<u32> {
        let i = set as usize;
        self.batch[i]
            .iter()
            .find(|c| c.addr == addr)
            .map(|c| c.data)
            .or_else(|| self.kept[i].get(&addr).copied())
    }
    // Accept and record one request.
    fn take(&mut self, set: Set, posted: bool, commands: &[Command]) -> Result<(), Kind> {
        if commands.is_empty() || commands.len() > PAYLOAD {
            return Err(Kind::Invalid);
        }
        if set == Set::Active && self.autonomous {
            return Err(Kind::Invalid);
        }
        if let Some((i, k)) = self.fail
            && i == self.sent.len()
        {
            self.fail = None;
            return Err(k);
        }
        self.sent.push(Request {
            set,
            posted,
            commands: commands.to_vec(),
        });
        Ok(())
    }
    fn direct(&mut self, set: Set, posted: bool, commands: &[Command]) -> Result<(), Kind> {
        self.take(set, posted, commands)?;
        for c in commands {
            if set == Set::Active {
                self.active.insert(c.addr, c.data);
                self.kept[1].insert(c.addr, c.data);
            } else {
                self.kept[set as usize].insert(c.addr, c.data);
            }
        }
        Ok(())
    }
    fn runs(&mut self, set: Set, commands: &[Command], sizes: &[u8]) -> Result<(), Kind> {
        if sizes.iter().map(|n| usize::from(*n)).sum::<usize>() != commands.len() {
            return Err(Kind::Invalid);
        }
        let mut rest = commands;
        for n in sizes {
            let (now, later) = rest.split_at(usize::from(*n));
            self.take(set, false, now)?;
            rest = later;
        }
        if set == Set::Active {
            self.active
                .extend(commands.iter().map(|c| (c.addr, c.data)));
        } else {
            self.batch[set as usize] = commands.to_vec();
        }
        Ok(())
    }
}
impl Rpmh for Model {
    type Error = Kind;
    fn autonomous(&self) -> bool {
        self.autonomous
    }
    fn write<H: Sleep + Diag + ?Sized>(
        &mut self,
        _: &H,
        set: Set,
        commands: &[Command],
    ) -> impl Future<Output = Result<(), Kind>> {
        ready(self.direct(set, false, commands))
    }
    fn post<H: Sleep + Diag + ?Sized>(
        &mut self,
        _: &H,
        commands: &[Command],
    ) -> impl Future<Output = Result<(), Kind>> {
        ready(self.direct(Set::Active, true, commands))
    }
    fn batch<H: Sleep + Diag + ?Sized>(
        &mut self,
        _: &H,
        set: Set,
        commands: &[Command],
        sizes: &[u8],
    ) -> impl Future<Output = Result<(), Kind>> {
        ready(self.runs(set, commands, sizes))
    }
    fn invalidate(&mut self) {
        self.batch = Default::default();
    }
    fn read<H: Sleep + Diag + ?Sized>(
        &mut self,
        _: &H,
        addr: u32,
    ) -> impl Future<Output = Result<u32, Kind>> {
        ready(Ok(self.active(addr).unwrap_or(0)))
    }
}
impl FastPath for Model {
    type Error = Kind;
    fn arm(&mut self, commands: &[Command]) -> Result<(), Kind> {
        if commands.is_empty() || commands.len() > PAYLOAD {
            return Err(Kind::Invalid);
        }
        self.armed = commands.to_vec();
        Ok(())
    }
    fn fire<H: Sleep + Diag + ?Sized>(
        &mut self,
        _: &H,
        values: &[u32],
        mask: u16,
    ) -> impl Future<Output = Result<(), Kind>> {
        if let Some(k) = self.stuck.take() {
            return ready(Err(k));
        }
        for (i, c) in self.armed.iter_mut().enumerate() {
            if mask & 1 << i != 0 {
                c.data = values[i];
            }
            self.active.insert(c.addr, c.data);
        }
        self.fired.push(self.armed.iter().map(|c| c.data).collect());
        ready(Ok(()))
    }
}

/// Resource manager that records votes.
#[derive(Default)]
pub struct Crm {
    /// Votes in order.
    pub votes: Vec<crm::Vote>,
    /// Hardware clients applied, in order.
    pub applied: Vec<u8>,
    /// Fail the vote with this index, once.
    pub fail: Option<(usize, Kind)>,
}
impl Crm {
    fn record(&mut self, v: crm::Vote) -> Result<(), Kind> {
        if let Some((i, k)) = self.fail
            && i == self.votes.len()
        {
            self.fail = None;
            return Err(k);
        }
        self.votes.push(v);
        Ok(())
    }
}
impl crm::Crm for Crm {
    type Error = Kind;
    fn vote<H: Sleep + Diag + ?Sized>(
        &mut self,
        _: &H,
        v: crm::Vote,
    ) -> impl Future<Output = Result<(), Kind>> {
        ready(self.record(v))
    }
    fn apply<H: Sleep + Diag + ?Sized>(
        &mut self,
        _: &H,
        client: u8,
    ) -> impl Future<Output = Result<(), Kind>> {
        self.applied.push(client);
        ready(Ok(()))
    }
    fn level(&self, index: u8) -> Result<u8, Kind> {
        let last = self
            .votes
            .iter()
            .rev()
            .find(|v| v.resource == crm::Resource::Level && v.index == index);
        Ok(last.map_or(0, |v| v.data as u8))
    }
}

/// Mailbox that records messages.
#[derive(Default)]
pub struct Mailbox(pub Vec<String>);
impl Mailbox {
    fn push(&mut self, m: &[u8]) -> Result<(), Kind> {
        if m.len() > rpmh::aoss::LENGTH {
            return Err(Kind::Invalid);
        }
        self.0
            .push(String::from_utf8(m.to_vec()).map_err(|_| Kind::Invalid)?);
        Ok(())
    }
}
impl Aoss for Mailbox {
    type Error = Kind;
    fn send<H: Sleep + Diag + ?Sized>(
        &mut self,
        _: &H,
        m: &[u8],
    ) -> impl Future<Output = Result<(), Kind>> {
        ready(self.push(m))
    }
}

/// Lay out a command database. Resources are grouped by the accelerator
/// their address names, which must be one of the three known ones.
pub fn database(rows: &[(&str, u32, &[u8])]) -> Vec<u8> {
    let mut head = vec![0; cmd_db::HEADER];
    head[4..8].copy_from_slice(&cmd_db::MAGIC);
    let mut body = Vec::new();
    for (i, id) in [3u16, 4, 5].into_iter().enumerate() {
        let own = || {
            rows.iter()
                .filter(|r| cmd_db::accelerator(r.1).is_some_and(|a| a as u16 == id))
        };
        let at = body.len();
        let data = at + own().count() * cmd_db::ENTRY;
        let mut blob = Vec::<u8>::new();
        for (name, addr, aux) in own() {
            body.extend(cmd_db::Name::new(name).expect("name").0);
            body.extend([0; 8]);
            body.extend(addr.to_le_bytes());
            body.extend((aux.len() as u16).to_le_bytes());
            body.extend((blob.len() as u16).to_le_bytes());
            blob.extend(*aux);
        }
        body.extend(blob);
        let o = 8 + i * cmd_db::SLAVE;
        let words = [id, at as u16, data as u16, own().count() as u16, 0x0100];
        for (j, v) in words.into_iter().enumerate() {
            head[o + j * 2..o + j * 2 + 2].copy_from_slice(&v.to_le_bytes());
        }
    }
    head.extend(body);
    head
}
