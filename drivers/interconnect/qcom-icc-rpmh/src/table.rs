//! Requests and votes of one voter.
use crate::{
    Invalid, Result, Unsupported,
    canoe::BCMS,
    topology::{Bcm, Route},
    vote::{Hold, MANAGERS, Request, STATES, Scope, vote},
};
use cmd_db::{Db, aux};
use hw::ByteSource;
use interconnect::Bandwidth;

/// Encoded votes of every manager in every state, without a commit bit.
pub(crate) type Votes = [[u32; STATES]; MANAGERS];
pub(crate) const NONE: Votes = [[0; STATES]; MANAGERS];

pub(crate) struct Table<const N: usize> {
    pub(crate) managers: &'static [Bcm],
    first: usize,
    // Power states in use, and those a keepalive applies in.
    states: usize,
    awake: usize,
    pub(crate) factors: [aux::Bcm; MANAGERS],
    pub(crate) addr: [u32; MANAGERS],
    requests: [Option<Request>; N],
    pub(crate) sent: Votes,
    // Managers that have been voted for. The others keep what the boot
    // loader asked for.
    pub(crate) touched: u32,
    pub(crate) boot: bool,
    pub(crate) proxy: u32,
}
impl<const N: usize> Table<N> {
    pub(crate) const fn new(first: usize, count: usize, states: usize, awake: usize) -> Self {
        Self {
            managers: BCMS.split_at(first).1.split_at(count).0,
            first,
            states,
            awake,
            factors: [aux::Bcm {
                unit: 1,
                width: 1,
                vcd: 0,
            }; MANAGERS],
            addr: [0; MANAGERS],
            requests: [None; N],
            sent: NONE,
            touched: 0,
            boot: false,
            proxy: 0,
        }
    }
    pub(crate) const fn states(&self) -> usize {
        self.states
    }
    pub(crate) fn load<S: ByteSource>(&mut self, db: &Db<S>) -> Result<()> {
        for (i, b) in self.managers.iter().enumerate() {
            let e = db.get(b.name).ok_or(Unsupported::Absent(b.name))?;
            self.factors[i] = aux::Bcm::read(db, &e).ok_or(Unsupported::Absent(b.name))?;
            self.addr[i] = e.addr;
        }
        Ok(())
    }
    /// Managers that satisfy a test.
    pub(crate) fn select(&self, f: impl Fn(usize, &Bcm) -> bool) -> u32 {
        let hits = self.managers.iter().enumerate().filter(|(i, b)| f(*i, b));
        hits.fold(0, |m, (i, _)| m | 1 << i)
    }
    pub(crate) fn bind(&mut self, slot: usize, from: u16, to: u16, scope: Scope) -> Result<()> {
        let old = self.requests.get(slot).ok_or(Invalid::Slot(slot))?;
        if old.is_some_and(|r| r.average | r.peak != 0) {
            return Err(Invalid::Busy(slot).into());
        }
        let route = Route::find(from, to)?;
        let own = self.first..self.first + self.managers.len();
        if !route.managers().all(|b| own.contains(&b)) {
            return Err(Invalid::Voter.into());
        }
        self.requests[slot] = Some(Request {
            route,
            scope,
            ..Request::EMPTY
        });
        Ok(())
    }
    pub(crate) fn request(&self, slot: usize) -> Result<Request> {
        let r = self.requests.get(slot).copied().flatten();
        Ok(r.ok_or(Invalid::Slot(slot))?)
    }
    pub(crate) fn edit<const P: usize>(
        &self,
        slots: [usize; P],
        bw: [Bandwidth; P],
    ) -> Result<[(usize, Request); P]> {
        let mut out = [(0, Request::EMPTY); P];
        for (i, &slot) in slots.iter().enumerate() {
            if slots[..i].contains(&slot) {
                return Err(Invalid::Slot(slot).into());
            }
            let r = self.request(slot)?.with(bw[i]).ok_or(Invalid::Rate)?;
            out[i] = (slot, r);
        }
        Ok(out)
    }
    pub(crate) fn accept(&mut self, edits: &[(usize, Request)]) {
        for (slot, r) in edits {
            self.requests[*slot] = Some(*r);
        }
    }
    pub(crate) fn crossed(&self, edits: &[(usize, Request)]) -> u32 {
        self.select(|_, b| {
            let on = |r: &Request| b.members.iter().any(|m| r.route.has(*m));
            edits.iter().any(|(_, r)| on(r))
        })
    }
    /// Votes for the managers in `mask` with some requests replaced.
    pub(crate) fn votes(&self, mask: u32, edits: &[(usize, Request)]) -> Votes {
        let mut out = NONE;
        let requests = self.requests.iter().enumerate().filter_map(|(i, r)| {
            let new = edits.iter().find(|e| e.0 == i).map(|e| &e.1);
            new.or(r.as_ref())
        });
        for (i, b) in self.managers.iter().enumerate() {
            if mask >> i & 1 == 0 {
                continue;
            }
            let hold = Hold {
                boot: self.boot,
                proxy: self.proxy >> i & 1 != 0,
            };
            for (state, v) in out[i][..self.states].iter_mut().enumerate() {
                let awake = state < self.awake;
                *v = vote(b, self.factors[i], state, awake, hold, &requests).encode(false);
            }
        }
        out
    }
    /// Managers in `mask` whose votes differ from the ones sent.
    pub(crate) fn changed(&self, mask: u32, want: &Votes) -> u32 {
        mask & self.select(|i, _| self.touched >> i & 1 == 0 || want[i] != self.sent[i])
    }
    /// Position of a manager by name.
    pub(crate) fn position(&self, name: &str) -> Option<usize> {
        self.managers.iter().position(|b| b.name == name)
    }
    /// Last vote for a manager in a state.
    pub(crate) fn last(&self, name: &str, state: usize) -> Option<u32> {
        let i = self.position(name)?;
        (self.touched >> i & 1 != 0 && state < self.states).then(|| self.sent[i][state])
    }
}
