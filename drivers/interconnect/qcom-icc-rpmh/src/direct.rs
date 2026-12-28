//! Votes through a resource state coordinator. linux: commit_rpmh.
use crate::{
    Error, Invalid, Noc, Result, State, Unsupported,
    error::fault,
    table::{Table, Votes},
    vote::{Batch, MANAGERS, Scope},
};
use cmd_db::Db;
use hw::{ByteSource, Diag, Sleep, lifecycle::enter};
use interconnect::{Bandwidth, Path};
use rpmh::{PAYLOAD, Rpmh, Set};

/// A coordinator that takes bandwidth votes.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Voter {
    /// Application processors, `hlos`.
    Apps,
    /// Camera front end 0, `cam_ife_0`. The hardware runs the active state.
    Camera0,
    /// Camera front end 1.
    Camera1,
    /// Camera front end 2.
    Camera2,
}

/// Bandwidth votes of one voter for up to `N` paths.
pub struct Direct<const N: usize> {
    voter: Voter,
    state: State,
    table: Table<N>,
    // Managers by clock domain. The lowest domain takes longest.
    order: [u8; MANAGERS],
}
impl<const N: usize> Direct<N> {
    /// No paths, no votes.
    #[must_use]
    pub const fn new(voter: Voter) -> Self {
        let (first, count) = match voter {
            Voter::Apps => (0, 21),
            Voter::Camera0 => (21, 6),
            Voter::Camera1 => (27, 6),
            Voter::Camera2 => (33, 6),
        };
        Self {
            voter,
            state: State::New,
            table: Table::new(first, count, 3, 2),
            order: [0; MANAGERS],
        }
    }
    /// Lifecycle state.
    pub const fn state(&self) -> State {
        self.state
    }
    /// Bind a client slot to the path between two nodes. A slot that holds
    /// a vote must be released first. linux: of_icc_get, icc_set_tag.
    pub fn bind(&mut self, slot: usize, from: u16, to: u16, scope: Scope) -> Result<()> {
        self.table.bind(slot, from, to, scope)
    }
    /// Look up all managers, then hold full bandwidth wherever a client may
    /// already be running, until [`Self::sync`].
    /// linux: qcom_icc_bcm_init, icc_node_add.
    pub async fn start<B: Rpmh + ?Sized, S: ByteSource, H: Sleep + Diag + ?Sized>(
        &mut self,
        bus: &mut B,
        h: &H,
        db: &Db<S>,
    ) -> Result<()> {
        self.expect(State::New)?;
        self.table.load(db)?;
        let factors = &self.table.factors[..self.table.managers.len()];
        for f in factors {
            if factors.iter().filter(|o| o.vcd == f.vcd).count() > PAYLOAD {
                return Err(Unsupported::Domain(f.vcd).into());
            }
        }
        for (i, o) in self.order.iter_mut().enumerate() {
            *o = i as u8;
        }
        self.order[..factors.len()].sort_unstable_by_key(|i| (factors[usize::from(*i)].vcd, *i));
        self.table.boot = true;
        let mask = self
            .table
            .select(|_, b| (0..b.members.len()).any(|i| b.boots(i)));
        self.commit(bus, h, mask, true).await
    }
    /// Every client has made its first request: drop the boot votes.
    /// linux: icc_sync_state.
    pub async fn sync<B: Rpmh + ?Sized, H: Sleep + Diag + ?Sized>(
        &mut self,
        bus: &mut B,
        h: &H,
    ) -> Result<()> {
        self.expect(State::Running)?;
        self.table.boot = false;
        self.commit(bus, h, self.table.touched, false).await
    }
    /// Keep the managers running that the QoS registers of `noc` need, or
    /// none. Enable the clocks of the provider after this, program with
    /// [`crate::qos::apply`], and undo both.
    /// linux: enable_qos_deps, disable_qos_deps.
    pub async fn hold<B: Rpmh + ?Sized, H: Sleep + Diag + ?Sized>(
        &mut self,
        bus: &mut B,
        h: &H,
        noc: Option<Noc>,
    ) -> Result<()> {
        self.expect(State::Running)?;
        let new = self
            .table
            .select(|_, b| noc.is_some_and(|n| b.proxy.contains(&n)));
        let mask = new | self.table.proxy;
        self.table.proxy = new;
        self.commit(bus, h, mask, false).await
    }
    /// Replace the request of one slot.
    pub async fn set<B: Rpmh + ?Sized, H: Sleep + Diag + ?Sized>(
        &mut self,
        bus: &mut B,
        h: &H,
        slot: usize,
        bw: Bandwidth,
    ) -> Result<()> {
        self.set_all(bus, h, [slot], [bw]).await
    }
    /// Replace the requests of several slots as one.
    pub async fn set_all<const P: usize, B: Rpmh + ?Sized, H: Sleep + Diag + ?Sized>(
        &mut self,
        bus: &mut B,
        h: &H,
        slots: [usize; P],
        bw: [Bandwidth; P],
    ) -> Result<()> {
        self.expect(State::Running)?;
        let edits = self.table.edit(slots, bw)?;
        let mask = self.table.crossed(&edits);
        let want = self.table.votes(mask, &edits);
        self.apply(bus, h, mask, &want, false).await?;
        self.table.accept(&edits);
        Ok(())
    }
    /// Send all accepted requests again after a failed or cancelled call.
    pub async fn restore<B: Rpmh + ?Sized, H: Sleep + Diag + ?Sized>(
        &mut self,
        bus: &mut B,
        h: &H,
    ) -> Result<()> {
        if self.state == State::New {
            return Err(Invalid::State.into());
        }
        self.commit(bus, h, self.table.touched, true).await
    }
    /// Bandwidth accepted for a slot, rounded up to kB/s.
    pub fn requested(&self, slot: usize) -> Result<Bandwidth> {
        let r = self.table.request(slot)?;
        Ok(Bandwidth::kbps(r.average, r.peak))
    }
    /// Last vote for a manager. `None` while the boot loader's vote holds.
    pub fn sent(&self, manager: &str, set: Set) -> Option<u32> {
        self.table.last(manager, slot_of(set))
    }
    /// A borrowed path for one slot.
    pub fn port(&mut self, slot: usize) -> Port<'_, N> {
        Port { voter: self, slot }
    }
    /// A borrowed group of paths that change as one.
    pub fn group<const P: usize>(&mut self, slots: [usize; P]) -> Group<'_, N, P> {
        Group { voter: self, slots }
    }
    fn expect(&self, s: State) -> Result<()> {
        if self.state == s {
            Ok(())
        } else {
            Err(Invalid::State.into())
        }
    }
    async fn commit<B: Rpmh + ?Sized, H: Sleep + Diag + ?Sized>(
        &mut self,
        bus: &mut B,
        h: &H,
        mask: u32,
        force: bool,
    ) -> Result<()> {
        let want = self.table.votes(mask, &[]);
        self.apply(bus, h, mask, &want, force).await
    }
    async fn apply<B: Rpmh + ?Sized, H: Sleep + Diag + ?Sized>(
        &mut self,
        bus: &mut B,
        h: &H,
        mask: u32,
        want: &Votes,
        force: bool,
    ) -> Result<()> {
        let mask = if force {
            mask
        } else {
            self.table.changed(mask, want)
        };
        if mask != 0 {
            enter(h, &mut self.state, State::Changing);
            if let Err(e) = self.send(bus, h, mask, want, force).await {
                enter(h, &mut self.state, State::Failed);
                return Err(e);
            }
        }
        if self.state != State::Running {
            enter(h, &mut self.state, State::Running);
        }
        Ok(())
    }
    fn batch(&self, votes: &Votes, state: usize, mask: u32) -> Batch {
        let t = &self.table;
        let picks = self.order[..t.managers.len()]
            .iter()
            .map(|i| usize::from(*i))
            .filter(|i| mask >> i & 1 != 0)
            .map(|i| (t.factors[i].vcd, t.addr[i], votes[i][state]));
        // Sleep votes run with nobody left to wait.
        Batch::new(picks, state != SLEEP)
    }
    async fn send<B: Rpmh + ?Sized, H: Sleep + Diag + ?Sized>(
        &mut self,
        bus: &mut B,
        h: &H,
        mask: u32,
        want: &Votes,
        force: bool,
    ) -> Result<()> {
        // A manager without a vote so far has unknown contents.
        let fresh = |t: &Table<N>, i: usize| force || t.touched >> i & 1 == 0;
        let now = self.voter == Voter::Apps && !bus.autonomous();
        let t = &mut self.table;
        let active = mask & t.select(|i, _| fresh(t, i) || want[i][ACTIVE] != t.sent[i][ACTIVE]);
        let later =
            mask & t.select(|i, _| fresh(t, i) || want[i][WAKE..=SLEEP] != t.sent[i][WAKE..=SLEEP]);
        t.touched |= mask;
        for (i, v) in want.iter().enumerate() {
            if mask >> i & 1 != 0 {
                t.sent[i] = *v;
            }
        }
        if now && active != 0 {
            let b = self.batch(want, ACTIVE, active);
            bus.batch(h, Set::Active, b.commands(), b.sizes())
                .await
                .map_err(fault)?;
        }
        if later == 0 {
            return Ok(());
        }
        // Both sets are replaced as a whole. A manager that keeps its vote
        // in sleep needs none.
        bus.invalidate();
        let t = &self.table;
        let differ = t.touched & t.select(|i, _| !now || t.sent[i][WAKE] != t.sent[i][SLEEP]);
        if differ == 0 {
            return Ok(());
        }
        for (set, state) in [(Set::Wake, WAKE), (Set::Sleep, SLEEP)] {
            let b = self.batch(&self.table.sent, state, differ);
            bus.batch(h, set, b.commands(), b.sizes())
                .await
                .map_err(fault)?;
        }
        Ok(())
    }
}
// linux: QCOM_ICC_BUCKET_AMC and its neighbours.
const ACTIVE: usize = 0;
const WAKE: usize = 1;
const SLEEP: usize = 2;
const fn slot_of(set: Set) -> usize {
    match set {
        Set::Active => ACTIVE,
        Set::Wake => WAKE,
        Set::Sleep => SLEEP,
    }
}

/// One client of a [`Direct`] voter.
pub struct Port<'a, const N: usize> {
    voter: &'a mut Direct<N>,
    slot: usize,
}
impl<B: Rpmh + ?Sized, const N: usize> Path<B> for Port<'_, N> {
    type Error = Error;
    async fn request<H: Sleep + Diag + ?Sized>(
        &mut self,
        bus: &mut B,
        h: &H,
        bw: Bandwidth,
    ) -> Result<()> {
        self.voter.set(bus, h, self.slot, bw).await
    }
}
/// Several paths of a [`Direct`] voter.
pub struct Group<'a, const N: usize, const P: usize> {
    voter: &'a mut Direct<N>,
    slots: [usize; P],
}
impl<B: Rpmh + ?Sized, const N: usize, const P: usize> Path<B, [Bandwidth; P]> for Group<'_, N, P> {
    type Error = Error;
    async fn request<H: Sleep + Diag + ?Sized>(
        &mut self,
        bus: &mut B,
        h: &H,
        bw: [Bandwidth; P],
    ) -> Result<()> {
        self.voter.set_all(bus, h, self.slots, bw).await
    }
}
