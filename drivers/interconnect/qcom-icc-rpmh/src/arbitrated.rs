//! Votes through a hardware arbiter. linux: commit_crm.
use crate::{
    Error, Invalid, Result, State,
    canoe::BCMS,
    error::fault,
    table::{Table, Votes},
    vote::Scope,
};
use cmd_db::Db;
use hw::{ByteSource, Diag, Sleep, lifecycle::enter};
use interconnect::{Bandwidth, Path};
use rpmh::{
    bcm::{COMMIT, VALID},
    crm::{Client, Crm, Resource, Vote, state},
};

/// A client of a resource manager that votes for bandwidth.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Arbiter {
    /// PCIe link 0, `pcie_crm_hw_0`, with five link states.
    Pcie,
    /// Display software, `disp_crm_sw_0`. Its votes hold at once.
    DisplaySoftware,
    /// Display block 0 to 8, `disp_crm_hw_0` and following, with an idle
    /// and a busy state.
    Display(u8),
}
impl Arbiter {
    /// Client at the resource manager. The device tree numbers the display
    /// software client 1.
    #[must_use]
    pub const fn client(self) -> Client {
        match self {
            Self::Pcie => Client::Hardware(0),
            Self::DisplaySoftware => Client::Software(1),
            Self::Display(n) => Client::Hardware(n),
        }
    }
    /// Power states in use. linux: qcom,crm-pwr-states.
    #[must_use]
    pub const fn states(self) -> usize {
        match self {
            Self::Pcie => 5,
            Self::DisplaySoftware => 1,
            Self::Display(_) => 2,
        }
    }
}
const PCIE: usize = 39;
const SOFTWARE: usize = 45;
const DISPLAY: usize = 50;

/// Bandwidth votes of one client for up to `N` paths.
pub struct Arbitrated<const N: usize> {
    client: Client,
    state: State,
    table: Table<N>,
}
impl<const N: usize> Arbitrated<N> {
    /// No paths, no votes.
    pub fn new(who: Arbiter) -> Result<Self> {
        let (first, count) = match who {
            Arbiter::Pcie => (PCIE, 6),
            Arbiter::DisplaySoftware => (SOFTWARE, 5),
            Arbiter::Display(n) if n < 9 => (DISPLAY + 5 * usize::from(n), 5),
            Arbiter::Display(_) => return Err(Invalid::Voter.into()),
        };
        debug_assert!(first + count <= BCMS.len());
        Ok(Self {
            client: who.client(),
            state: State::New,
            table: Table::new(first, count, who.states(), 0),
        })
    }
    /// Lifecycle state.
    pub const fn state(&self) -> State {
        self.state
    }
    /// Look up the conversion factors. Sends nothing.
    pub fn start<S: ByteSource, H: Diag + ?Sized>(&mut self, h: &H, db: &Db<S>) -> Result<()> {
        if self.state != State::New {
            return Err(Invalid::State.into());
        }
        self.table.load(db)?;
        enter(h, &mut self.state, State::Running);
        Ok(())
    }
    /// Bind a client slot to the path between two nodes, for some power
    /// states of the client. linux: of_icc_get, icc_set_tag.
    pub fn bind(&mut self, slot: usize, from: u16, to: u16, scope: Scope) -> Result<()> {
        self.table.bind(slot, from, to, scope)
    }
    /// Replace the request of one slot. The votes of a hardware client
    /// wait for [`Crm::apply`], which its owner calls once the clock votes
    /// are in place too.
    pub async fn set<C: Crm + ?Sized, H: Sleep + Diag + ?Sized>(
        &mut self,
        crm: &mut C,
        h: &H,
        slot: usize,
        bw: Bandwidth,
    ) -> Result<()> {
        self.set_all(crm, h, [slot], [bw]).await
    }
    /// Replace the requests of several slots at once, for instance those
    /// of the idle and the busy state of a display block.
    pub async fn set_all<C: Crm + ?Sized, H: Sleep + Diag + ?Sized, const P: usize>(
        &mut self,
        crm: &mut C,
        h: &H,
        slots: [usize; P],
        bw: [Bandwidth; P],
    ) -> Result<()> {
        if self.state != State::Running {
            return Err(Invalid::State.into());
        }
        let edits = self.table.edit(slots, bw)?;
        let mask = self.table.crossed(&edits);
        let want = self.table.votes(mask, &edits);
        let mask = self.table.changed(mask, &want);
        if mask != 0 {
            self.send(crm, h, mask, &want, false).await?;
        }
        self.table.accept(&edits);
        Ok(())
    }
    /// Send all accepted requests again after a failed or cancelled call,
    /// or after the resource manager lost its votes.
    pub async fn restore<C: Crm + ?Sized, H: Sleep + Diag + ?Sized>(
        &mut self,
        crm: &mut C,
        h: &H,
    ) -> Result<()> {
        if self.state == State::New {
            return Err(Invalid::State.into());
        }
        let mask = self.table.touched;
        let want = self.table.votes(mask, &[]);
        self.send(crm, h, mask, &want, true).await
    }
    /// Bandwidth accepted for a slot, rounded up to kB/s.
    pub fn requested(&self, slot: usize) -> Result<Bandwidth> {
        let r = self.table.request(slot)?;
        Ok(Bandwidth::kbps(r.average, r.peak))
    }
    /// Last vote for a manager in a power state of the client.
    pub fn sent(&self, manager: &str, state: usize) -> Option<u32> {
        self.table.last(manager, state)
    }
    /// A borrowed path for one slot.
    pub fn port(&mut self, slot: usize) -> ArbitratedPort<'_, N> {
        ArbitratedPort { voter: self, slot }
    }
    /// Several slots as one borrowed path.
    pub fn group<const P: usize>(&mut self, slots: [usize; P]) -> ArbitratedGroup<'_, N, P> {
        ArbitratedGroup { voter: self, slots }
    }
    async fn send<C: Crm + ?Sized, H: Sleep + Diag + ?Sized>(
        &mut self,
        crm: &mut C,
        h: &H,
        mask: u32,
        want: &Votes,
        force: bool,
    ) -> Result<()> {
        enter(h, &mut self.state, State::Changing);
        for (i, v) in want.iter().enumerate() {
            if mask >> i & 1 == 0 {
                continue;
            }
            let all = force || self.table.touched >> i & 1 == 0;
            let old = self.table.sent[i];
            self.table.touched |= 1 << i;
            self.table.sent[i] = *v;
            for s in (0..self.table.states()).filter(|s| all || old[*s] != v[*s]) {
                let vote = Vote {
                    client: self.client,
                    resource: Resource::PassThrough,
                    index: self.table.managers[i].node,
                    state: match self.client {
                        Client::Hardware(_) => s as u8,
                        Client::Software(_) => [state::ACTIVE, state::WAKE, state::SLEEP][s],
                    },
                    // The arbiter wants both flags on every vote.
                    data: v[s] | COMMIT | VALID,
                };
                if let Err(e) = crm.vote(h, vote).await {
                    enter(h, &mut self.state, State::Failed);
                    return Err(fault(e));
                }
            }
        }
        enter(h, &mut self.state, State::Running);
        Ok(())
    }
}
/// One client of an [`Arbitrated`] voter.
pub struct ArbitratedPort<'a, const N: usize> {
    voter: &'a mut Arbitrated<N>,
    slot: usize,
}
impl<C: Crm + ?Sized, const N: usize> Path<C> for ArbitratedPort<'_, N> {
    type Error = Error;
    async fn request<H: Sleep + Diag + ?Sized>(
        &mut self,
        crm: &mut C,
        h: &H,
        bw: Bandwidth,
    ) -> Result<()> {
        self.voter.set(crm, h, self.slot, bw).await
    }
}
/// Several paths of an [`Arbitrated`] voter.
pub struct ArbitratedGroup<'a, const N: usize, const P: usize> {
    voter: &'a mut Arbitrated<N>,
    slots: [usize; P],
}
impl<C: Crm + ?Sized, const N: usize, const P: usize> Path<C, [Bandwidth; P]>
    for ArbitratedGroup<'_, N, P>
{
    type Error = Error;
    async fn request<H: Sleep + Diag + ?Sized>(
        &mut self,
        crm: &mut C,
        h: &H,
        bw: [Bandwidth; P],
    ) -> Result<()> {
        self.voter.set_all(crm, h, self.slots, bw).await
    }
}
