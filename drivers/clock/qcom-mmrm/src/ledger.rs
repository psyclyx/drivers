//! Who runs at what rate, and whether one more fits under the limit.
use crate::{
    Invalid, Result,
    canoe::Platform,
    current::{CORNERS, FLOOR, Profile},
};
/// Clocks one ledger can hold.
pub const CLIENTS: usize = 32;
/// Most resource manager instances and power states of a clock.
/// linux: MAX_HW_DRV_INSTANCES, MAX_POWER_STATES.
pub const VOTERS: (u8, u8) = (6, 5);
const VOTES: usize = VOTERS.0 as usize * VOTERS.1 as usize + 1;
const SOFTWARE: usize = VOTES - 1;
/// Row of a registered clock.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Client(u8);
/// Who gives way.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Priority {
    /// May have others slowed down when it does not fit.
    High,
    /// Is refused when it does not fit.
    Low,
}
/// Where a rate request comes from.
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq)]
pub enum Voter {
    /// A driver.
    #[default]
    Software,
    /// One power state of one hardware instance, for a clock the clock and
    /// resource manager runs. The clock then follows the highest request.
    Hardware {
        /// Manager instance.
        instance: u8,
        /// Power state.
        state: u8,
    },
}
/// One rate request.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Request {
    /// Rate, zero to stop.
    pub hz: u32,
    /// Hardware blocks that will run from the clock.
    pub blocks: u8,
    /// Hold the current without changing the clock yet.
    pub reserve: bool,
    /// Origin.
    pub voter: Voter,
}
impl Request {
    /// A driver's request for one block.
    pub const fn rate(hz: u32) -> Self {
        Self {
            hz,
            blocks: 1,
            reserve: false,
            voter: Voter::Software,
        }
    }
}
/// A clock to slow down, or one that may speed up again.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Change {
    /// Whose.
    pub client: Client,
    /// Rate at the corner it leaves.
    pub from: u32,
    /// Rate at the corner it goes to.
    pub to: u32,
    /// Its clock runs. Otherwise only a reservation shrinks.
    pub live: bool,
}
/// The answer to a request, not yet in force.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
#[must_use = "commit the proposal or the ledger does not change"]
pub struct Proposal {
    client: Client,
    request: Request,
    need: u8,
    serial: u32,
    /// Slow this clock down first.
    pub throttle: Option<Change>,
    /// Sum of all currents afterwards, in milliamperes.
    pub current: u32,
    /// The sum reaches the limit although nothing could give way. The
    /// vendor driver lets a high priority clock pass here. A caller that
    /// does not want to can drop the proposal.
    pub over: bool,
    /// Program the clock. False for a reservation or if nothing changes.
    pub program: bool,
}
#[derive(Clone, Copy)]
struct Entry {
    profile: Profile,
    priority: Priority,
    hardware: Option<(u8, u8)>,
    votes: [u32; VOTES],
    hz: u32,
    need: usize,
    blocks: u8,
    reserve: bool,
    /// Corner it was slowed down from.
    slowed: Option<usize>,
}
impl Entry {
    fn draw(&self, rail: usize) -> u32 {
        if self.hz == 0 {
            return 0;
        }
        self.profile.current(self.need, rail) * u32::from(self.blocks)
    }
}
/// One clock as a request would leave it. No blocks means stopped.
#[derive(Clone, Copy)]
struct Load {
    at: usize,
    need: usize,
    blocks: u32,
}
/// The current budget of the multimedia rail.
pub struct Ledger {
    platform: &'static Platform,
    clients: [Option<Entry>; CLIENTS],
    serial: u32,
}
impl Ledger {
    /// Start with nothing registered.
    pub const fn new(platform: &'static Platform) -> Self {
        assert!(platform.rows.len() <= CLIENTS);
        Self {
            platform,
            clients: [None; CLIENTS],
            serial: 0,
        }
    }
    fn entry(&self, c: Client) -> Result<&Entry> {
        let slot = self.clients.get(usize::from(c.0)).and_then(Option::as_ref);
        slot.ok_or(Invalid::Absent.into())
    }
    /// Take one clock by its controller and binding. `rates` lists what it
    /// can run at and the RPMh level each rate needs. `hardware` is the
    /// number of resource manager instances and power states that vote for
    /// it, if any do.
    /// linux: mmrm_sw_clk_client_register().
    pub fn register(
        &mut self,
        domain: crate::Domain,
        id: u16,
        priority: Priority,
        rates: &[(u32, u16)],
        hardware: Option<(u8, u8)>,
    ) -> Result<Client> {
        let rows = self.platform.rows;
        let at = rows.iter().position(|r| r.domain == domain && r.id == id);
        let at = at.ok_or(Invalid::Client)?;
        if self.clients[at].is_some() {
            return Err(Invalid::Client.into());
        }
        if hardware.is_some_and(|(i, s)| i == 0 || s == 0 || i > VOTERS.0 || s > VOTERS.1) {
            return Err(Invalid::Voter.into());
        }
        let row = rows[at];
        self.clients[at] = Some(Entry {
            profile: Profile::new(row.dynamic, row.leakage, &self.platform.corners, rates)?,
            priority,
            hardware,
            votes: [0; VOTES],
            hz: 0,
            need: 0,
            blocks: 1,
            reserve: false,
            slowed: None,
        });
        self.serial = self.serial.wrapping_add(1);
        Ok(Client(at as u8))
    }
    /// Give a clock back. Its current no longer counts, so stop it first.
    /// linux: mmrm_sw_clk_client_deregister().
    pub fn unregister(&mut self, c: Client) -> Result<()> {
        self.entry(c)?;
        self.clients[usize::from(c.0)] = None;
        self.serial = self.serial.wrapping_add(1);
        Ok(())
    }
    /// Accounted rate of one clock.
    pub fn rate(&self, c: Client) -> Result<u32> {
        Ok(self.entry(c)?.hz)
    }
    /// Figures of one clock.
    pub fn profile(&self, c: Client) -> Result<&Profile> {
        Ok(&self.entry(c)?.profile)
    }
    /// Corner of the rail: the highest any running clock needs.
    pub fn corner(&self) -> usize {
        let running = self.clients.iter().flatten().filter(|e| e.hz != 0);
        running.map(|e| e.need).max().unwrap_or(0)
    }
    /// Sum of all currents in milliamperes.
    pub fn current(&self) -> u32 {
        let rail = self.corner();
        let all = self.clients.iter().flatten();
        all.map(|e| e.draw(rail)).fold(0, u32::saturating_add)
    }
    /// Weigh a request without changing anything. To raise a clock, first
    /// act on [`Proposal::throttle`], then [`Self::commit`], then program
    /// it. To lower one, program it before the commit, so that the ledger
    /// never counts less than what runs.
    /// linux: mmrm_sw_clk_client_setval(), mmrm_sw_check_peak_current().
    pub fn propose(&self, c: Client, request: Request) -> Result<Proposal> {
        let at = usize::from(c.0);
        let e = self.entry(c)?;
        let hz = Self::effective(e, request)?;
        let row = self.platform.rows[at];
        if hz != 0 && !(1..=row.blocks).contains(&request.blocks) {
            return Err(Invalid::Blocks.into());
        }
        let need = if hz == 0 { 0 } else { e.profile.need(hz) };
        let blocks = u32::from(request.blocks);
        let own = Load {
            at,
            need,
            blocks: if hz == 0 { 0 } else { blocks },
        };
        let mut current = self.weigh(own, None);
        let mut throttle = None;
        let limit = self.platform.limit;
        if current >= limit && current > self.current() {
            if e.priority == Priority::Low {
                return Err(Invalid::Peak(current).into());
            }
            if let Some((change, rest)) = self.victim(own) {
                throttle = Some(change);
                current = rest;
            }
        }
        let same = e.hz == hz && e.blocks == request.blocks && e.hardware.is_none();
        Ok(Proposal {
            client: c,
            request,
            need: need as u8,
            serial: self.serial,
            throttle,
            current,
            over: current >= limit,
            program: !request.reserve && (!same || e.reserve),
        })
    }
    /// The rate the clock would run at, over all of its voters.
    /// linux: mmrm_sw_get_max_crm_rate().
    fn effective(e: &Entry, request: Request) -> Result<u32> {
        let slot = Self::slot(e, request.voter)?;
        if e.hardware.is_none() {
            return Ok(request.hz);
        }
        let votes = e.votes.iter().enumerate();
        let rest = votes.filter(|v| v.0 != slot).map(|v| *v.1).max();
        Ok(rest.unwrap_or(0).max(request.hz))
    }
    fn slot(e: &Entry, voter: Voter) -> Result<usize> {
        match (voter, e.hardware) {
            (Voter::Software, _) => Ok(SOFTWARE),
            (Voter::Hardware { instance, state }, Some((i, s))) if instance < i && state < s => {
                Ok(usize::from(instance) * usize::from(VOTERS.1) + usize::from(state))
            }
            _ => Err(Invalid::Voter.into()),
        }
    }
    /// The sum with one clock at a new load and perhaps another at its
    /// lowest corner. Slowing the clock that holds the rail up lowers the
    /// voltage, at which all the others draw more.
    fn weigh(&self, own: Load, slowed: Option<usize>) -> u32 {
        let others = self.clients.iter().enumerate().filter_map(|(at, e)| {
            let e = e.as_ref()?;
            let need = if slowed == Some(at) { FLOOR } else { e.need };
            (at != own.at && e.hz != 0).then_some((e, need))
        });
        let rail = others.clone().map(|(_, need)| need).max().unwrap_or(0);
        let rail = if own.blocks == 0 {
            rail
        } else {
            rail.max(own.need)
        };
        let sum = others
            .map(|(e, need)| e.profile.current(need, rail) * u32::from(e.blocks))
            .fold(0, u32::saturating_add);
        let own = self.clients[own.at]
            .as_ref()
            .map_or(0, |e| e.profile.current(own.need, rail) * own.blocks);
        sum.saturating_add(own)
    }
    /// The first clock of the platform's order whose slowing brings the sum
    /// below the limit, and that sum.
    /// linux: mmrm_sw_throttle_low_priority_client().
    fn victim(&self, own: Load) -> Option<(Change, u32)> {
        self.platform.yields.iter().find_map(|&at| {
            let e = self.clients[usize::from(at)].as_ref()?;
            if usize::from(at) == own.at || e.hz == 0 || e.need <= FLOOR {
                return None;
            }
            let rest = self.weigh(own, Some(at.into()));
            let change = Change {
                client: Client(at),
                from: e.profile.rate(e.need),
                to: e.profile.rate(FLOOR),
                live: !e.reserve,
            };
            (rest < self.platform.limit).then_some((change, rest))
        })
    }
    /// Enter a proposal. The clock to slow down must run slower by now.
    pub fn commit(&mut self, p: Proposal) -> Result<()> {
        if p.serial != self.serial {
            return Err(Invalid::Stale.into());
        }
        if let Some(change) = p.throttle
            && let Some(e) = &mut self.clients[usize::from(change.client.0)]
        {
            e.slowed = Some(e.need.max(e.slowed.unwrap_or(0)));
            e.hz = change.to;
            e.need = FLOOR;
            e.reserve = false;
        }
        let hz = Self::effective(self.entry(p.client)?, p.request)?;
        if let Some(e) = &mut self.clients[usize::from(p.client.0)] {
            let slot = Self::slot(e, p.request.voter)?;
            e.votes[slot] = p.request.hz;
            e.hz = hz;
            e.need = usize::from(p.need);
            e.blocks = p.request.blocks.max(1);
            e.reserve = p.request.reserve;
            // Its owner has decided anew.
            e.slowed = None;
        }
        self.serial = self.serial.wrapping_add(1);
        Ok(())
    }
    /// A clock that was slowed down and would fit again at its old corner.
    /// Tell its owner, who then asks for the rate it wants. Each is
    /// reported once. Call this after a commit until it returns nothing.
    /// linux: mmrm_reinstate_throttled_client().
    pub fn relieved(&mut self) -> Option<Change> {
        for at in 0..CLIENTS {
            let Some(e) = &self.clients[at] else { continue };
            let Some(need) = e.slowed else { continue };
            let back = Load {
                at,
                need,
                blocks: e.blocks.into(),
            };
            if self.weigh(back, None) >= self.platform.limit {
                continue;
            }
            if let Some(e) = &mut self.clients[at] {
                e.slowed = None;
                return Some(Change {
                    client: Client(at as u8),
                    from: e.profile.rate(e.need),
                    to: e.profile.rate(need),
                    live: !e.reserve,
                });
            }
        }
        None
    }
}
const _: () = assert!(CORNERS > FLOOR);
