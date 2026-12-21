//! First acquisition and final release for shared peripheral loaders.
//! linux: msm_subsystem_restart.c __subsystem_get and subsystem_put,
//! techpack/audio/dsp/adsp-loader.c adsp_load_fw,
//! drivers/soc/qcom/qdsp6v2/cdsp-loader.c cdsp_loader_do.
use super::{Controller, Demand, Node, Route, State};
use crate::{
    Invalid, Result,
    error::{NODE, STATE},
};
use hw::Diag;

/// One independent consumer of a managed processor. Assign separate
/// entries for independent acquisitions, including any persistent host
/// reference which keeps an already started processor online.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct User {
    member: usize,
    held: bool,
}
impl User {
    /// Bind a slot to a member of the caller-supplied node table.
    /// A pre-existing hold requires an online processor at startup.
    pub const fn new(member: usize, held: bool) -> Self {
        Self { member, held }
    }
    /// Processor index in the restart domain.
    pub const fn member(self) -> usize {
        self.member
    }
    /// Committed reference. Retained through coupled restarts. Use
    /// [Controller::ready] to check current availability as well.
    pub const fn held(self) -> bool {
        self.held
    }
}

/// A pending change remains private until all notifications have run.
#[derive(Clone, Copy)]
pub(super) struct Change {
    slot: usize,
    hold: bool,
}
impl Change {
    fn demand(self, users: &[User], online: bool) -> Option<Demand> {
        let member = users[self.slot].member;
        let needed = self.hold
            || users
                .iter()
                .enumerate()
                .any(|(i, u)| i != self.slot && u.member == member && u.held);
        match (needed, online) {
            (true, false) if self.hold => Some(Demand::Boot(member)),
            (false, true) => Some(Demand::Shutdown(member)),
            _ => None,
        }
    }
    /// Adopt the vote only when the selected transition has taken
    /// effect. An interrupted re-boot never erases an existing hold.
    fn finish(self, users: &mut [User], online: bool) {
        if self.hold == online {
            users[self.slot].held = self.hold;
        }
    }
}

impl<'a> Controller<'a> {
    /// Register processors and stable user slots together. A managed
    /// processor already running must have an explicit initial holder.
    /// Members without any users still accept direct boot and shutdown.
    pub fn with_users(
        nodes: &'a mut [Node<'a>],
        routes: &'a [Route<'a>],
        users: &'a mut [User],
    ) -> Result<Self> {
        let mut c = Self::new(nodes, routes)?;
        for user in users.iter() {
            let member = c.nodes.get(user.member).ok_or(NODE)?;
            if user.held && !member.online {
                return Err(STATE);
            }
        }
        c.users = users;
        for (i, n) in c.nodes.iter().enumerate() {
            if n.online && c.managed(i) && c.holders(i) == Some(0) {
                return Err(STATE);
            }
        }
        Ok(c)
    }
    pub(super) fn managed(&self, member: usize) -> bool {
        self.users.iter().any(|u| u.member == member)
    }
    /// Validate a user index and inspect its committed state.
    pub fn user(&self, slot: usize) -> Option<User> {
        self.users.get(slot).copied()
    }
    /// Number of committed holders, including during a restart.
    pub fn holders(&self, member: usize) -> Option<usize> {
        self.nodes.get(member)?;
        Some(
            self.users
                .iter()
                .filter(|u| u.member == member && u.held)
                .count(),
        )
    }
    /// The reference is held, its processor is online, and the domain is
    /// idle. After a restart, clients also need to rebind their services
    /// and validate any device-specific readiness conditions.
    pub fn ready(&self, slot: usize) -> bool {
        self.state == State::Idle
            && self
                .user(slot)
                .is_some_and(|user| user.held && self.nodes[user.member].online)
    }
    /// Acquire or release this user's reference. Reapplying the same
    /// request is idempotent. The first acquisition of an offline member
    /// initiates boot. The last release of an online member initiates
    /// shutdown. A returned demand has already started, so dispatch
    /// [Self::next] until completion before admitting another request.
    ///
    /// If recovery left a held member offline, requesting it again
    /// retries boot. Releasing a reference while offline never initiates
    /// boot even when other users retain that member.
    pub fn vote(
        &mut self,
        h: &(impl Diag + ?Sized),
        slot: usize,
        hold: bool,
    ) -> Result<Option<Demand>> {
        if self.state != State::Idle {
            return Err(STATE);
        }
        let u = self.user(slot).ok_or(Invalid::User)?;
        let change = Change { slot, hold };
        let demand = change.demand(self.users, self.nodes[u.member].online);
        if let Some(d) = demand {
            self.transition(h, d)?;
            self.change = Some(change);
        } else {
            self.users[slot].held = hold;
        }
        Ok(demand)
    }
    pub(super) fn finish_change(&mut self) {
        if let Some(change) = self.change.take() {
            let online = self.nodes[self.users[change.slot].member].online;
            change.finish(self.users, online);
        }
    }
}
#[cfg(kani)]
mod proofs {
    use super::*;
    #[kani::proof]
    #[kani::unwind(4)]
    fn sole_owner() {
        let member: usize = kani::any();
        let other: usize = kani::any();
        let slot = usize::from(kani::any::<bool>());
        let hold = kani::any();
        let online = kani::any();
        let users = [
            User::new(member, kani::any()),
            User::new(other, kani::any()),
        ];
        let d = Change { slot, hold }.demand(&users, online);
        let target = users[slot].member;
        let keep = users[1 - slot].held && member == other;
        assert_eq!(d == Some(Demand::Boot(target)), hold && !online);
        assert_eq!(
            d == Some(Demand::Shutdown(target)),
            !hold && !keep && online
        );
    }
    #[kani::proof]
    fn reconcile() {
        let mut users = [User::new(0, kani::any()), User::new(0, kani::any())];
        let old = users;
        let slot = usize::from(kani::any::<bool>());
        let hold = kani::any();
        let online = kani::any();
        Change { slot, hold }.finish(&mut users, online);
        assert_eq!(users[1 - slot], old[1 - slot]);
        assert_eq!(
            users[slot].held,
            if online == hold { hold } else { old[slot].held }
        );
    }
}
