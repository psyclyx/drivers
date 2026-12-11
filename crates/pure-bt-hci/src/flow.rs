//! Flow control, the two credit schemes of HCI:
//!
//! * [`CmdFlow`]: command credits (`hdev->cmd_cnt`). Linux sends one
//!   command at a time: a Command Complete or Command Status with
//!   `Num_HCI_Command_Packets` non-zero sets the count back to one
//!   (`handle_cmd_cnt_and_timer`), zero leaves it at zero and starts the
//!   `HCI_NCMD_TIMEOUT` clock, and a reset in flight (`HCI_RESET`) keeps
//!   the controller's numbers from counting at all.
//! * [`DataFlow`]: controller buffer credits for ACL, LE, SCO and ISO
//!   packets (`hdev->acl_cnt`, `le_cnt`, `sco_cnt`, `iso_cnt`) and the
//!   per-connection in-flight count (`conn->sent`), returned by Number Of
//!   Completed Packets (`hci_num_comp_pkts_evt`) and by a disconnection
//!   (`hci_conn_del`).
//!
//! Both are plain values with `&mut self` methods and no I/O: the
//! caller (or [`Controller`](crate::Controller)) feeds them events and
//! asks before sending.

use pure_hw::Instant;

use crate::wire::Opcode;

/// Command credit state.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Hash)]
pub struct CmdFlow {
    /// Commands the host may send now (0 or 1, `hdev->cmd_cnt`).
    credits: u8,
    /// The command sent and not yet answered.
    outstanding: Option<Opcode>,
    /// A reset is in flight (`HCI_RESET`): ncmd values are ignored.
    resetting: bool,
    /// When the controller last said ncmd = 0 while nothing replenished it
    /// (the `ncmd_timer` start).
    ncmd_zero_since: Option<Instant>,
}

impl Default for CmdFlow {
    fn default() -> Self {
        Self::new()
    }
}

impl CmdFlow {
    /// One credit, nothing outstanding (`atomic_set(&hdev->cmd_cnt, 1)` in
    /// `hci_dev_init_sync`).
    #[must_use]
    pub const fn new() -> Self {
        Self {
            credits: 1,
            outstanding: None,
            resetting: false,
            ncmd_zero_since: None,
        }
    }

    /// May a command be sent now?
    #[inline]
    #[must_use]
    pub const fn can_send(&self) -> bool {
        self.credits > 0
    }

    /// The command awaiting its answer.
    #[inline]
    #[must_use]
    pub const fn outstanding(&self) -> Option<Opcode> {
        self.outstanding
    }

    /// Since when the controller has been refusing commands (ncmd 0).
    #[inline]
    #[must_use]
    pub const fn ncmd_zero_since(&self) -> Option<Instant> {
        self.ncmd_zero_since
    }

    /// A command went out (`hci_cmd_work`: `atomic_dec(&hdev->cmd_cnt)`);
    /// `HCI_OP_RESET` sets the reset flag (`hci_reset_sync`). Returns
    /// `false` (and changes nothing) when there was no credit.
    #[inline]
    pub fn sent(&mut self, op: Opcode) -> bool {
        if self.credits == 0 {
            return false;
        }
        self.credits -= 1;
        self.outstanding = Some(op);
        if op == Opcode::RESET {
            self.resetting = true;
        }
        true
    }

    /// A Command Complete or Command Status for `op` arrived carrying
    /// `ncmd` (`handle_cmd_cnt_and_timer`, plus `hci_cc_reset`'s
    /// `clear_bit(HCI_RESET)`). Returns `true` when it answers the
    /// outstanding command.
    #[inline]
    pub fn answered(&mut self, op: Opcode, ncmd: u8, now: Instant) -> bool {
        if !self.resetting {
            if ncmd > 0 {
                self.ncmd_zero_since = None;
                self.credits = 1;
            } else if self.ncmd_zero_since.is_none() {
                self.ncmd_zero_since = Some(now);
            }
        }
        let matched = self.outstanding == Some(op) && !op.is_nop();
        if matched {
            self.outstanding = None;
        }
        if op == Opcode::RESET {
            // hci_cc_reset clears HCI_RESET; the Reset's own completion
            // carries the controller's fresh credit count.
            self.resetting = false;
            if ncmd > 0 {
                self.credits = 1;
                self.ncmd_zero_since = None;
            }
        }
        matched
    }

    /// The outstanding command timed out (`hci_cmd_timeout`): forget it and
    /// take one credit back so the next command can go
    /// (`atomic_set(&hdev->cmd_cnt, 1)`).
    #[inline]
    pub fn timed_out(&mut self) {
        self.outstanding = None;
        self.resetting = false;
        self.credits = 1;
    }

    /// Back to the state after `hci_dev_init_sync` starts.
    #[inline]
    pub fn reset(&mut self) {
        *self = Self::new();
    }
}

/// `ACL_LINK`, `LE_LINK`, `SCO_LINK`/`ESCO_LINK` and the ISO links, as the
/// credit pool they draw from.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Hash)]
pub enum LinkType {
    /// BR/EDR ACL (`ACL_LINK`).
    Acl,
    /// LE ACL (`LE_LINK`).
    Le,
    /// SCO or eSCO.
    Sco,
    /// CIS, BIS or PA.
    Iso,
}

/// One pool: buffers the controller has (`*_pkts`) and free now (`*_cnt`).
#[derive(Debug, Clone, Copy, PartialEq, Eq, Hash, Default)]
pub struct Credits {
    /// Total.
    pub pkts: u16,
    /// Free.
    pub cnt: u16,
}

impl Credits {
    /// A full pool of `pkts`.
    #[must_use]
    pub const fn full(pkts: u16) -> Self {
        Self { pkts, cnt: pkts }
    }
    /// Return `n`, clamped at `pkts` (`hdev->acl_cnt += count; if (>
    /// acl_pkts) = acl_pkts`).
    #[inline]
    pub fn give_back(&mut self, n: u16) {
        self.cnt = self.cnt.saturating_add(n).min(self.pkts);
    }
}

/// One connection's accounting (`struct hci_conn`'s `handle`, `type`,
/// `sent`).
#[derive(Debug, Clone, Copy, PartialEq, Eq, Hash)]
pub struct Conn {
    /// Connection handle.
    pub handle: u16,
    /// Link type.
    pub link: LinkType,
    /// Packets sent and not yet reported complete.
    pub sent: u16,
}

/// Why a data packet may not be sent now.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Hash)]
pub enum SendError {
    /// No such connection.
    UnknownHandle,
    /// The pool has no free buffer: wait for Number Of Completed Packets.
    NoCredit,
}

/// Why a connection could not be added.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Hash)]
pub enum AddError {
    /// The handle is already in the table.
    Duplicate,
    /// The table is full.
    Full,
    /// The handle is outside 12 bits / reserved.
    BadHandle,
}

/// Data-path credits and the connection table, for up to `N`
/// connections.
#[derive(Debug, Clone, PartialEq, Eq)]
pub struct DataFlow<const N: usize = 8> {
    /// BR/EDR ACL pool.
    pub acl: Credits,
    /// LE pool (unused when `le.pkts == 0`: LE shares the ACL pool).
    pub le: Credits,
    /// SCO pool.
    pub sco: Credits,
    /// ISO pool.
    pub iso: Credits,
    conns: [Option<Conn>; N],
    last_tx: [Instant; 2],
}

impl<const N: usize> Default for DataFlow<N> {
    fn default() -> Self {
        Self::new()
    }
}

impl<const N: usize> DataFlow<N> {
    /// Empty pools, no connections.
    #[must_use]
    pub const fn new() -> Self {
        Self {
            acl: Credits { pkts: 0, cnt: 0 },
            le: Credits { pkts: 0, cnt: 0 },
            sco: Credits { pkts: 0, cnt: 0 },
            iso: Credits { pkts: 0, cnt: 0 },
            conns: [None; N],
            last_tx: [Instant::ZERO; 2],
        }
    }

    /// Fill the pools from the buffer sizes read at init (`hdev->acl_cnt =
    /// hdev->acl_pkts` in the `hci_cc_read_buffer_size` family). Drops
    /// every connection.
    pub fn configure(&mut self, acl: u16, le: u16, sco: u16, iso: u16) {
        *self = Self::new();
        self.acl = Credits::full(acl);
        self.le = Credits::full(le);
        self.sco = Credits::full(sco);
        self.iso = Credits::full(iso);
    }

    /// The pool `link` draws from: LE uses the ACL pool when the
    /// controller has no LE buffers (`hdev->le_pkts ? &le_cnt : &acl_cnt`).
    #[inline]
    #[must_use]
    pub const fn pool(&self, link: LinkType) -> &Credits {
        match link {
            LinkType::Le if self.le.pkts > 0 => &self.le,
            LinkType::Acl | LinkType::Le => &self.acl,
            LinkType::Sco => &self.sco,
            LinkType::Iso => &self.iso,
        }
    }

    #[inline]
    fn pool_mut(&mut self, link: LinkType) -> &mut Credits {
        match link {
            LinkType::Le if self.le.pkts > 0 => &mut self.le,
            LinkType::Acl | LinkType::Le => &mut self.acl,
            LinkType::Sco => &mut self.sco,
            LinkType::Iso => &mut self.iso,
        }
    }

    /// The connections.
    pub fn conns(&self) -> impl Iterator<Item = &Conn> {
        self.conns.iter().flatten()
    }

    /// The connection with `handle`.
    #[inline]
    #[must_use]
    pub fn conn(&self, handle: u16) -> Option<&Conn> {
        self.conns.iter().flatten().find(|c| c.handle == handle)
    }

    /// Connections of `link` (`hci_conn_num`).
    #[must_use]
    pub fn count(&self, link: LinkType) -> usize {
        self.conns().filter(|c| c.link == link).count()
    }

    /// A connection completed (`hci_conn_add` + `hci_conn_hash_add`).
    pub fn add(&mut self, handle: u16, link: LinkType) -> Result<(), AddError> {
        if handle > crate::wire::data::MAX_HANDLE {
            return Err(AddError::BadHandle);
        }
        if self.conn(handle).is_some() {
            return Err(AddError::Duplicate);
        }
        let slot = self
            .conns
            .iter_mut()
            .find(|c| c.is_none())
            .ok_or(AddError::Full)?;
        *slot = Some(Conn {
            handle,
            link,
            sent: 0,
        });
        Ok(())
    }

    /// A connection ended (`hci_conn_del`): its in-flight packets go back
    /// to the pool, or the whole pool is refilled when it was the last
    /// connection of its kind or the sum would overflow.
    pub fn remove(&mut self, handle: u16) -> Option<Conn> {
        let slot = self
            .conns
            .iter_mut()
            .find(|c| c.is_some_and(|c| c.handle == handle))?;
        let c = slot.take()?;
        let last = match c.link {
            LinkType::Le if self.le.pkts == 0 => {
                self.count(LinkType::Le) == 0 && self.count(LinkType::Acl) == 0
            }
            // A shared-pool LE connection keeps the ACL pool busy too.
            LinkType::Acl if self.le.pkts == 0 => {
                self.count(LinkType::Acl) == 0 && self.count(LinkType::Le) == 0
            }
            l => self.count(l) == 0,
        };
        let p = self.pool_mut(c.link);
        if last || u32::from(p.cnt) + u32::from(c.sent) > u32::from(p.pkts) {
            p.cnt = p.pkts;
        } else {
            p.cnt += c.sent;
        }
        Some(c)
    }

    /// Take a credit to send one packet on `handle` (the scheduler's
    /// `(*cnt)--; conn->sent++`), stamping the pool's last-transmit time
    /// for the stall check.
    #[inline]
    pub fn try_send(&mut self, handle: u16, now: Instant) -> Result<LinkType, SendError> {
        let i = self
            .conns
            .iter()
            .position(|c| c.is_some_and(|c| c.handle == handle))
            .ok_or(SendError::UnknownHandle)?;
        let link = self.conns[i].map_or(LinkType::Acl, |c| c.link);
        let p = self.pool_mut(link);
        if p.cnt == 0 {
            return Err(SendError::NoCredit);
        }
        p.cnt -= 1;
        if let Some(c) = self.conns[i].as_mut() {
            c.sent = c.sent.saturating_add(1);
        }
        match link {
            LinkType::Acl => self.last_tx[0] = now,
            LinkType::Le => self.last_tx[1] = now,
            _ => {}
        }
        Ok(link)
    }

    /// Undo a [`try_send`](Self::try_send) whose packet the transport
    /// refused.
    #[inline]
    pub fn unsend(&mut self, handle: u16) {
        if let Some(Some(c)) = self
            .conns
            .iter_mut()
            .find(|c| c.is_some_and(|c| c.handle == handle))
        {
            let link = c.link;
            c.sent = c.sent.saturating_sub(1);
            self.pool_mut(link).give_back(1);
        }
    }

    /// One `(handle, count)` pair of Number Of Completed Packets
    /// (`hci_num_comp_pkts_evt`): unknown handles are ignored, `sent`
    /// saturates at zero ("hcon %p sent %u < count %u"), and the pool is
    /// refilled by `count`, clamped at its size. Returns `false` when the
    /// controller completed more than was in flight.
    #[inline]
    pub fn completed(&mut self, handle: u16, count: u16) -> bool {
        let Some(Some(c)) = self
            .conns
            .iter_mut()
            .find(|c| c.is_some_and(|c| c.handle == handle))
        else {
            return true;
        };
        let consistent = c.sent >= count;
        c.sent = c.sent.saturating_sub(count);
        let link = c.link;
        self.pool_mut(link).give_back(count);
        consistent
    }

    /// `__check_timeout`: has `link`'s pool been empty with nothing sent
    /// for longer than `timeout` (`HCI_ACL_TX_TIMEOUT`)? The caller
    /// disconnects the connections with packets in flight
    /// (`hci_link_tx_to`).
    #[must_use]
    pub fn stalled(&self, link: LinkType, now: Instant, timeout: core::time::Duration) -> bool {
        let last = match link {
            LinkType::Acl => self.last_tx[0],
            LinkType::Le => self.last_tx[1],
            _ => return false,
        };
        self.pool(link).cnt == 0 && now.since(last) > timeout
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use core::time::Duration;
    use proptest::prelude::*;

    const T: Instant = Instant::ZERO;

    #[test]
    fn command_credits() {
        let mut f = CmdFlow::new();
        assert!(f.sent(Opcode::READ_BD_ADDR));
        assert!(!f.can_send() && !f.sent(Opcode::RESET));
        // A credits-only event (opcode 0) does not answer.
        assert!(!f.answered(Opcode(0), 1, T));
        assert!(f.can_send());
        assert_eq!(f.outstanding(), Some(Opcode::READ_BD_ADDR));
        // ncmd 0 leaves the count alone (Linux never decrements on it).
        assert!(f.answered(Opcode::READ_BD_ADDR, 0, Instant::from_nanos(5)));
        assert!(f.can_send());
        assert!(f.sent(Opcode::READ_LOCAL_VERSION));
        assert!(f.answered(Opcode::READ_LOCAL_VERSION, 0, Instant::from_nanos(6)));
        assert!(!f.can_send());
        assert_eq!(f.ncmd_zero_since(), Some(Instant::from_nanos(5)));
        assert!(!f.answered(Opcode(0), 0, Instant::from_nanos(9)));
        assert_eq!(f.ncmd_zero_since(), Some(Instant::from_nanos(5)));
        f.timed_out();
        assert!(f.can_send() && f.outstanding().is_none());
    }

    #[test]
    fn reset_ignores_stale_ncmd() {
        let mut f = CmdFlow::new();
        f.sent(Opcode::RESET);
        // A stale credit-only event during the reset does not count.
        f.answered(Opcode(0), 1, T);
        assert!(!f.can_send());
        assert!(f.answered(Opcode::RESET, 1, T));
        assert!(f.can_send());
    }

    #[test]
    fn data_credits_like_linux() {
        let mut d: DataFlow<4> = DataFlow::new();
        d.configure(2, 0, 0, 0);
        d.add(1, LinkType::Acl).unwrap();
        d.add(2, LinkType::Le).unwrap();
        assert_eq!(d.add(2, LinkType::Le), Err(AddError::Duplicate));
        assert_eq!(d.add(0x0f00, LinkType::Le), Err(AddError::BadHandle));
        assert_eq!(d.try_send(1, T), Ok(LinkType::Acl));
        // LE shares the ACL pool when le_pkts == 0.
        assert_eq!(d.try_send(2, T), Ok(LinkType::Le));
        assert_eq!(d.try_send(1, T), Err(SendError::NoCredit));
        assert_eq!(d.try_send(9, T), Err(SendError::UnknownHandle));
        assert!(d.stalled(
            LinkType::Acl,
            Instant::from_nanos(46_000_000_000),
            Duration::from_secs(45)
        ));
        assert!(d.completed(1, 1));
        assert_eq!(d.acl.cnt, 1);
        assert!(!d.completed(1, 5));
        assert_eq!(d.acl.cnt, 2);
        assert!(d.completed(7, 3));
        let c = d.remove(2).unwrap();
        assert_eq!(c.sent, 1);
        assert_eq!(d.acl.cnt, 2);
    }

    #[derive(Debug, Clone)]
    enum Op {
        Add(u16, u8),
        Remove(u16),
        Send(u16),
        Complete(u16, u16),
    }

    fn op() -> impl Strategy<Value = Op> {
        prop_oneof![
            (0u16..6, 0u8..4).prop_map(|(h, l)| Op::Add(h, l)),
            (0u16..6).prop_map(Op::Remove),
            (0u16..6).prop_map(Op::Send),
            (0u16..6, 0u16..5).prop_map(|(h, c)| Op::Complete(h, c)),
        ]
    }

    proptest! {
        /// Against any event sequence: no pool ever holds more than its
        /// size, and while the controller never completes more than was
        /// sent, free + in flight equals the pool size for every pool.
        #[test]
        fn pools_conserved(acl in 0u16..6, le in 0u16..4, sco in 0u16..3, ops in proptest::collection::vec(op(), 0..80)) {
            let mut d: DataFlow<4> = DataFlow::new();
            d.configure(acl, le, sco, 2);
            let links = [LinkType::Acl, LinkType::Le, LinkType::Sco, LinkType::Iso];
            let mut honest = true;
            for o in ops {
                match o {
                    Op::Add(h, l) => { let _ = d.add(h, links[usize::from(l)]); }
                    Op::Remove(h) => { d.remove(h); }
                    Op::Send(h) => { let _ = d.try_send(h, T); }
                    Op::Complete(h, c) => { honest &= d.completed(h, c); }
                }
                for p in [d.acl, d.le, d.sco, d.iso] { prop_assert!(p.cnt <= p.pkts); }
                if honest {
                    let mut pools = std::vec![(LinkType::Acl, d.acl), (LinkType::Sco, d.sco), (LinkType::Iso, d.iso)];
                    if d.le.pkts > 0 { pools.push((LinkType::Le, d.le)); }
                    for (l, p) in pools {
                        let shared = l == LinkType::Acl && d.le.pkts == 0;
                        let inflight: u32 = d.conns().filter(|c| c.link == l || (shared && c.link == LinkType::Le)).map(|c| u32::from(c.sent)).sum();
                        prop_assert_eq!(u32::from(p.cnt) + inflight, u32::from(p.pkts));
                    }
                }
            }
        }
    }
}
