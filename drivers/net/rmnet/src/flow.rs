//! Credit management, grant replacement and end-marker ordering.
//! linux: dfc_update_fc_map, dfc_adjust_grant, dfc_qmi_burst_check,
//! dfc_qmap_set_end_marker and qmi_rmnet_watchdog_fn.
use crate::{Config, Control};
use hw::Instant;
use qmap::dfc::Grant;
use raw_ip::Version;
/// One uplink bearer.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Key {
    /// Logical MAP interface.
    pub mux: u8,
    /// Bearer number within that interface.
    pub bearer: u8,
}

/// Host-selected IP flow.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Binding {
    /// MAP interface.
    pub mux: u8,
    /// IP version.
    pub version: Version,
    /// QoS flow identifier.
    pub mark: u32,
}

/// Current modem and host accounting.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Credit {
    /// Bytes left before blocking data.
    pub remaining: u32,
    /// Remaining bytes at which to ask for a new grant.
    pub threshold: u32,
    /// Uplink bytes awaiting receive-byte accounting.
    pub in_flight: u32,
    /// Sequence associated with this grant.
    pub sequence: u16,
    /// Link permits transmission.
    pub link: bool,
    /// Waiting for a radio access technology transition.
    pub switching: bool,
    /// An ACK-only packet can bypass an exhausted grant.
    pub bidirectional: bool,
}

impl Credit {
    pub(crate) const fn initial(config: Config) -> Self {
        Self {
            remaining: config.initial,
            threshold: config.initial / config.threshold,
            in_flight: 0,
            sequence: 0,
            link: true,
            switching: false,
            bidirectional: false,
        }
    }
    /// A positive grant admits one whole packet even if its last byte
    /// exhausts the remaining credit. ACK bypass still needs an active link.
    pub const fn allows(self, ack: bool) -> bool {
        self.link && !self.switching && (self.remaining > 0 || ack && self.bidirectional)
    }
}
/// One timer event returned by [`crate::Controller::tick`].
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Watch {
    /// MAP configuration timed out and can be retried.
    Configuration,
    /// Outstanding grant query expired.
    Query(Key),
    /// Low-credit watchdog restored normal grant handling.
    Recovered(Key),
}

#[derive(Clone, Copy, Debug, Default, PartialEq, Eq)]
pub(crate) enum Task {
    #[default]
    Idle,
    Ready,
    Sent(u32, Instant),
}
impl Task {
    pub(crate) fn expire(&mut self, now: Instant, config: Config) -> bool {
        if let Self::Sent(_, start) = *self
            && now.since(start) >= config.timeouts.control
        {
            *self = Self::Idle;
            return true;
        }
        false
    }
    pub(crate) const fn matches(self, id: u32) -> bool {
        matches!(self,Self::Sent(tx,_)if tx==id)
    }
}
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub(crate) struct End {
    pub(crate) id: u32,
    pub(crate) sequence: u16,
}
/// Slots are mutated only by the controller. The pending thresholds
/// and confirmations remain separate so one packet can trigger both.
#[derive(Clone, Copy, Debug)]
pub(crate) struct Active {
    pub(crate) key: Key,
    pub(crate) credit: Credit,
    pub(crate) staged: u32,
    pub(crate) query: Task,
    pub(crate) last_indication: Option<(u32, qmap::dfc::Indication)>,
    pub(crate) low: Option<u16>,
    pub(crate) disable: Option<u16>,
    pub(crate) marker: Option<End>,
    waiting: Option<End>,
    ack: bool,
    pub(crate) watchdog: Option<Instant>,
}
impl Active {
    pub(crate) const fn new(key: Key, config: Config) -> Self {
        Self {
            key,
            credit: Credit::initial(config),
            staged: 0,
            query: Task::Idle,
            last_indication: None,
            low: None,
            disable: None,
            marker: None,
            waiting: None,
            ack: false,
            watchdog: None,
        }
    }
    pub(crate) fn pending(&self) -> bool {
        self.query == Task::Ready
            || self.low.is_some()
            || self.disable.is_some()
            || self.marker.is_some()
    }
    pub(crate) fn outstanding(&self) -> bool {
        self.pending() || self.query != Task::Idle || self.waiting.is_some()
    }
    pub(crate) fn admission(&self, ack: bool) -> bool {
        let mut c = self.credit;
        c.remaining = c.remaining.saturating_sub(self.staged);
        c.allows(ack)
    }
    fn release(&mut self) {
        if let Some(end) = self.waiting.take() {
            self.marker = Some(end);
        }
    }
    fn close(&mut self) {
        self.release();
        if self.ack {
            self.disable = Some(self.credit.sequence);
            self.ack = false;
        }
    }
    pub(crate) fn commit(&mut self, mode: Control) {
        let bytes = core::mem::take(&mut self.staged);
        if bytes == 0 {
            return;
        }
        self.credit.in_flight = self.credit.in_flight.saturating_add(bytes);
        let start = self.credit.remaining;
        self.credit.remaining = start.saturating_sub(bytes);
        if start > self.credit.threshold && self.credit.remaining <= self.credit.threshold {
            match mode {
                Control::Map(_) if self.query == Task::Idle => self.query = Task::Ready,
                Control::Qmi => self.low = Some(self.credit.sequence),
                _ => {}
            }
        }
        if start != 0 && self.credit.remaining == 0 {
            self.close();
        }
    }
    pub(crate) fn mark(&mut self, end: End) -> bool {
        if self.credit.sequence != end.sequence || self.credit.remaining == 0 {
            return false;
        }
        if let Some(prev) = self.waiting.replace(end)
            && prev != end
        {
            self.marker = Some(prev);
        }
        true
    }
    pub(crate) fn link(&mut self, up: bool, cfg: Config) {
        if self.credit.link == up {
            return;
        }
        self.credit.link = up;
        if !up {
            self.close();
            self.query = Task::Idle;
            self.credit.remaining = 0;
            self.credit.bidirectional = false;
            self.credit.in_flight = 0;
            self.watchdog = None;
        } else if self.credit.remaining == 0 && !self.credit.switching {
            self.credit.remaining = cfg.resume;
            self.credit.threshold = cfg.resume / cfg.threshold;
            self.credit.sequence = 0;
            self.ack = false;
        }
    }
    pub(crate) fn grant(&mut self, cfg: Config, update: Update, now: Instant) {
        let Update {
            grant,
            sequence,
            switching,
            ack,
            query,
        } = update;
        if switching {
            self.credit.switching = grant.bytes == 0;
        } else if self.credit.switching {
            return;
        }
        if !self.credit.link && grant.bytes != 0 {
            return;
        }
        self.release();
        self.query = Task::Idle;
        let map_query = query && matches!(cfg.control, Control::Map(_));
        let mut n = grant.bytes;
        if map_query {
            if let Some(received) = grant.received {
                self.credit.in_flight = self.credit.in_flight.saturating_sub(received);
                n = n.saturating_sub(self.credit.in_flight);
            }
        } else {
            self.credit.in_flight = 0;
        }
        let low = map_query && n < grant.bytes / cfg.threshold;
        self.watchdog = low.then_some(now);
        self.credit.remaining = n;
        self.credit.threshold = if low { n } else { n / cfg.threshold };
        self.credit.sequence = sequence;
        self.credit.bidirectional = grant.bidirectional;
        self.ack = ack;
        if n == 0 {
            self.close();
        }
    }
    pub(crate) fn recover(&mut self, cfg: Config, now: Instant) -> bool {
        if self
            .watchdog
            .is_none_or(|start| now.since(start) < cfg.timeouts.watchdog)
        {
            return false;
        }
        self.watchdog = None;
        self.credit.in_flight = 0;
        if self.credit.remaining == 0 && self.credit.link && !self.credit.switching {
            self.credit.remaining = cfg.initial;
        }
        self.credit.threshold = self.credit.remaining / cfg.threshold;
        true
    }
    pub(crate) fn sleep(&mut self, cfg: Config) {
        self.credit.in_flight = 0;
        self.credit.remaining = cfg.resume;
        self.credit.threshold = cfg.resume / cfg.threshold;
        self.ack = false;
        self.watchdog = None;
        self.credit.sequence = 0;
    }
}
#[derive(Clone, Copy)]
pub(crate) struct Update {
    pub(crate) grant: Grant,
    pub(crate) sequence: u16,
    pub(crate) switching: bool,
    pub(crate) ack: bool,
    pub(crate) query: bool,
}
