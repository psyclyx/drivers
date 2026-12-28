//! From client bandwidth to votes. linux: bcm-voter.c, icc-rpmh.c.
use crate::{
    canoe::NODES,
    topology::{Bcm, Kind, Route},
};
use cmd_db::aux;
use interconnect::Bandwidth;
use rpmh::{
    Command, PAYLOAD,
    bcm::{COMMIT, Vote},
};

/// Most managers one voter has.
pub const MANAGERS: usize = 21;
/// Most power states one voter has.
pub const STATES: usize = 5;

/// Power states a request holds in. linux: QCOM_ICC_TAG_ALWAYS and others.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Scope(u8);
impl Scope {
    /// Every power state.
    pub const ALWAYS: Self = Self((1 << STATES) - 1);
    /// Not in processor sleep. linux: QCOM_ICC_TAG_ACTIVE_ONLY.
    pub const ACTIVE: Self = Self(0b011);
    /// Processor sleep only.
    pub const SLEEP: Self = Self(0b100);
    const PERFORMANCE: u8 = 1 << 7;
    /// One power state of a hardware client. A state it does not have
    /// yields `None`.
    #[must_use]
    pub const fn state(n: u8) -> Option<Self> {
        if n < STATES as u8 {
            Some(Self(1 << n))
        } else {
            None
        }
    }
    /// Also ask for performance while there is traffic.
    /// linux: QCOM_ICC_TAG_PERF_MODE.
    #[must_use]
    pub const fn performance(self) -> Self {
        Self(self.0 | Self::PERFORMANCE)
    }
    #[inline]
    const fn has(self, state: usize) -> bool {
        self.0 >> state & 1 != 0
    }
    const fn performs(self) -> bool {
        self.0 & Self::PERFORMANCE != 0
    }
}

/// One client request, in kB/s.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Request {
    /// Nodes it crosses.
    pub route: Route,
    /// States it holds in.
    pub scope: Scope,
    /// Sustained bandwidth.
    pub average: u32,
    /// Peak bandwidth.
    pub peak: u32,
}
impl Request {
    /// A slot nobody uses.
    pub const EMPTY: Self = Self {
        route: Route::EMPTY,
        scope: Scope::ALWAYS,
        average: 0,
        peak: 0,
    };
    /// The same path with another bandwidth, rounded up to kB/s. `None` if
    /// it does not fit.
    #[must_use]
    pub fn with(self, bw: Bandwidth) -> Option<Self> {
        Some(Self {
            average: u32::try_from(bw.average.div_ceil(1000)).ok()?,
            peak: u32::try_from(bw.peak.div_ceil(1000)).ok()?,
            ..self
        })
    }
}

/// Full bandwidth of a boot vote. linux: INT_MAX.
const FULL: u64 = i32::MAX as u64;

/// A small amount never becomes none. linux: bcm_div.
#[inline]
#[must_use]
pub const fn scale(v: u64, by: u64) -> u64 {
    if v != 0 && v < by { 1 } else { v / by }
}

/// What decides a vote besides the requests.
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq)]
pub struct Hold {
    /// Not all clients have voted yet.
    pub boot: bool,
    /// Someone needs this manager running for register access.
    pub proxy: bool,
}

/// Vote of one manager in one power state. `awake` tells whether a
/// keepalive applies in it. linux: bcm_aggregate, bcm_aggregate_mask.
#[inline]
pub fn vote<'a>(
    b: &Bcm,
    f: aux::Bcm,
    state: usize,
    awake: bool,
    hold: Hold,
    requests: &(impl Iterator<Item = &'a Request> + Clone),
) -> Vote {
    let (mut average, mut peak) = (0, 0);
    let (mut traffic, mut perform) = (false, false);
    for (i, &m) in b.members.iter().enumerate() {
        let (mut sum, mut top) = (0u64, 0u64);
        for r in requests.clone() {
            if !r.scope.has(state) || !r.route.has(m) {
                continue;
            }
            sum = sum.saturating_add(u64::from(r.average));
            top = top.max(u64::from(r.peak));
            perform |= r.scope.performs() && r.average | r.peak != 0;
        }
        if hold.boot && b.boots(i) {
            (sum, top) = (sum.max(FULL), top.max(FULL));
        }
        traffic |= sum | top != 0;
        let node = &NODES[usize::from(m)];
        let (width, channels) = (u64::from(node.width), u64::from(node.channels));
        // Saturate far above what the vote can express.
        let bus = u64::from(f.width);
        let sum = sum.min(u64::from(u32::MAX));
        average = scale(sum * bus, width * channels).max(average);
        peak = scale(top * bus, width).max(peak);
    }
    let alive = awake && (b.keepalive || hold.proxy);
    match b.kind {
        Kind::Rate(by) => {
            let units = |v: u64| scale(v * u64::from(by), u64::from(f.unit));
            let v = Vote {
                x: units(average),
                y: units(peak),
            };
            if alive && v == Vote::default() {
                Vote { x: 1, y: 1 }
            } else {
                v
            }
        }
        Kind::Gate {
            enable,
            performance,
        } => {
            let mut y = 0;
            if traffic || alive {
                y |= u64::from(enable);
            }
            if perform {
                y |= u64::from(performance);
            }
            Vote { x: 0, y }
        }
    }
}

/// Commands of one power state, cut into requests that never split a clock
/// domain. linux: tcs_list_gen.
#[derive(Clone, Copy, Debug)]
pub struct Batch {
    commands: [Command; MANAGERS],
    sizes: [u8; MANAGERS],
    total: usize,
    runs: usize,
}
impl Batch {
    /// Collect at most [`MANAGERS`] votes as `(domain, address, vote)`,
    /// sorted by domain, with at most [`PAYLOAD`] in one domain. The last
    /// vote of a domain commits it; `wait` holds the next domain back
    /// until that has happened.
    pub fn new(votes: impl Iterator<Item = (u8, u32, u32)>, wait: bool) -> Self {
        let mut b = Self {
            commands: [Command::default(); MANAGERS],
            sizes: [0; MANAGERS],
            total: 0,
            runs: 0,
        };
        let (mut domain, mut len) = (0, 0);
        for (vcd, addr, data) in votes.take(MANAGERS) {
            if len != 0 && vcd != domain {
                b.close(len, wait);
                len = 0;
            }
            domain = vcd;
            b.commands[b.total] = Command::new(addr, data);
            b.total += 1;
            len += 1;
        }
        if len != 0 {
            b.close(len, wait);
            b.runs += 1;
        }
        b
    }
    fn close(&mut self, len: u8, wait: bool) {
        let last = &mut self.commands[self.total - 1];
        last.data |= COMMIT;
        last.wait = wait;
        if usize::from(self.sizes[self.runs] + len) > PAYLOAD {
            self.runs += 1;
        }
        self.sizes[self.runs] += len;
    }
    /// All commands in order.
    #[must_use]
    pub fn commands(&self) -> &[Command] {
        &self.commands[..self.total]
    }
    /// Lengths of the requests.
    #[must_use]
    pub fn sizes(&self) -> &[u8] {
        &self.sizes[..self.runs]
    }
}
