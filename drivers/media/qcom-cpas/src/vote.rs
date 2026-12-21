//! Clock and interconnect requests. Linux `cam_cpas_axi_consolidate_path_votes`,
//! `cam_cpas_util_apply_client_axi_vote` and `cam_cpas_util_set_axi_clk_rate`.
//! Paths, port wiring and client IDs are supplied by the resource owner.
//! All bandwidth values are in bytes per second.
use crate::{Invalid, Result};

/// Per-node traffic.
#[derive(Default, Debug, Clone, Copy, PartialEq, Eq)]
pub struct Bandwidth {
    /// Camera NoC traffic or external CAMNOC peak vote.
    pub camera: u64,
    /// Memory NoC average rate (AB).
    pub average: u64,
    /// Memory NoC peak rate (IB).
    pub peak: u64,
}
impl Bandwidth {
    /// Disabled path.
    pub const ZERO: Self = Self {
        camera: 0,
        average: 0,
        peak: 0,
    };

    /// Supply an omitted camera or average rate from its counterpart.
    #[must_use]
    #[inline]
    pub const fn normalized(self) -> Self {
        Self {
            camera: if self.camera == 0 {
                self.average
            } else {
                self.camera
            },
            average: if self.average == 0 {
                self.camera
            } else {
                self.average
            },
            peak: self.peak,
        }
    }

    /// Combine one child contribution, leaving both operands untouched on overflow.
    /// Interleaving halves each camera contribution before summing.
    #[inline]
    pub fn plus(self, child: Self, merge: Merge) -> Result<Self> {
        let camera = match merge {
            Merge::Sum => child.camera,
            Merge::Interleave => child.camera / 2,
        };
        Ok(Self {
            camera: self.camera.checked_add(camera).ok_or(Invalid::Overflow)?,
            average: self
                .average
                .checked_add(child.average)
                .ok_or(Invalid::Overflow)?,
            peak: self.peak.checked_add(child.peak).ok_or(Invalid::Overflow)?,
        })
    }
}

/// One path update. Repeated entries for one leaf are summed before normalization.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct Path {
    /// Index of the leaf in the topology.
    pub node: u8,
    /// Traffic for this constituent stream.
    pub rate: Bandwidth,
}

/// Memory rates always sum. The merge rule applies to camera traffic.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum Merge {
    /// Add every child rate.
    Sum,
    /// Add half of each child rate.
    Interleave,
}

/// One node. Supply the complete topology in child-before-parent order.
/// A port is a root and every internal node has at least one child.
/// Set a nonzero factor on nodes participating in direct clock calculation.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum Node {
    /// One logical path for one client.
    Leaf {
        /// Client identifier in 0..64.
        client: u8,
        /// Next level.
        parent: u8,
        /// Bus width factor, or zero to exclude this node.
        factor: u8,
    },
    /// A shared intermediate path.
    Branch {
        /// Next level.
        parent: u8,
        /// How camera bandwidth combines.
        merge: Merge,
        /// Bus width factor.
        factor: u8,
    },
    /// An external interconnect port.
    Port {
        /// How camera bandwidth combines.
        merge: Merge,
        /// Bus width factor.
        factor: u8,
        /// Include a memory peak vote.
        peak: bool,
    },
}
impl Node {
    const fn parent(self) -> Option<u8> {
        match self {
            Self::Leaf { parent, .. } | Self::Branch { parent, .. } => Some(parent),
            Self::Port { .. } => None,
        }
    }
    const fn factor(self) -> u8 {
        match self {
            Self::Leaf { factor, .. } | Self::Branch { factor, .. } | Self::Port { factor, .. } => {
                factor
            }
        }
    }
    const fn merge(self) -> Merge {
        match self {
            Self::Branch { merge, .. } | Self::Port { merge, .. } => merge,
            Self::Leaf { .. } => Merge::Sum,
        }
    }
}

fn floor(bw: u64, min: u64) -> u64 {
    if bw == 0 { 0 } else { bw.max(min) }
}

/// Direct CAMNOC clock control.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct Clock {
    /// Effective bytes transferred in a cycle. Must be nonzero.
    pub width: u32,
    /// Additional throughput percentage.
    pub margin: u16,
    /// Minimum active throughput in bytes per second.
    pub minimum: u64,
}
impl Clock {
    /// Apply headroom and the nonzero minimum. The final division
    /// rounds up to avoid underclocking at fractional hertz.
    #[inline]
    pub fn rate(self, required: u64, fallback: u64) -> Result<u64> {
        if self.width == 0 {
            return Err(Invalid::Width.into());
        }
        let extra = u128::from(required) * u128::from(self.margin) / 100;
        let bw = u64::try_from(u128::from(required) + extra).map_err(|_| Invalid::Overflow)?;
        let bw = if bw == 0 { fallback } else { bw };
        Ok(floor(bw, self.minimum).div_ceil(u64::from(self.width)))
    }
}

/// Interconnect minimum votes and optional direct clock control.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct Policy {
    /// When present, compute a clock in place of a CAMNOC peak vote.
    pub clock: Option<Clock>,
    /// Minimum nonzero external CAMNOC IB vote.
    pub camera: u64,
    /// Minimum nonzero external MNOC AB vote.
    pub average: u64,
    /// Minimum nonzero external MNOC IB vote.
    pub peak: u64,
    /// Active stream with no requested traffic.
    pub fallback: u64,
}
impl Policy {
    /// Linux `CAM_CPAS_AXI_MIN_*` and `CAM_CPAS_DEFAULT_AXI_BW`.
    pub const LINUX: Self = Self {
        clock: None,
        camera: 3_000_000_000,
        average: 2_097_152,
        peak: 2_097_152,
        fallback: 1024,
    };
    fn port(self, v: Bandwidth, peak: bool, fallback: u64) -> Bandwidth {
        Bandwidth {
            camera: if self.clock.is_some() {
                0
            } else {
                floor(if v.camera == 0 { fallback } else { v.camera }, self.camera)
            },
            average: floor(
                if v.average == 0 { fallback } else { v.average },
                self.average,
            ),
            peak: if peak { floor(v.peak, self.peak) } else { 0 },
        }
    }
}

/// Aggregated external requests and the leaf rates that generated them.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct Plan<const N: usize> {
    rates: [Bandwidth; N],
    roots: u64,
    levels: [u8; 64],
    clients: u64,
    hz: Option<u64>,
}
impl<const N: usize> Plan<N> {
    /// Active client bitmap.
    #[must_use]
    pub const fn clients(&self) -> u64 {
        self.clients
    }
    /// Highest AHB performance level requested by an active client.
    #[must_use]
    pub fn level(&self) -> u8 {
        self.levels.iter().copied().max().unwrap_or(0)
    }
    /// Direct CAMNOC clock request in hertz, if configured.
    #[must_use]
    pub const fn clock(&self) -> Option<u64> {
        self.hz
    }
    /// External bandwidth by root node index. Includes idle ports so the
    /// caller can remove stale requests.
    #[inline]
    pub fn ports(&self) -> impl Iterator<Item = (usize, Bandwidth)> + '_ {
        self.rates
            .iter()
            .copied()
            .enumerate()
            .filter(|(i, _)| self.roots & (1 << i) != 0)
    }
}

/// Proposed change. Apply the external resources for [`Self::after`]
/// and commit only on success. On a partial failure restore [`Self::before`].
/// Dropping an uncommitted proposal leaves the software state unchanged.
#[must_use = "apply external votes before committing a change"]
pub struct Change<'a, const N: usize> {
    live: &'a mut Plan<N>,
    next: Plan<N>,
}
impl<const N: usize> Change<'_, N> {
    /// Currently applied plan.
    #[must_use]
    pub const fn before(&self) -> &Plan<N> {
        self.live
    }
    /// Next set of requests.
    #[must_use]
    pub const fn after(&self) -> &Plan<N> {
        &self.next
    }
    /// Publish a successful transition.
    #[inline]
    pub fn commit(self) {
        *self.live = self.next;
    }
}

/// One externally serialized vote owner for up to 64 nodes and 64 clients.
pub struct Votes<const N: usize> {
    nodes: [Node; N],
    policy: Policy,
    registered: u64,
    plan: Plan<N>,
}

impl<const N: usize> Votes<N> {
    /// Validate every edge and build an idle plan.
    pub fn new(nodes: [Node; N], policy: Policy) -> Result<Self> {
        if N == 0 || N > 64 {
            return Err(Invalid::Tree.into());
        }
        if policy.clock.is_some_and(|c| c.width == 0) {
            return Err(Invalid::Width.into());
        }
        let (mut roots, mut children, mut registered) = (0u64, 0u64, 0u64);
        for (i, n) in nodes.iter().copied().enumerate() {
            let mask = 1u64 << i;
            if let Node::Leaf { client, .. } = n {
                if client >= 64 {
                    return Err(Invalid::Client(client).into());
                }
                if children & mask != 0 {
                    return Err(Invalid::Tree.into());
                }
                registered |= 1u64 << client;
            } else if children & mask == 0 {
                return Err(Invalid::Tree.into());
            }
            if let Some(p) = n.parent() {
                if usize::from(p) <= i || usize::from(p) >= N {
                    return Err(Invalid::Tree.into());
                }
                children |= 1u64 << p;
            } else {
                roots |= mask;
            }
        }
        let plan = Plan {
            rates: [Bandwidth::ZERO; N],
            roots,
            levels: [0; 64],
            clients: 0,
            hz: policy.clock.map(|_| 0),
        };
        Ok(Self {
            nodes,
            policy,
            registered,
            plan,
        })
    }
    /// Last committed plan.
    #[must_use]
    pub const fn plan(&self) -> &Plan<N> {
        &self.plan
    }

    pub(crate) fn install(&mut self, plan: Plan<N>) {
        self.plan = plan;
    }
    fn aggregate(&self, p: &mut Plan<N>) -> Result<()> {
        let fallback = if p.clients == 0 {
            0
        } else {
            self.policy.fallback
        };
        let mut required = 0;
        for (i, n) in self.nodes.iter().copied().enumerate() {
            let mut v = p.rates[i];
            if matches!(n, Node::Leaf { .. }) {
                v = v.normalized();
            }
            if self.policy.clock.is_some() {
                let scaled = v
                    .camera
                    .checked_mul(u64::from(n.factor()))
                    .ok_or(Invalid::Overflow)?;
                required = required.max(scaled);
            }
            if let Some(parent) = n.parent() {
                let j = usize::from(parent);
                p.rates[j] = p.rates[j].plus(v, self.nodes[j].merge())?;
            } else if let Node::Port { peak, .. } = n {
                p.rates[i] = self.policy.port(v, peak, fallback);
            }
        }
        if let Some(c) = self.policy.clock {
            p.hz = Some(c.rate(required, fallback)?);
        }
        Ok(())
    }

    /// Replace one client's complete traffic request and AHB corner.
    /// Use `None` with an empty path list to release an active client.
    /// A live client can request zero bandwidth for a clock-only interval.
    #[inline]
    pub fn change(
        &mut self,
        client: u8,
        corner: Option<u8>,
        paths: &[Path],
    ) -> Result<Change<'_, N>> {
        if client >= 64 || self.registered & (1u64 << client) == 0 {
            return Err(Invalid::Client(client).into());
        }
        let mut next = self.plan;
        let mask = 1u64 << client;
        if let Some(level) = corner {
            next.clients |= mask;
            next.levels[usize::from(client)] = level;
        } else {
            if !paths.is_empty() || next.clients & mask == 0 {
                return Err(Invalid::Inactive.into());
            }
            next.clients &= !mask;
            next.levels[usize::from(client)] = 0;
        }
        for (n, v) in self.nodes.iter().zip(&mut next.rates) {
            if !matches!(n,Node::Leaf{client:id,..} if *id!=client) {
                *v = Bandwidth::ZERO;
            }
        }
        for path in paths {
            let i = usize::from(path.node);
            if !matches!(self.nodes.get(i),Some(Node::Leaf{client:id,..}) if *id==client) {
                return Err(Invalid::Path(path.node).into());
            }
            next.rates[i] = next.rates[i].plus(path.rate, Merge::Sum)?;
        }
        self.aggregate(&mut next)?;
        Ok(Change {
            live: &mut self.plan,
            next,
        })
    }
}

/// Delay bandwidth reduction by retaining the complete request with the
/// largest summed camera rate. Linux `cam_tfe_top_delay_bw_reduction` uses
/// four input updates per frame and three frames of history.
pub struct History<const P: usize, const W: usize = 12> {
    samples: [[Bandwidth; P]; W],
    totals: [u64; W],
    next: usize,
}
impl<const P: usize, const W: usize> History<P, W> {
    /// P paths, W updates including the current one.
    pub fn new() -> Result<Self> {
        if W == 0 || P == 0 {
            return Err(Invalid::Width.into());
        }
        Ok(Self {
            samples: [[Bandwidth::ZERO; P]; W],
            totals: [0; W],
            next: 0,
        })
    }
    /// Record a path vector and select one intact sample. Pass `immediate`
    /// during start or stop to discard the previous window.
    #[inline]
    pub fn push(&mut self, rates: [Bandwidth; P], immediate: bool) -> Result<&[Bandwidth; P]> {
        let total = rates.iter().try_fold(0u64, |sum, b| {
            sum.checked_add(b.normalized().camera)
                .ok_or(Invalid::Overflow)
        })?;
        if immediate {
            self.samples.fill([Bandwidth::ZERO; P]);
            self.totals.fill(0);
            self.next = 0;
        }
        let mut best = self.next;
        self.samples[best] = rates;
        self.totals[best] = total;
        self.next = (self.next + 1) % W;
        for i in 0..W {
            if self.totals[i] > self.totals[best] {
                best = i;
            }
        }
        Ok(&self.samples[best])
    }
}
