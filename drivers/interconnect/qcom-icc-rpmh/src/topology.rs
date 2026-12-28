//! Fabric description and routing.
use crate::{
    Invalid, Result,
    canoe::{BCMS, NODES},
    id::ALL,
};

/// Provider a node belongs to. Those with a register window have QoS
/// settings.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
#[repr(u8)]
pub enum Noc {
    /// `aggre_noc`.
    Aggregate,
    /// `clk_virt`, no registers.
    ClkVirt,
    /// `cnoc_cfg`.
    Config,
    /// `cnoc_main`.
    Cnoc,
    /// `gem_noc`.
    Gem,
    /// `lpass_ag_noc`.
    LpassAg,
    /// `lpass_lpiaon_noc`.
    LpassAon,
    /// `lpass_lpicx_noc`.
    LpassCx,
    /// `mc_virt`, no registers.
    McVirt,
    /// `mmss_noc`.
    Multimedia,
    /// `nsp_noc`.
    Nsp,
    /// `pcie_anoc`.
    Pcie,
    /// `system_noc`.
    System,
}

/// Arbitration of one node. linux: struct qcom_icc_qosbox.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Qos {
    /// Generator offsets in the window of the provider, one per port.
    pub ports: &'static [usize],
    /// Three-bit priority.
    pub priority: u8,
    /// Forward urgent messages.
    pub urgent: bool,
    /// Do not take the priority from the request.
    pub fixed: bool,
}
pub(crate) const fn port(ports: &'static [usize], priority: u8, urgent: bool, fixed: bool) -> Qos {
    Qos {
        ports,
        priority,
        urgent,
        fixed,
    }
}

/// One port of the fabric. linux: struct qcom_icc_node.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Node {
    /// Provider.
    pub noc: Noc,
    /// Bytes per clock of one channel.
    pub width: u8,
    /// Channels.
    pub channels: u8,
    /// Indices of the nodes this one leads to.
    pub links: &'static [u8],
    /// Arbitration settings.
    pub qos: Option<Qos>,
    /// Hold full bandwidth until all clients have voted.
    pub boot: bool,
}
impl Node {
    pub(crate) const fn new(noc: Noc, width: u8, channels: u8, links: &'static [u8]) -> Self {
        Self {
            noc,
            width,
            channels,
            links,
            qos: None,
            boot: false,
        }
    }
    pub(crate) const fn qos(mut self, q: Qos) -> Self {
        self.qos = Some(q);
        self
    }
    pub(crate) const fn boot(mut self) -> Self {
        self.boot = true;
        self
    }
}

/// How a bus clock manager reads its vote.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Kind {
    /// Average and peak bandwidth times this scale. linux: vote_scale.
    Rate(u16),
    /// One bit per feature.
    Gate {
        /// Set while there is any traffic. linux: enable_mask.
        enable: u16,
        /// Set while a client asks for performance. linux: perf_mode_mask.
        performance: u16,
    },
}

/// One bus clock manager. linux: struct qcom_icc_bcm.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Bcm {
    /// Resource name in the command database.
    pub name: &'static str,
    /// Vote format.
    pub kind: Kind,
    /// Indices of the nodes behind it.
    pub members: &'static [u8],
    /// Keep a minimal vote while the processors run.
    pub keepalive: bool,
    /// Number at the hardware arbiter.
    pub node: u8,
    /// Providers whose QoS registers need this manager running.
    pub proxy: &'static [Noc],
}
const fn bcm(name: &'static str, kind: Kind, members: &'static [u8]) -> Bcm {
    Bcm {
        name,
        kind,
        members,
        keepalive: false,
        node: 0,
        proxy: &[],
    }
}
pub(crate) const fn rate(name: &'static str, scale: u16, members: &'static [u8]) -> Bcm {
    bcm(name, Kind::Rate(scale), members)
}
pub(crate) const fn gate(
    name: &'static str,
    enable: u16,
    performance: u16,
    members: &'static [u8],
) -> Bcm {
    bcm(
        name,
        Kind::Gate {
            enable,
            performance,
        },
        members,
    )
}
impl Bcm {
    pub(crate) const fn keepalive(mut self) -> Self {
        self.keepalive = true;
        self
    }
    pub(crate) const fn node(mut self, node: u8) -> Self {
        self.node = node;
        self
    }
    pub(crate) const fn proxy(mut self, nocs: &'static [Noc]) -> Self {
        self.proxy = nocs;
        self
    }
    /// Member `i` asks for full bandwidth until all clients have voted.
    /// linux: qcom_icc_bcm_init makes the first member of a keepalive
    /// manager do so.
    #[inline]
    pub(crate) fn boots(&self, i: usize) -> bool {
        self.keepalive && i == 0 || NODES[usize::from(self.members[i])].boot
    }
}

/// Position of a node number. Tables are checked while compiling.
pub(crate) const fn at(id: u16) -> u8 {
    match find(id) {
        Some(i) => i,
        None => panic!("unknown node"),
    }
}
const fn find(id: u16) -> Option<u8> {
    let (mut lo, mut hi) = (0, ALL.len());
    while lo < hi {
        let mid = usize::midpoint(lo, hi);
        if ALL[mid] == id {
            return Some(mid as u8);
        }
        if ALL[mid] < id {
            lo = mid + 1;
        } else {
            hi = mid;
        }
    }
    None
}
/// Node behind a number.
#[must_use]
pub fn node(id: u16) -> Option<&'static Node> {
    find(id).map(|i| &NODES[usize::from(i)])
}

/// Set of nodes.
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq)]
pub struct Route([u64; 4]);
impl Route {
    /// No nodes.
    pub const EMPTY: Self = Self([0; 4]);
    /// Shortest way between two nodes, both included. Of several the one
    /// Linux finds. linux: path_find.
    pub fn find(from: u16, to: u16) -> Result<Self> {
        let a = find(from).ok_or(Invalid::Node(from))?;
        let b = find(to).ok_or(Invalid::Node(to))?;
        let mut parent = [u8::MAX; NODES.len()];
        let mut queue = [0; NODES.len()];
        (parent[usize::from(a)], queue[0]) = (a, a);
        let (mut head, mut tail) = (0, 1);
        while head < tail && queue[head] != b {
            let i = queue[head];
            head += 1;
            for &j in NODES[usize::from(i)].links {
                if parent[usize::from(j)] == u8::MAX {
                    parent[usize::from(j)] = i;
                    queue[tail] = j;
                    tail += 1;
                }
            }
        }
        if head == tail {
            return Err(Invalid::Route.into());
        }
        let mut route = Self::EMPTY;
        let mut i = b;
        while i != a {
            route.add(i);
            i = parent[usize::from(i)];
        }
        route.add(a);
        Ok(route)
    }
    pub(crate) const fn add(&mut self, i: u8) {
        self.0[(i >> 6) as usize] |= 1 << (i & 63);
    }
    /// Whether node index `i` is on the way.
    #[inline]
    #[must_use]
    pub const fn has(&self, i: u8) -> bool {
        self.0[(i >> 6) as usize] >> (i & 63) & 1 != 0
    }
    /// Node numbers on the way, ascending.
    pub fn nodes(&self) -> impl Iterator<Item = u16> + '_ {
        (0..NODES.len())
            .filter(|i| self.has(*i as u8))
            .map(|i| ALL[i])
    }
    /// The managers behind this route, as positions in [`BCMS`].
    pub fn managers(&self) -> impl Iterator<Item = usize> + '_ {
        (0..BCMS.len()).filter(|b| BCMS[*b].members.iter().any(|m| self.has(*m)))
    }
}
