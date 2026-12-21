//! Discover the CI-700 configuration, crosspoints, monitors and endpoints.
//! linux: arm_cmn_discover(), arm_cmn_init_dtcs(). No PMU writes here.
use crate::{
    Config, Fault, Invalid, Kind, NodeInfo, Result, Selector, Unsupported,
    regs::{
        CFGM_INFO_GLOBAL, CFGM_INFO_GLOBAL_1, CFGM_PERIPH_ID_01, CFGM_PERIPH_ID_23, CHILD_INFO,
        CHILD_NODE_ADDR, CHILD_NODE_EXTERNAL, CHILD_PTR, DOMAINS, DT_DTC_CTL, DT_PMCR, DTM_OFFSET,
        DTM_UNIT_INFO, MXP_CONNECT_INFO, MXP_CONNECT_INFO_P2, NODE_INFO, PART_CI700, PMU_EN, info,
        read,
    },
    wire,
};
use arm_ci::SIZE;
use hw::Mmio;
/// Capabilities and population of the discovered mesh.
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq)]
pub struct Detected {
    /// Peripheral revision from PID2.
    pub revision: u8,
    /// Separate debug and trace monitors by port pair.
    pub multi: bool,
    /// Virtual channel counts for REQ, RSP, SNP and DAT.
    pub channels: [u8; 4],
    /// Union of the attached port masks.
    pub ports: u8,
    /// Crosspoint count.
    pub crosspoints: u16,
    /// Number of trace controllers.
    pub domains: u8,
    /// Number of local debug and trace monitors.
    pub monitors: u16,
}

impl Detected {
    pub(crate) const EMPTY: Self = Self {
        revision: 0,
        multi: false,
        channels: [0; 4],
        ports: 0,
        crosspoints: 0,
        domains: 0,
        monitors: 0,
    };
    /// linux: arm_cmn_event_attr_is_visible(), before node selection.
    #[must_use]
    pub const fn visible(self, s: Selector) -> bool {
        if !s.valid() {
            return false;
        }
        if !matches!(s.kind, Kind::Xp) {
            return true;
        }
        let interface = (s.event >> 2) & 7;
        if interface >= 4 && self.ports & (1 << (interface - 4)) == 0 {
            return false;
        }
        match s.event >> 5 {
            5 => self.channels[1] >= 2,
            6 => self.channels[3] >= 2,
            7 => self.channels[0] >= 2,
            _ => true,
        }
    }
}
/// Internal node, linked to the XP which reported it.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Node {
    /// Original hardware identity.
    pub info: NodeInfo,
    /// Frame offset relative to the mapped aperture.
    pub base: u32,
    /// Trace controller index.
    pub domain: u8,
    /// Parent crosspoint connected port mask.
    pub ports: u8,
    /// Attached device interface, ignored on crosspoints.
    pub port: u8,
    /// Device number on that port.
    pub device: u8,
    /// Index of the associated local monitor. First monitor for an XP.
    pub monitor: u16,
}
impl Node {
    const EMPTY: Self = Self {
        info: NodeInfo::parse(0),
        base: 0,
        domain: 0,
        ports: 0,
        port: 0,
        device: 0,
        monitor: 0,
    };
    /// Offset to the effective selector bank. RN-D shares RN-I events.
    /// The paired HN-P and CCLA functions use a second bank.
    pub const fn bank(self, kind: Kind) -> Option<u32> {
        match self.info.kind {
            Kind::Hnp => match kind {
                Kind::Hni => Some(0),
                Kind::Hnp => Some(8),
                _ => None,
            },
            Kind::CclaRni => match kind {
                Kind::Rni => Some(0),
                Kind::Ccla => Some(8),
                _ => None,
            },
            Kind::Rnd => {
                if matches!(kind, Kind::Rni) {
                    Some(0)
                } else {
                    None
                }
            }
            Kind::Rnf
            | Kind::MpamSecure
            | Kind::MpamNonSecure
            | Kind::Cxla
            | Kind::Trace
            | Kind::Other(_)
            | Kind::Config => None,
            other => {
                if other.code() == kind.code() {
                    Some(0)
                } else {
                    None
                }
            }
        }
    }
}

#[derive(Clone, Copy)]
pub(crate) struct Domain {
    pub base: u32,
    pub logical: u16,
    pub ctl: u32,
    pub pmcr: u32,
}
impl Domain {
    const EMPTY: Self = Self {
        base: 0,
        logical: 0,
        ctl: 0,
        pmcr: 0,
    };
}
#[derive(Clone, Copy)]
pub(crate) struct Dtm {
    pub base: u32,
    pub domain: u8,
}
impl Dtm {
    const EMPTY: Self = Self { base: 0, domain: 0 };
}

pub(crate) struct Mesh<const N: usize, const D: usize> {
    nodes: [Node; N],
    len: usize,
    domains: [Domain; DOMAINS],
    monitors: [Dtm; D],
    pub detected: Detected,
}
/// Check the complete frame before reading any node register.
pub(crate) const fn frame(cfg: Config, at: u32) -> bool {
    at <= CHILD_NODE_ADDR && at.is_multiple_of(SIZE) && at + SIZE <= cfg.bytes
}
#[derive(Clone, Copy)]
struct Children {
    base: u32,
    count: u16,
}
/// Bound the child table within its own node.
pub(crate) const fn valid_table(offset: u16, count: u16) -> bool {
    count == 0
        || (offset >= 0x88 && offset.is_multiple_of(8) && offset as u32 + count as u32 * 8 <= SIZE)
}
impl Children {
    fn read(m: &impl Mmio, base: u32) -> Result<Self> {
        let data = info(m, CHILD_INFO.at(base as usize, 1))?;
        let count = data as u16;
        let offset = (data >> 16) as u16;
        if !valid_table(offset, count) {
            return Err(Fault::Topology.into());
        }
        Ok(Self {
            base: base + u32::from(offset),
            count,
        })
    }
    fn child(self, m: &impl Mmio, i: u16, cfg: Config) -> Result<Option<u32>> {
        let v = info(m, CHILD_PTR.at(self.base as usize, 1).at(i as usize, 8))?;
        if v == 0 || v as u32 & CHILD_NODE_EXTERNAL != 0 {
            return Ok(None);
        }
        let at = v as u32 & CHILD_NODE_ADDR;
        if at == cfg.root || !frame(cfg, at) {
            return Err(Fault::Topology.into());
        }
        Ok(Some(at))
    }
}
fn identity(m: &impl Mmio, base: u32) -> Result<NodeInfo> {
    Ok(NodeInfo::parse(info(m, NODE_INFO.at(base as usize, 1))?))
}
fn ports(m: &impl Mmio, base: u32) -> Result<u8> {
    let mut mask = 0;
    for p in 0..6 {
        let r = if p < 2 {
            MXP_CONNECT_INFO.at(p, 8)
        } else {
            MXP_CONNECT_INFO_P2.at(p - 2, 8)
        };
        if read(m, r.at(base as usize, 1))? != 0 {
            mask |= 1 << p;
        }
    }
    Ok(mask)
}
impl<const N: usize, const D: usize> Mesh<N, D> {
    pub(crate) const fn new() -> Self {
        Self {
            nodes: [Node::EMPTY; N],
            len: 0,
            domains: [Domain::EMPTY; DOMAINS],
            monitors: [Dtm::EMPTY; D],
            detected: Detected::EMPTY,
        }
    }
    pub(crate) fn nodes(&self) -> &[Node] {
        &self.nodes[..self.len]
    }
    pub(crate) fn domains(&self) -> &[Domain] {
        &self.domains[..self.detected.domains as usize]
    }
    pub(crate) fn monitors(&self) -> &[Dtm] {
        &self.monitors[..self.detected.monitors as usize]
    }
    fn insert(&mut self, node: Node) -> Result<()> {
        if self.nodes().iter().any(|n| n.base == node.base) {
            return Err(Fault::Topology.into());
        }
        *self.nodes.get_mut(self.len).ok_or(Invalid::Capacity)? = node;
        self.len += 1;
        Ok(())
    }
    /// Domain numbers follow sorted DTC logical IDs, independent of discovery order.
    fn domain(&mut self, m: &impl Mmio, base: u32, logical: u16) -> Result<()> {
        let n = self.detected.domains as usize;
        if n == DOMAINS || self.domains().iter().any(|d| d.logical == logical) {
            return Err(Fault::Topology.into());
        }
        let ctl = read(m, DT_DTC_CTL.at(base as usize, 1))?;
        let pmcr = read(m, DT_PMCR.at(base as usize, 1))?;
        if pmcr & PMU_EN != 0 {
            return Err(Fault::Owned.into());
        }
        self.domains[n] = Domain {
            base,
            logical,
            ctl,
            pmcr,
        };
        self.detected.domains += 1;
        self.domains[..=n].sort_unstable_by_key(|d| d.logical);
        Ok(())
    }
    fn endpoint(&mut self, m: &impl Mmio, xp: Node, base: u32) -> Result<()> {
        let ni = identity(m, base)?;
        let (port, device) = wire::endpoint(ni.id, xp.ports, self.detected.crosspoints == 1);
        let mut node = Node {
            info: ni,
            base,
            port,
            device,
            ..xp
        };
        match ni.kind {
            Kind::Trace => self.domain(m, base, ni.logical)?,
            Kind::MpamSecure | Kind::MpamNonSecure | Kind::Rnf | Kind::Cxla => {}
            Kind::Config | Kind::Xp => return Err(Fault::Topology.into()),
            Kind::Other(v) => return Err(Unsupported::Class(v).into()),
            _ => {
                if xp.ports & (1 << port) == 0 {
                    return Err(Fault::Topology.into());
                }
                if self.detected.multi {
                    node.monitor += u16::from(port / 2);
                }
            }
        }
        self.insert(node)
    }
    fn crosspoint(&mut self, m: &impl Mmio, cfg: Config, base: u32) -> Result<()> {
        let ni = identity(m, base)?;
        if ni.kind != Kind::Xp {
            return Err(Fault::Topology.into());
        }
        let domain = (read(m, DTM_UNIT_INFO.at(base as usize, 1))? & 3) as u8;
        let ports = ports(m, base)?;
        let xp = Node {
            info: ni,
            base,
            ports,
            domain,
            monitor: self.detected.monitors,
            port: 0,
            device: 0,
        };
        self.insert(xp)?;
        self.detected.ports |= ports;
        let count = if self.detected.multi {
            1 + u32::from(ports > 3) + u32::from(ports > 15)
        } else {
            1
        };
        for i in 0..count {
            let dtm = self
                .monitors
                .get_mut(self.detected.monitors as usize)
                .ok_or(Invalid::Capacity)?;
            *dtm = Dtm {
                base: base + i * DTM_OFFSET,
                domain,
            };
            self.detected.monitors += 1;
        }
        let children = Children::read(m, base)?;
        for i in 0..children.count {
            if let Some(offset) = children.child(m, i, cfg)? {
                self.endpoint(m, xp, offset)?;
            }
        }
        Ok(())
    }
    pub(crate) fn discover(&mut self, m: &impl Mmio, cfg: Config) -> Result<()> {
        self.len = 0;
        self.detected = Detected::EMPTY;
        if !frame(cfg, cfg.root) {
            return Err(Invalid::Aperture.into());
        }
        let base = cfg.root as usize;
        if identity(m, cfg.root)?.kind != Kind::Config {
            return Err(Fault::Topology.into());
        }
        let id = info(m, CFGM_PERIPH_ID_01.at(base, 1))?;
        let part = (id & 255) as u16 | (((id >> 32) & 15) as u16) << 8;
        if part != PART_CI700 {
            return Err(Unsupported::Part(part).into());
        }
        let revision = (read(m, CFGM_PERIPH_ID_23.at(base, 1))? as u8) >> 4;
        let global = info(m, CFGM_INFO_GLOBAL.at(base, 1))?;
        let more = info(m, CFGM_INFO_GLOBAL_1.at(base, 1))?;
        let channels = [
            more as u8 & 3,
            (global >> 52) as u8 & 3,
            (more >> 2) as u8 & 3,
            (global >> 50) as u8 & 3,
        ];
        let table = Children::read(m, cfg.root)?;
        if !(1..=144).contains(&table.count) {
            return Err(Fault::Topology.into());
        }
        self.detected = Detected {
            revision,
            multi: global >> 63 != 0,
            channels,
            crosspoints: table.count,
            ..Detected::EMPTY
        };
        for i in 0..table.count {
            let xp = table.child(m, i, cfg)?.ok_or(Fault::Topology)?;
            self.crosspoint(m, cfg, xp)?;
        }
        if self
            .monitors()
            .iter()
            .any(|t| t.domain >= self.detected.domains)
        {
            return Err(Fault::Topology.into());
        }
        Ok(())
    }
}
