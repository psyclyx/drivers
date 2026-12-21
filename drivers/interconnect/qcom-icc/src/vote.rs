//! Traffic aggregation. linux: icc-rpm.c qcom_icc_rpm_set,
//! qcom_icc_rpm_aggregate and holi.c qnoc_sync_state.
use crate::{
    Error, Fabric, Invalid, Path, Result,
    holi::{NODES, RESOURCES},
};
use rpm::Set;
/// RPM active keepalive in hertz for an idle fabric.
pub const KEEPALIVE: u32 = 19_200_000;
/// Maximum bus clock request in hertz.
pub const MAX_HZ: u32 = i32::MAX as u32;
/// RPM bandwidth parameter in bytes/second, little-endian u64.
pub const BW: u32 = u32::from_le_bytes(*b"bw\0\0");
/// One fabric's clock policy.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Policy {
    /// Sleep-capable clock binding.
    pub bus: u16,
    /// Active-only clock binding.
    pub bus_active: u16,
    /// Average bandwidth multiplier in percent.
    pub util_percent: u16,
    /// Hold active at the boot rate until sync and retain an idle floor.
    pub keepalive: bool,
}

impl Policy {
    /// Conventional paired RPMCC bindings, no policy overrides.
    pub const fn pair(bus: u16) -> Self {
        Self {
            bus,
            bus_active: bus.saturating_add(1),
            util_percent: 100,
            keepalive: false,
        }
    }
    pub(crate) fn clock(self, set: Set) -> u16 {
        match set {
            Set::Sleep => self.bus,
            Set::Active => self.bus_active,
        }
    }
}
/// Ordered by [`Fabric`].
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct Config(pub [Policy; 6]);
impl Config {
    /// Holi RPMCC bindings. Supply per-fabric policy before starting.
    pub const HOLI: Self = Self([
        Policy::pair(6),
        Policy::pair(12),
        Policy::pair(40),
        Policy::pair(14),
        Policy::pair(16),
        Policy::pair(4),
    ]);
    /// Change one fabric's mapping or utilization.
    pub fn policy(&mut self, fabric: Fabric) -> &mut Policy {
        &mut self.0[fabric as usize]
    }
    /// Validate that each output has a unique vote owner.
    pub fn validate(&self) -> Result<()> {
        for (i, p) in self.0.iter().enumerate() {
            if p.util_percent == 0
                || p.bus == p.bus_active
                || self.0[..i].iter().any(|q| {
                    [p.bus, p.bus_active]
                        .iter()
                        .any(|&id| id == q.bus || id == q.bus_active)
                })
            {
                return Err(Error::Invalid(Invalid::Policy));
            }
        }
        Ok(())
    }
}
pub use interconnect::Bandwidth;
pub(crate) fn rate(traffic: Bandwidth, factor: u16, channels: u8, width: u16) -> u32 {
    let sustained =
        (u128::from(traffic.average) * u128::from(factor)).div_ceil(100 * u128::from(channels));
    let scaled = sustained
        .max(u128::from(traffic.peak))
        .div_ceil(u128::from(width));
    scaled.min(u128::from(MAX_HZ)) as u32
}
/// One client path.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Request {
    /// Route including all fabric bridges.
    pub path: Path,
    /// Required bandwidth.
    pub bandwidth: Bandwidth,
    /// Exclude this client from sleep votes.
    pub active_only: bool,
}

/// Atomic replacement of one client slot.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Edit {
    /// Client slot.
    pub client: usize,
    /// New request, or None to release.
    pub request: Option<Request>,
}

/// Reject duplicate or out-of-range slots before touching either fabric.
pub(crate) fn check_clients(slots: usize, n: usize, index: impl Fn(usize) -> usize) -> Result<()> {
    for i in 0..n {
        let current = index(i);
        if current >= slots || (0..i).any(|j| index(j) == current) {
            return Err(Error::Invalid(Invalid::Client));
        }
    }
    Ok(())
}

/// A complete set of firmware and clock votes.
#[derive(Clone, Debug, PartialEq, Eq)]
pub struct Plan {
    pub(crate) hz: [[u32; 2]; Fabric::ALL.len()],
    pub(crate) average: [[u64; 2]; RESOURCES.len()],
}
impl Plan {
    /// No requests or floors.
    pub const OFF: Self = Self {
        hz: [[0; 2]; Fabric::ALL.len()],
        average: [[0; 2]; RESOURCES.len()],
    };
    /// Clock request in hertz.
    pub fn rate(&self, fabric: Fabric, set: Set) -> u32 {
        self.hz[fabric as usize][set as usize]
    }
    /// Remote aggregate for a port, if this node has an RPM ID.
    pub fn bandwidth(&self, node: crate::Id, set: Set) -> Option<u64> {
        node.node()
            .remote
            .map(|i| self.average[usize::from(i)][set as usize])
    }
    /// Calculate both power contexts without modifying the controller.
    /// `boot` requests the temporary maximum on keepalive networks.
    pub fn calculate(
        cfg: &Config,
        clients: &[Option<Request>],
        edits: &[Edit],
        boot: bool,
    ) -> Result<Self> {
        cfg.validate()?;
        check_clients(clients.len(), edits.len(), |i| edits[i].client)?;
        let mut result = Self::OFF;
        for set in [Set::Active, Set::Sleep] {
            let mut totals = [Bandwidth::ZERO; NODES.len()];
            for (i, prior) in clients.iter().enumerate() {
                let proposal = edits
                    .iter()
                    .find(|e| e.client == i)
                    .map_or(*prior, |e| e.request);
                if let Some(request) = proposal {
                    if set == Set::Sleep && request.active_only {
                        continue;
                    }
                    for id in request.path.nodes() {
                        let b = &mut totals[usize::from(id.0)];
                        *b = b
                            .checked_combine(request.bandwidth)
                            .ok_or(Invalid::Overflow)?;
                    }
                }
            }
            for (node, traffic) in NODES.iter().zip(totals) {
                let i = node.fabric as usize;
                let rate = rate(traffic, cfg.0[i].util_percent, node.channels, node.width);
                let current = &mut result.hz[i][set as usize];
                *current = (*current).max(rate);
                if let Some(idx) = node.remote {
                    result.average[usize::from(idx)][set as usize] = traffic.average;
                }
            }
        }
        for (rates, p) in result.hz.iter_mut().zip(cfg.0) {
            if p.keepalive {
                let active = &mut rates[Set::Active as usize];
                if boot {
                    *active = MAX_HZ;
                } else if *active == 0 {
                    *active = KEEPALIVE;
                }
            }
        }
        Ok(result)
    }
}
