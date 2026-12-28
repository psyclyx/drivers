//! States and domains of a chip.
use crate::{Invalid, Result, Unsupported};
use cpuidle::Timing;
use smccc::psci::{Format, PowerState};

/// Most domains in a topology.
pub const MAX_DOMAINS: usize = 8;
/// One idle state of a CPU or a domain.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Idle {
    /// The whole `power_state` argument, for a domain also with the states
    /// of the levels below it.
    pub param: u32,
    /// Latencies and shortest useful time.
    pub timing: Timing,
}
/// CPUs that lose something together.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Domain {
    /// Logical CPU mask.
    pub cpus: u64,
    /// The domain around this one, later in the list.
    pub parent: Option<u8>,
    /// States, shallow ones first.
    pub states: &'static [Idle],
}
/// All CPUs and domains of a chip.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Topology {
    /// States of each CPU, shallow ones first, without the plain wait for
    /// an interrupt.
    pub cpus: &'static [&'static [Idle]],
    /// Domains, inner ones first.
    pub domains: &'static [Domain],
}
const fn idle(param: u32, entry_us: u32, exit_us: u32, minimum_us: u32) -> Idle {
    Idle {
        param,
        timing: Timing {
            entry_us,
            exit_us,
            minimum_us,
        },
    }
}
const MEDIUM: &[Idle] = &[idle(0x4, 93, 129, 560)];
const LARGE: &[Idle] = &[idle(0x4, 172, 130, 686)];
const CLUSTER: &[Idle] = &[idle(0x0100_0054, 2150, 1983, 9144)];
impl Topology {
    /// SM8850 (Canoe): two clusters, CPUs 0 to 5 and 6 to 7, below the CPU
    /// subsystem. No state loses the context of a CPU. From its device
    /// tree, `idle-states` and `/soc/psci`.
    pub const CANOE: Self = Self {
        cpus: &[MEDIUM, MEDIUM, MEDIUM, MEDIUM, MEDIUM, MEDIUM, LARGE, LARGE],
        domains: &[
            Domain {
                cpus: 0x3f,
                parent: Some(2),
                states: CLUSTER,
            },
            Domain {
                cpus: 0xc0,
                parent: Some(2),
                states: CLUSTER,
            },
            Domain {
                cpus: 0xff,
                parent: None,
                states: &[idle(0x0200_c354, 2800, 4400, 10_150)],
            },
        ],
    };
    /// Whether the domains form a tree, for `cpus` CPUs.
    pub fn valid(&self, cpus: usize) -> bool {
        self.cpus.len() == cpus && tree(self.domains, cpus)
    }
    /// Check that the format can express every state.
    pub(crate) fn encodable(&self, format: Format) -> Result<()> {
        let domains = self.domains.iter().map(|d| d.states);
        for s in self.cpus.iter().copied().chain(domains).flatten() {
            power(format, s.param)?;
        }
        Ok(())
    }
    /// The innermost domain of a CPU.
    pub fn leaf(&self, cpu: usize) -> Option<usize> {
        let bit = cpuidle::bit(cpu)?;
        self.domains.iter().position(|d| d.cpus & bit != 0)
    }
}
pub(crate) fn tree(list: &[Domain], cpus: usize) -> bool {
    let Some(all) = cpuidle::mask(cpus) else {
        return false;
    };
    list.len() <= MAX_DOMAINS
        && list.iter().enumerate().all(|(i, d)| {
            let inside = match d.parent {
                None => true,
                Some(p) => {
                    let p = usize::from(p);
                    p > i && list.get(p).is_some_and(|p| d.cpus & !p.cpus == 0)
                }
            };
            // Two domains share a CPU only on the way to the top.
            let apart =
                (i + 1..list.len()).all(|j| d.cpus & list[j].cpus == 0 || above(list, i, j));
            d.cpus != 0 && d.cpus & !all == 0 && inside && apart
        })
}
// Whether `outer` is around `inner`. Parents come later in the list.
fn above(list: &[Domain], inner: usize, outer: usize) -> bool {
    let mut at = inner;
    while at < outer {
        match list.get(at).and_then(|d| d.parent) {
            Some(p) if usize::from(p) > at => at = usize::from(p),
            _ => return false,
        }
    }
    at == outer
}
pub(crate) fn power(format: Format, param: u32) -> Result<PowerState> {
    PowerState::decode(format, param).ok_or_else(|| Unsupported::Parameter(param).into())
}
pub(crate) const TOPOLOGY: crate::Error = crate::Error::Invalid(Invalid::Topology);
