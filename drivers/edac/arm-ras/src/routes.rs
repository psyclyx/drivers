//! Error interrupt affinity. Linux exynos-ecc-handler.c,
//! ecc_irq_online_cpu, ecc_irq_offline_cpu and exynos_ecc_handler.
use crate::{Invalid, Result};
/// One Exynos error interrupt.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Line {
    /// Hardware interrupt number.
    pub irq: u32,
    /// CPUs permitted to read this error.
    pub affinity: u64,
}

/// One routing change due to CPU hotplug.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Route {
    /// Interrupt number.
    pub irq: u32,
    /// Eligible online CPUs, zero when the line must be masked.
    pub eligible: u64,
    /// First eligible CPU is coming online.
    pub enable: bool,
}

impl Route {
    /// Keep the current target if eligible. Otherwise choose the lowest
    /// online CPU. No target means the host should mask this interrupt.
    #[must_use]
    #[inline]
    pub const fn target(self, current: Option<u8>) -> Option<u8> {
        if let Some(cpu) = current
            && cpu < 64
            && self.eligible & (1 << cpu) != 0
        {
            return Some(cpu);
        }
        if self.eligible == 0 {
            None
        } else {
            Some(self.eligible.trailing_zeros() as u8)
        }
    }
}
/// Validated platform routes. The host owns the live online mask.
#[derive(Clone, Copy, Debug)]
pub struct Routes<'a>(&'a [Line]);
impl<'a> Routes<'a> {
    /// Reject duplicate line ownership and empty affinities.
    pub fn new(lines: &'a [Line]) -> Result<Self> {
        if lines.is_empty() {
            return Err(Invalid::Line.into());
        }
        for (i, line) in lines.iter().enumerate() {
            if line.affinity == 0 {
                return Err(Invalid::Affinity.into());
            }
            if lines[..i].iter().any(|p| p.irq == line.irq) {
                return Err(Invalid::Line.into());
            }
        }
        Ok(Self(lines))
    }
    /// Affected interrupts only. Pass an empty previous mask at startup,
    /// and an empty next mask at detach.
    pub fn changes(self, previous: u64, next: u64) -> impl Iterator<Item = Route> + 'a {
        self.0.iter().filter_map(move |l| {
            let old = previous & l.affinity;
            let eligible = next & l.affinity;
            (old != eligible).then_some(Route {
                irq: l.irq,
                eligible,
                enable: old == 0,
            })
        })
    }
    /// Validate delivery before selecting a CPU's RAS bank.
    #[inline]
    pub fn check(self, irq: u32, cpu: u8, online: u64) -> Result<()> {
        let l = self.0.iter().find(|l| l.irq == irq).ok_or(Invalid::Line)?;
        if cpu >= 64 || online & l.affinity & (1 << cpu) == 0 {
            return Err(Invalid::Affinity.into());
        }
        Ok(())
    }
}
