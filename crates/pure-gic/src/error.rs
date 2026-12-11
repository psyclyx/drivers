//! What can go wrong, as data.

use pure_hw::{Timeout, WaitError};

/// A failure.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum Error {
    /// A bounded wait elapsed. Linux logs ("RWP timeout, gone fishing",
    /// "redistributor failed to wakeup...") and carries on; the caller may
    /// do the same.
    Timeout {
        /// What the driver was waiting for.
        waiting_for: Wait,
        /// The bound that was missed.
        timeout: Timeout,
    },
    /// A register read as all ones: nothing answers at this address.
    ControllerGone,
    /// The caller passed something the GIC cannot take.
    Invalid(Invalid),
    /// The hardware or request is outside what this driver implements.
    Unsupported(Unsupported),
}

/// What a timed-out wait was for.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum Wait {
    /// `GICD_CTLR.RWP` to clear (`gic_dist_wait_for_rwp`).
    DistRwp,
    /// `GICR_CTLR.RWP` to clear (`gic_redist_wait_for_rwp`).
    RedistRwp,
    /// `GICR_WAKER.ChildrenAsleep` to clear (`gic_enable_redist(true)`).
    RedistWake,
    /// `GICR_WAKER.ChildrenAsleep` to set (`gic_enable_redist(false)`).
    RedistSleep,
}

/// Arguments the driver rejected.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum Invalid {
    /// The INTID's state is not in this register frame: an SGI/PPI/EPPI
    /// given to the distributor, an SPI given to a redistributor, an LPI
    /// or reserved INTID anywhere, or one past what `TYPER` implements.
    NotHere {
        /// The INTID.
        intid: u32,
    },
    /// The trigger cannot be set on this INTID (`gic_set_type`: SGIs are
    /// edge only, `-EINVAL`).
    Trigger {
        /// The INTID.
        intid: u32,
    },
    /// The `ICFGR` write did not stick on an SPI (`gic_configure_irq`
    /// read-back mismatch, `-EINVAL`). PPIs are reported as a warning, as
    /// Linux does ("PPI INTID%ld is secure or misconfigured").
    TriggerNotAccepted {
        /// The INTID.
        intid: u32,
    },
    /// An SGI number above 15 (`gic_ipi_send_mask`: `WARN_ON(d->hwirq >= 16)`).
    NotSgi {
        /// The INTID.
        intid: u32,
    },
    /// Routing an SGI/PPI (`gic_set_affinity` on an rdist interrupt, `-EINVAL`).
    NotRoutable {
        /// The INTID.
        intid: u32,
    },
}

/// What this driver does not implement or the hardware does not offer.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum Unsupported {
    /// `GICD_PIDR2`/`GICR_PIDR2` names neither GICv3 nor GICv4
    /// (`gic_validate_dist_version`: `-ENODEV`).
    NotGicV3 {
        /// The `ArchRev` nibble read.
        arch: u32,
    },
    /// `ICC_SRE_EL1.SRE` would not set: the system-register interface is
    /// disabled at EL2 (`gic_cpu_sys_reg_enable`: "unable to set SRE").
    SreDisabled,
    /// No redistributor in the region matches this PE's affinity
    /// (`gic_populate_rdist`: "has no re-distributor!").
    NoRedistributor {
        /// The `GICR_TYPER[63:32]` value looked for.
        affinity: u32,
    },
}

impl From<Invalid> for Error {
    fn from(e: Invalid) -> Self {
        Error::Invalid(e)
    }
}

impl From<Unsupported> for Error {
    fn from(e: Unsupported) -> Self {
        Error::Unsupported(e)
    }
}

impl Error {
    /// Map a `wait_bit` failure: all ones is the GIC gone, a timeout names
    /// what was polled.
    #[must_use]
    pub const fn from_wait(what: Wait, e: WaitError) -> Self {
        match e {
            WaitError::Gone => Error::ControllerGone,
            WaitError::Timeout(t) => Error::Timeout {
                waiting_for: what,
                timeout: t,
            },
        }
    }
}

impl core::fmt::Display for Wait {
    fn fmt(&self, f: &mut core::fmt::Formatter<'_>) -> core::fmt::Result {
        f.write_str(match self {
            Wait::DistRwp => "distributor register write (GICD_CTLR.RWP)",
            Wait::RedistRwp => "redistributor register write (GICR_CTLR.RWP)",
            Wait::RedistWake => "redistributor wake-up (GICR_WAKER.ChildrenAsleep clear)",
            Wait::RedistSleep => "redistributor sleep (GICR_WAKER.ChildrenAsleep set)",
        })
    }
}

impl core::fmt::Display for Error {
    fn fmt(&self, f: &mut core::fmt::Formatter<'_>) -> core::fmt::Result {
        match self {
            Error::Timeout {
                waiting_for,
                timeout,
            } => write!(f, "timed out waiting for {waiting_for}: {timeout}"),
            Error::ControllerGone => f.write_str("GIC not responding (register reads all ones)"),
            Error::Invalid(i) => write!(f, "invalid argument: {i}"),
            Error::Unsupported(u) => write!(f, "unsupported: {u}"),
        }
    }
}

impl core::fmt::Display for Invalid {
    fn fmt(&self, f: &mut core::fmt::Formatter<'_>) -> core::fmt::Result {
        match self {
            Invalid::NotHere { intid } => write!(f, "INTID {intid} is not in this register frame"),
            Invalid::Trigger { intid } => write!(f, "INTID {intid} cannot take that trigger"),
            Invalid::TriggerNotAccepted { intid } => {
                write!(f, "INTID {intid}: ICFGR write did not stick")
            }
            Invalid::NotSgi { intid } => write!(f, "INTID {intid} is not an SGI"),
            Invalid::NotRoutable { intid } => write!(f, "INTID {intid} is private to a PE"),
        }
    }
}

impl core::fmt::Display for Unsupported {
    fn fmt(&self, f: &mut core::fmt::Formatter<'_>) -> core::fmt::Result {
        match self {
            Unsupported::NotGicV3 { arch } => write!(f, "PIDR2.ArchRev {arch:#x} is not GICv3/v4"),
            Unsupported::SreDisabled => f.write_str("ICC_SRE_EL1.SRE disabled at EL2"),
            Unsupported::NoRedistributor { affinity } => {
                write!(f, "no redistributor for affinity {affinity:#x}")
            }
        }
    }
}

impl core::error::Error for Error {}

/// `Result` with this crate's error.
pub type Result<T> = core::result::Result<T, Error>;

#[cfg(test)]
mod tests {
    use super::*;
    use core::time::Duration;
    use std::format;

    #[test]
    fn displays() {
        let t = Error::from_wait(
            Wait::DistRwp,
            WaitError::Timeout(Timeout {
                after: Duration::from_secs(1),
            }),
        );
        assert!(format!("{t}").contains("RWP"));
        assert_eq!(
            Error::from_wait(Wait::RedistWake, WaitError::Gone),
            Error::ControllerGone
        );
        assert!(format!("{}", Error::ControllerGone).contains("all ones"));
        for i in [
            Invalid::NotHere { intid: 1 },
            Invalid::Trigger { intid: 1 },
            Invalid::TriggerNotAccepted { intid: 1 },
            Invalid::NotSgi { intid: 1 },
            Invalid::NotRoutable { intid: 1 },
        ] {
            assert!(format!("{}", Error::from(i)).contains("INTID 1"));
        }
        for u in [
            Unsupported::NotGicV3 { arch: 2 },
            Unsupported::SreDisabled,
            Unsupported::NoRedistributor { affinity: 3 },
        ] {
            assert!(format!("{}", Error::from(u)).starts_with("unsupported"));
        }
        for w in [Wait::RedistRwp, Wait::RedistWake, Wait::RedistSleep] {
            assert!(format!("{w}").contains("redistributor"));
        }
    }
}
