//! What can go wrong, as data. A register reading all ones is
//! [`Error::Gone`]. A timed-out wait is [`Error::Timeout`]: Linux logs
//! ("RWP timeout, gone fishing", "redistributor failed to wakeup...") and
//! carries on; the caller may do the same.

hw::errors! {
    /// What a timed-out wait was for.
    pub enum Wait {
        /// `GICD_CTLR.RWP` to clear (`gic_dist_wait_for_rwp`).
        DistRwp => "distributor register write (GICD_CTLR.RWP)",
        /// `GICR_CTLR.RWP` to clear (`gic_redist_wait_for_rwp`).
        RedistRwp => "redistributor register write (GICR_CTLR.RWP)",
        /// `GICR_WAKER.ChildrenAsleep` to clear (`gic_enable_redist(true)`).
        RedistWake => "redistributor wake-up (GICR_WAKER.ChildrenAsleep clear)",
        /// `GICR_WAKER.ChildrenAsleep` to set (`gic_enable_redist(false)`).
        RedistSleep => "redistributor sleep (GICR_WAKER.ChildrenAsleep set)",
    }
    /// Arguments the driver rejected.
    pub enum Invalid {
        /// The INTID's state is not in this register frame: an SGI/PPI/EPPI
        /// given to the distributor, an SPI given to a redistributor, an LPI
        /// or reserved INTID anywhere, or one past what `TYPER` implements.
        NotHere { intid: u32 } => "INTID {intid} is not in this register frame",
        /// The trigger cannot be set on this INTID (`gic_set_type`: SGIs are
        /// edge only, `-EINVAL`).
        Trigger { intid: u32 } => "INTID {intid} cannot take that trigger",
        /// The `ICFGR` write did not stick on an SPI (`gic_configure_irq`
        /// read-back mismatch, `-EINVAL`). PPIs are reported as a warning, as
        /// Linux does ("PPI INTID%ld is secure or misconfigured").
        TriggerNotAccepted { intid: u32 } => "INTID {intid}: ICFGR write did not stick",
        /// A mask, route or unmask write failed during `gic_set_affinity`.
        RouteNotAccepted { intid: u32 } => "INTID {intid}: routing change did not stick",
        /// An SGI number above 15 (`gic_ipi_send_mask`: `WARN_ON(d->hwirq >= 16)`).
        NotSgi { intid: u32 } => "INTID {intid} is not an SGI",
        /// Routing an SGI/PPI (`gic_set_affinity` on an rdist interrupt, `-EINVAL`).
        NotRoutable { intid: u32 } => "INTID {intid} is private to a PE",
        /// A class for an SPI that goes to one PE only.
        NotShared { intid: u32 } => "INTID {intid} goes to one PE",
        /// Not a PPI or EPPI, or empty or ambiguous CPU ownership.
        Partition { intid:u32 } => "invalid partition of INTID {intid}",
    }
    /// What this driver does not implement or the hardware does not offer.
    pub enum Unsupported {
        /// `GICD_PIDR2`/`GICR_PIDR2` names neither GICv3 nor GICv4
        /// (`gic_validate_dist_version`: `-ENODEV`); `arch` is the `ArchRev`
        /// nibble read.
        NotGicV3 { arch: u32 } => "PIDR2.ArchRev {arch:#x} is not GICv3/v4",
        /// `ICC_SRE_EL1.SRE` would not set: the system-register interface is
        /// disabled at EL2 (`gic_cpu_sys_reg_enable`: "unable to set SRE").
        SreDisabled => "ICC_SRE_EL1.SRE disabled at EL2",
        /// Shared SPIs without classes, or no shared SPIs.
        Classes => "no classes for shared interrupts",
        /// No redistributor in the region matches this PE's affinity
        /// (`gic_populate_rdist`: "has no re-distributor!"); `affinity` is
        /// the `GICR_TYPER[63:32]` value looked for.
        NoRedistributor { affinity: u32 } => "no redistributor for affinity {affinity:#x}",
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use core::time::Duration;
    use hw::Timeout;
    use hw::wait::Waited;
    use std::format;

    #[test]
    fn displays() {
        let t: Error = Waited::TimedOut {
            what: Wait::DistRwp,
            timeout: Timeout::new(Duration::from_secs(1)),
        }
        .into();
        assert!(format!("{t}").contains("RWP"));
        let gone: Error = Waited::Gone {
            what: Wait::RedistWake,
        }
        .into();
        assert_eq!(gone, Error::Gone);
        for i in [
            Invalid::NotHere { intid: 1 },
            Invalid::Trigger { intid: 1 },
            Invalid::TriggerNotAccepted { intid: 1 },
            Invalid::RouteNotAccepted { intid: 1 },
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
