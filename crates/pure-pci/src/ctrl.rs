//! The host bridge: [`Controller`] owns one PCI segment's configuration
//! space (ECAM, port `0xCF8`, a hypervisor call: any [`ConfigSpace`]) and
//! the [`Config`] the core runs under, and drives the probe-time sequence
//! `pci_host_probe()` performs: scan the hierarchy, size and assign
//! resources, program BARs and bridge windows, turn the bridges on.
//!
//! Everything a function's driver later does to its own configuration
//! space is a [`Device`] method (FLR, power
//! states, MSI/MSI-X, AER, ACS/ARI/PTM, DPC in [`crate::dpc`], SR-IOV in
//! [`crate::sriov`]), and a slot is a [`SlotPort`](crate::hotplug::SlotPort). Every bounded wait they do takes its
//! bound from [`Timeouts`].

use core::time::Duration;

use pure_hw::Hal;

use crate::assign::{self, AssignOutcome, AssignPolicy, HostWindows};
use crate::bus::{Bdf, ConfigSpace, FunctionConfig};
use crate::device::Device;
use crate::enumerate::{self, ScanPolicy};
use crate::error::Error;
use crate::topology::{Function, Topology};

/// Every bound and fixed delay of the core, with Linux's values in
/// [`LINUX`](Self::LINUX). A bound `x` is polled every `x_poll`.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct Timeouts {
    /// Configuration Request Retry Status on a vendor-id read
    /// (`pci_scan_device()`: `60*1000` ms; polled 1, 2, 4, ... ms by
    /// `pci_bus_wait_rrs()`).
    pub rrs: Duration,
    /// A function to answer after a reset (`PCIE_RESET_READY_POLL_MS`;
    /// `pci_dev_wait()` polls 1, 2, 4, ... ms).
    pub reset_ready: Duration,
    /// First delay of the doubling polls of `rrs` and `reset_ready`.
    pub reset_ready_poll: Duration,
    /// After setting `BCR_FLR` before the first access ("a device must
    /// complete an FLR within 100ms", `pcie_flr()`).
    pub flr: Duration,
    /// `pci_wait_for_pending()`: `DEVSTA.TRPND` is checked four times,
    /// sleeping 0, 1, 2 and 4 times this between.
    pub pending_poll: Duration,
    /// D3hot to D0 and D0 to D3hot (`PCI_PM_D3HOT_WAIT`, 10 ms).
    pub d3hot: Duration,
    /// To or from D2 (`PCI_PM_D2_DELAY`, 200 µs).
    pub d2: Duration,
    /// `PCI_BRIDGE_CTL_BUS_RESET` hold time (`pci_reset_secondary_bus()`:
    /// "Trst of 1ms. Double this to 2ms").
    pub bus_reset: Duration,
    /// After a link comes up or a reset releases, before the first
    /// configuration request (`PCIE_RESET_CONFIG_WAIT_MS`, 100 ms).
    pub link_settle: Duration,
    /// `LNKSTA.DLLLA`/`LT` to reach a value (`PCIE_LINK_RETRAIN_TIMEOUT_MS`).
    pub link: Duration,
    /// Poll interval for `link` (`pcie_wait_for_link_status()`: `msleep(1)`).
    pub link_poll: Duration,
    /// `SLTSTA.CC` after a slot command (`pcie_wait_cmd()`: 1 s).
    pub slot_command: Duration,
    /// Poll interval for `slot_command` (`pcie_poll_cmd()`: 10 ms).
    pub slot_command_poll: Duration,
    /// `SLTSTA.PDS` after the link came up (`pcie_wait_for_presence()`:
    /// 1250 ms).
    pub presence: Duration,
    /// Poll interval for `presence` (10 ms).
    pub presence_poll: Duration,
    /// After powering a slot off (`remove_board()`: "at least 1 second").
    pub slot_power_off: Duration,
    /// `DPC_STATUS.RP_BUSY` to clear (`dpc_wait_rp_inactive()`: `HZ`).
    pub dpc_rp_busy: Duration,
    /// Poll interval for `dpc_rp_busy` (10 ms).
    pub dpc_rp_busy_poll: Duration,
    /// After `VF Enable` before touching a VF (`sriov_enable()`:
    /// `msleep(100)`).
    pub vf_enable: Duration,
}

impl Timeouts {
    /// Linux's numbers (`drivers/pci/pci.c`, `pci.h`, `pciehp_hpc.c`,
    /// `dpc.c`, `iov.c`).
    pub const LINUX: Self = Self {
        rrs: Duration::from_secs(60),
        reset_ready: Duration::from_secs(60),
        reset_ready_poll: Duration::from_millis(1),
        flr: Duration::from_millis(100),
        pending_poll: Duration::from_millis(100),
        d3hot: Duration::from_millis(10),
        d2: Duration::from_micros(200),
        bus_reset: Duration::from_millis(2),
        link_settle: Duration::from_millis(100),
        link: Duration::from_secs(1),
        link_poll: Duration::from_millis(1),
        slot_command: Duration::from_secs(1),
        slot_command_poll: Duration::from_millis(10),
        presence: Duration::from_millis(1250),
        presence_poll: Duration::from_millis(10),
        slot_power_off: Duration::from_secs(1),
        dpc_rp_busy: Duration::from_secs(1),
        dpc_rp_busy_poll: Duration::from_millis(10),
        vf_enable: Duration::from_millis(100),
    };
}

impl Default for Timeouts {
    fn default() -> Self {
        Self::LINUX
    }
}

/// What a host bridge is and how the core treats it.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct Config {
    /// First bus of the segment (`busn_res.start`).
    pub root_bus: u8,
    /// Last bus the configuration mechanism reaches (`busn_res.end`; for
    /// ECAM, [`Ecam::max_bus`](crate::bus::Ecam::max_bus)).
    pub max_bus: u8,
    /// The host bridge's apertures (from ACPI `_CRS` or the device tree's
    /// `ranges`).
    pub host: HostWindows,
    /// Bus numbering.
    pub scan: ScanPolicy,
    /// Hotplug reserves.
    pub assign: AssignPolicy,
    /// Forget firmware's BAR and window addresses and lay the tree out
    /// afresh ([`assign::release`]); `false` keeps firmware's layout and
    /// only places what firmware left unassigned.
    pub reassign: bool,
    /// Bounds and delays.
    pub timeouts: Timeouts,
}

impl Config {
    /// Linux's defaults for a segment covering `root_bus..=max_bus` with
    /// apertures `host`: keep sane firmware bus numbers, reserve one bus,
    /// 256 B of I/O and 2 MiB of each memory type behind hotplug bridges,
    /// reassign every resource.
    #[must_use]
    pub const fn new(root_bus: u8, max_bus: u8, host: HostWindows) -> Self {
        Self {
            root_bus,
            max_bus,
            host,
            scan: ScanPolicy::LINUX,
            assign: AssignPolicy::LINUX,
            reassign: true,
            timeouts: Timeouts::LINUX,
        }
    }
}

/// One host bridge (PCI segment): its configuration space and [`Config`].
/// Construction touches nothing.
#[derive(Debug, Clone, Copy)]
pub struct Controller<C> {
    space: C,
    cfg: Config,
}

impl<C: ConfigSpace> Controller<C> {
    /// Attach to the segment behind `space`. Rejects a bus range that is
    /// empty (`max_bus < root_bus`).
    pub fn new(space: C, cfg: Config) -> Result<Self, Error> {
        if cfg.max_bus < cfg.root_bus {
            return Err(Error::Invalid(crate::error::Invalid::Range));
        }
        Ok(Self { space, cfg })
    }
    /// The configuration.
    #[must_use]
    pub const fn config(&self) -> &Config {
        &self.cfg
    }
    /// The bounds in force.
    #[must_use]
    pub const fn timeouts(&self) -> &Timeouts {
        &self.cfg.timeouts
    }
    /// The segment's configuration space.
    #[must_use]
    pub const fn space(&self) -> &C {
        &self.space
    }
    /// One function's configuration space, the [`pure_hw::PciConfig`] its
    /// driver takes.
    #[must_use]
    pub fn function(&self, bdf: Bdf) -> FunctionConfig<'_, C> {
        self.space.function(bdf)
    }
    /// Per-function services for `f` (found by [`enumerate`](Self::enumerate)).
    #[must_use]
    pub fn device(&self, f: &Function) -> Device<FunctionConfig<'_, C>> {
        Device::new(self.function(f.bdf), f, self.cfg.timeouts)
    }

    /// `pci_scan_child_bus()` from the root bus: fill `topo`, numbering
    /// buses as [`ScanPolicy`] says. Returns the highest bus in use.
    pub async fn enumerate<H: Hal + ?Sized, const N: usize>(
        &self,
        hal: &H,
        topo: &mut Topology<N>,
    ) -> Result<u8, Error> {
        enumerate::scan(
            hal,
            &self.space,
            self.cfg.root_bus,
            self.cfg.max_bus,
            &self.cfg,
            topo,
        )
        .await
    }

    /// `pci_assign_unassigned_root_bus_resources()`'s plan: release
    /// firmware's layout if [`Config::reassign`], size every bridge window
    /// and hand out addresses from the host apertures. Pure: nothing is
    /// written until [`program`](Self::program).
    pub fn assign<const N: usize>(&self, topo: &mut Topology<N>) -> AssignOutcome {
        if self.cfg.reassign {
            assign::release(topo);
        }
        assign::size_bridges(topo, &self.cfg.assign);
        assign::assign(topo, &self.cfg.host)
    }

    /// Write the plan: BARs, ROMs, bridge windows.
    pub fn program<const N: usize>(&self, topo: &Topology<N>) -> Result<(), Error> {
        assign::program(topo, &self.space)
    }

    /// `pci_host_probe()`: [`enumerate`](Self::enumerate),
    /// [`assign`](Self::assign), [`program`](Self::program), then
    /// `pci_bus_add_devices()`'s bridge enables. Endpoints are left with
    /// decoding off for their drivers to enable
    /// ([`Device::enable`](crate::device::Device::enable)).
    pub async fn bring_up<H: Hal + ?Sized, const N: usize>(
        &self,
        hal: &H,
        topo: &mut Topology<N>,
    ) -> Result<AssignOutcome, Error> {
        let max = self.enumerate(hal, topo).await?;
        let out = self.assign(topo);
        self.program(topo)?;
        assign::enable_bridges(topo, &self.space);
        pure_hw::log!(
            hal,
            Info,
            "pci: {} functions on buses {:02x}-{max:02x}, {} resources assigned, {} failed",
            topo.len(),
            self.cfg.root_bus,
            out.assigned,
            out.failed
        );
        Ok(out)
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn defaults() {
        let c = Config::new(0, 0xff, HostWindows::default());
        assert_eq!(c.timeouts, Timeouts::default());
        assert_eq!(c.timeouts.flr, Duration::from_millis(100));
        assert!(c.reassign);
        let bad = Config::new(4, 3, HostWindows::default());
        let m = pure_hw::ArrayMmio::<4>::new();
        let space = crate::bus::Ecam::new(&m, 0);
        assert!(Controller::new(space, bad).is_err());
        let ok = Controller::new(space, c).unwrap();
        assert_eq!(ok.config().max_bus, 0xff);
        assert_eq!(ok.timeouts().d3hot, Duration::from_millis(10));
        assert_eq!(ok.space().buses(), 0);
    }
}
