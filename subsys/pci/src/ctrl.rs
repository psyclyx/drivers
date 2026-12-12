//! The host bridge: [`Controller`] owns one PCI segment's configuration
//! space (ECAM, port `0xCF8`, a hypervisor call: any [`ConfigSpace`]) and
//! the [`Config`] the core runs under, and drives the probe-time sequence
//! `pci_host_probe()` performs: scan the hierarchy, size and assign
//! resources, program BARs and bridge windows, turn the bridges on.
//!
//! Everything a function's driver later does to its own configuration
//! space is a [`Device`] method (FLR, power
//! states, MSI/MSI-X, AER, ACS/ARI/PTM, DPC in [`crate::dpc`], SR-IOV in
//! [`crate::sriov`]), and a slot is a [`SlotPort`](crate::hotplug::SlotPort).
//! Every bounded wait they do takes its bound from [`Timeouts`].

use core::time::Duration;

use hw::time::{ms, s, us};
use hw::wait::Backoff;
use hw::{Bound, Diag, Sleep};

use crate::assign::{self, AssignOutcome, AssignPolicy, HostWindows};
use crate::bus::{Bdf, ConfigSpace, FunctionConfig};
use crate::device::Device;
use crate::enumerate::{self, ScanPolicy};
use crate::error::{Error, Invalid};
use crate::topology::{Function, Topology};

/// Every bound and fixed delay of the core, with Linux's values in
/// [`LINUX`](Self::LINUX). Tests shorten them; kernels do not.
///
/// A [`Backoff`] is polled the way Linux polls a function that may take
/// seconds: first after `poll`, then after twice that, and so on (Linux
/// sets no cap: `max` is [`DOUBLING`]), the last sleep cut short at
/// `limit`.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct Timeouts {
    /// Configuration Request Retry Status on a vendor-id read
    /// (`pci_scan_device()`: `60*1000` ms; `pci_bus_wait_rrs()` sleeps 1,
    /// 2, 4, ... ms).
    pub rrs: Backoff,
    /// After this long in [`rrs`](Self::rrs), each further retry is
    /// logged (`pci_bus_wait_rrs()`: `delay >= 1000`).
    pub rrs_note: Duration,
    /// A function to answer after a reset
    /// (`PCIE_RESET_READY_POLL_MS`; `pci_dev_wait()` sleeps 1, 2, 4, ... ms).
    pub reset_ready: Backoff,
    /// After setting `BCR_FLR` before the first access ("a device must
    /// complete an FLR within 100ms", `pcie_flr()`).
    pub flr: Duration,
    /// After FLR, for a function with
    /// [`FLR_DELAY_250MS`](crate::Quirks::FLR_DELAY_250MS)
    /// (`delay_250ms_after_flr()`: `msleep(250)`).
    pub flr_quirk: Duration,
    /// `DEVSTA.TRPND` (or `AF_STATUS.TP`) to clear
    /// (`pci_wait_for_pending()`: four looks, sleeping 100, 200, 400 ms
    /// between).
    pub pending: Backoff,
    /// D3hot to D0 and D0 to D3hot (`PCI_PM_D3HOT_WAIT`, 10 ms).
    pub d3hot: Duration,
    /// Around D3hot for a function with
    /// [`D3HOT_DELAY_20MS`](crate::Quirks::D3HOT_DELAY_20MS)
    /// (`quirk_ryzen_xhci_d3hot()`: `quirk_d3hot_delay(dev, 20)`).
    pub d3hot_quirk: Duration,
    /// To or from D2 (`PCI_PM_D2_DELAY`, 200 µs).
    pub d2: Duration,
    /// `PCI_BRIDGE_CTL_BUS_RESET` hold time (`pci_reset_secondary_bus()`:
    /// "Trst of 1ms. Double this to 2ms").
    pub bus_reset: Duration,
    /// After a link comes up or a reset releases, before the first
    /// configuration request (`PCIE_RESET_CONFIG_WAIT_MS`, 100 ms).
    pub link_settle: Duration,
    /// `LNKSTA.DLLLA`/`LT` to reach a value (`PCIE_LINK_RETRAIN_TIMEOUT_MS`,
    /// polled every 1 ms by `pcie_wait_for_link_status()`).
    pub link: Bound,
    /// `SLTSTA.CC` after a slot command (`pcie_wait_cmd()`: 1 s;
    /// `pcie_poll_cmd()`: every 10 ms).
    pub slot_command: Bound,
    /// `SLTSTA.PDS` after the link came up (`pcie_wait_for_presence()`:
    /// 1250 ms, every 10 ms).
    pub presence: Bound,
    /// After powering a slot off (`remove_board()`: "at least 1 second").
    pub slot_power_off: Duration,
    /// `DPC_STATUS.RP_BUSY` to clear (`dpc_wait_rp_inactive()`: `HZ`,
    /// every 10 ms).
    pub dpc_rp_busy: Bound,
    /// After `VF Enable` before touching a VF (`sriov_enable()`:
    /// `msleep(100)`).
    pub vf_enable: Duration,
    /// After clearing `VF Enable` before zeroing `NumVFs`
    /// (`sriov_disable()`: `ssleep(1)`).
    pub vf_disable: Duration,
}

/// The cap of Linux's RRS, reset-readiness and pending-transaction back-offs:
/// none (`pci_bus_wait_rrs()`, `pci_dev_wait()` and `pci_wait_for_pending()`
/// double `delay` until the timeout).
pub const DOUBLING: Duration = Duration::MAX;

impl Timeouts {
    /// Linux's numbers (`drivers/pci/pci.c`, `probe.c`, `pci.h`,
    /// `pciehp_hpc.c`, `dpc.c`, `iov.c`).
    pub const LINUX: Self = Self {
        rrs: Bound::new(s(60), ms(1)).backoff(DOUBLING),
        rrs_note: s(1),
        reset_ready: Bound::new(s(60), ms(1)).backoff(DOUBLING),
        flr: ms(100),
        flr_quirk: ms(250),
        pending: Bound::new(ms(700), ms(100)).backoff(DOUBLING),
        d3hot: ms(10),
        d3hot_quirk: ms(20),
        d2: us(200),
        bus_reset: ms(2),
        link_settle: ms(100),
        link: Bound::new(s(1), ms(1)),
        slot_command: Bound::new(s(1), ms(10)),
        presence: Bound::new(ms(1250), ms(10)),
        slot_power_off: s(1),
        dpc_rp_busy: Bound::new(s(1), ms(10)),
        vf_enable: ms(100),
        vf_disable: s(1),
    };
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
            return Err(Invalid::Range.into());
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
    /// One function's configuration space, the [`hw::PciConfig`] its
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
    pub async fn enumerate<H: Sleep + Diag + ?Sized, const N: usize>(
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
    pub async fn bring_up<H: Sleep + Diag + ?Sized, const N: usize>(
        &self,
        hal: &H,
        topo: &mut Topology<N>,
    ) -> Result<AssignOutcome, Error> {
        let max = self.enumerate(hal, topo).await?;
        let out = self.assign(topo);
        self.program(topo)?;
        assign::enable_bridges(topo, &self.space);
        hw::log!(
            hal,
            Info,
            "{} functions on buses {:02x}-{max:02x}, {} resources assigned, {} failed",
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
        assert_eq!(c.timeouts, Timeouts::LINUX);
        assert_eq!(c.timeouts.flr, ms(100));
        assert!(c.reassign);
        let bad = Config::new(4, 3, HostWindows::default());
        let m = hw::ArrayMmio::<4>::new();
        let space = crate::bus::Ecam::new(&m, 0);
        assert!(Controller::new(space, bad).is_err());
        let ok = Controller::new(space, c).unwrap();
        assert_eq!(ok.config().max_bus, 0xff);
        assert_eq!(ok.timeouts().d3hot, ms(10));
        assert_eq!(ok.space().buses(), 0);
    }

    /// The control futures are `Send` when the caller's types are, and their
    /// sizes (recorded in the README) stay small enough to pin anywhere.
    #[test]
    fn control_futures_are_send_and_small() {
        use hw::NopHal;

        use hw::testing::assert_send;
        // An empty segment: `ArrayMmio` is not `Sync` (it is `Cell`s), so a
        // stateless configuration space stands in for the caller's.
        #[derive(Clone, Copy)]
        struct Empty;
        impl ConfigSpace for Empty {
            fn read32(&self, _: Bdf, _: u16) -> u32 {
                u32::MAX
            }
            fn write32(&self, _: Bdf, _: u16, _: u32) {}
        }
        let hal = NopHal::new();
        let ctrl = Controller::new(Empty, Config::new(0, 0, HostWindows::default())).unwrap();
        let mut topo = Topology::<64>::new();
        let bdf = Bdf::new(0, 0, 0);
        let f = crate::enumerate::setup_function(&ctrl.function(bdf), bdf, 0x1234_8086, None);
        let dev = ctrl.device(&f);
        let bring_up = ctrl.bring_up(&hal, &mut topo);
        assert_send(&bring_up);
        let bring_up_size = core::mem::size_of_val(&bring_up);
        drop(bring_up);
        let flr = dev.flr(&hal);
        assert_send(&flr);
        let sizes = [bring_up_size, core::mem::size_of_val(&flr)];
        std::println!("future sizes: bring_up {} B, flr {} B", sizes[0], sizes[1]);
        assert!(sizes.iter().all(|&s| s < 4096), "{sizes:?}");
    }
}
