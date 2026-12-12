//! The control path: HBA reset and handoff, port initialisation, link reset
//! (COMRESET / software reset), device identification and configuration,
//! error recovery and link power management.
//!
//! Every function here is `async` and yields only through
//! [`Sleep::sleep`], inside a labelled [`hw::wait`] or directly. The
//! sequences and timeouts are Linux's:
//!
//! | Here | Linux |
//! |------|-------|
//! | [`Controller::new`] | `ahci_save_initial_config()` (minus the `GHC.AE` write, see [`Controller::enable_ahci`]) |
//! | [`Controller::bios_handoff`] | AHCI 1.3.1 §10.6.3 (Linux has no AHCI BIOS/OS handoff code) |
//! | [`Controller::reset`] | `ahci_reset_controller()` + `ahci_restore_initial_config()` |
//! | [`Controller::enable_interrupts`] | `ahci_init_controller()` tail |
//! | [`IrqHandle::take_irq`] | `ahci_single_level_irq_intr()` + `ahci_port_intr()` (read and acknowledge) |
//! | [`Port::init`] | `ahci_port_init()` + `ahci_port_resume()` (`ahci_power_up`, `ahci_start_port`, `ahci_pmp_detach`) |
//! | [`Port::stop_engine`] / [`Port::start_engine`] | `ahci_stop_engine()` / `ahci_start_engine()` |
//! | [`Port::kick_engine`] | `ahci_kick_engine()` |
//! | [`Port::softreset`] | `ahci_do_softreset()` |
//! | [`Port::hardreset`] | `ahci_do_hardreset()` → `sata_link_hardreset()` → `sata_link_resume()` → `sata_link_debounce()`, `ata_wait_ready()` |
//! | [`Port::reset_link`] | `ata_eh_reset()`: the `ata_eh_reset_timeouts[]` escalation and cool-down |
//! | [`Port::exec_internal`] | `ata_exec_internal()` with `ata_internal_cmd_timeout()` |
//! | [`Port::identify`] | `ata_dev_read_id()` |
//! | [`Port::configure`] | `ata_dev_configure()`, `ata_dev_config_lba()`, `ata_dev_config_ncq()`, `ata_dev_config_fua()`, `ata_dev_set_mode()` |
//! | [`Recovery::analyze`] | `ahci_error_intr()` + `ata_eh_analyze_serror()` + `ata_eh_analyze_tf()` |
//! | [`Port::recover_ncq`] | `ahci_error_handler()` + `ata_eh_analyze_ncq_error()` / `ata_eh_read_log_10h()` |
//! | [`Port::recover_reset`] | `ata_eh_freeze_port()` + `ata_eh_reset()` + `ata_eh_thaw_port()` |
//! | [`Port::set_lpm`] | `ata_eh_set_lpm()` → `ahci_set_lpm()`, `sata_link_scr_lpm()`, `ahci_set_aggressive_devslp()` |

use core::time::Duration;
use hw::Hal;

use hw::time::{ms, s, us};
use hw::{Bits, Diag};
use hw::{
    Bound, ByteSource, DmaBuffer, DmaBytes, Fence, Field, Instant, Label, Mmio, PciConfig, PciKey,
    Sleep, Window, ignore, log, wait,
};

use crate::error::{Error, Fault, Invalid, Unsupported, Wait};
use crate::port::{ErrorSnapshot, Port, PortConfig, PortLayout, Segment, Slot};
use crate::quirks::{
    Board, DevQuirks, HardresetVariant, MAX_SEC_LIMIT, PciId, Quirks, board_for, dev_quirks, ich6,
    intel_pcs, mask_caps, port_map_fixup, remap, vendor,
};
use crate::regs::{
    Bohc, Cap, Cap2, Ghc, HOST_BOHC, HOST_CAP, HOST_CAP2, HOST_CTL, HOST_IRQ_STAT, HOST_PORTS_IMPL,
    HOST_VERSION, MAX_PORTS, PORT_CMD, PORT_CMD_ISSUE, PORT_DEVSLP, PORT_FIS_ADDR,
    PORT_FIS_ADDR_HI, PORT_IRQ_MASK, PORT_IRQ_STAT, PORT_LST_ADDR, PORT_LST_ADDR_HI, PORT_SCR_CTL,
    PORT_SCR_ERR, PORT_SCR_STAT, PORT_SIG, PortCmd, PortDevslp, PortIrq, SControl, SError, SStatus,
    VERSION_1_2, VERSION_1_3, port_offset,
};
use crate::wire::ata::{
    self, Command, NcqErrorLog, SECTOR_SIZE, features, log as ata_log, sata, xfer,
};
use crate::wire::cmd::{CmdHeaderFields, LINUX_MAX_PRDT};
use crate::wire::fis::{D2hFis, H2dFis};
use crate::wire::identify::{DeviceIdentity, IDENTIFY_SIZE, Identify};
use crate::wire::taskfile::{AtaError, DeviceClass, Ready, Status, Taskfile, control};

// ---------------------------------------------------------------------------
// Timeouts and retries
// ---------------------------------------------------------------------------

/// A SATA link debounce schedule (`sata_deb_timing_*[]`,
/// `libata-sata.c`): poll `SStatus.DET` every `interval`, require it to be
/// stable for `duration`, give up after `timeout`.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct DebounceTiming {
    /// Between `DET` samples.
    pub interval: Duration,
    /// How long `DET` must hold still.
    pub duration: Duration,
    /// Overall bound (also clamped by the reset deadline).
    pub timeout: Duration,
}

impl DebounceTiming {
    /// `sata_deb_timing_normal`: 5 ms, 100 ms, 2 s. Used unless the EH
    /// context says hotplugged.
    pub const NORMAL: Self = Self {
        interval: ms(5),
        duration: ms(100),
        timeout: s(2),
    };
    /// `sata_deb_timing_hotplug`: 25 ms, 500 ms, 2 s. Used after a
    /// hotplug event (`sata_ehc_deb_timing()`: `ATA_EHI_HOTPLUGGED`).
    pub const HOTPLUG: Self = Self {
        interval: ms(25),
        duration: ms(500),
        timeout: s(2),
    };
    /// `sata_deb_timing_long`: 100 ms, 2 s, 5 s. For links known to be
    /// slow to settle (not used by `ahci` itself).
    pub const LONG: Self = Self {
        interval: ms(100),
        duration: s(2),
        timeout: s(5),
    };
}

/// Which debounce schedule a link reset uses (`sata_ehc_deb_timing()`):
/// [`Timeouts::debounce`] or [`Timeouts::debounce_hotplug`].
#[derive(Debug, Clone, Copy, PartialEq, Eq, Default)]
pub enum Debounce {
    /// A cold probe or an error reset.
    #[default]
    Normal,
    /// After a hotplug event (`ATA_EHI_HOTPLUGGED`), as
    /// [`Recovery::Reset { hotplug: true }`](Recovery::Reset) and
    /// [`Recovery::LinkLost`] report.
    Hotplug,
}

impl Debounce {
    /// `Hotplug` if `hotplug`.
    #[must_use]
    pub const fn hotplug(hotplug: bool) -> Self {
        if hotplug { Self::Hotplug } else { Self::Normal }
    }
}

/// Every bounded wait and fixed delay the control path performs, with
/// Linux's values. A [`Bound`] is a limit polled every `poll`.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct Timeouts {
    /// `GHC.HR` to self-clear (`ahci_reset_controller()`: "Reset must
    /// complete within 1 second, or the hardware should be considered
    /// fried"), polled as `ata_wait_register(.., 10, 1000)` does.
    pub hba_reset: Bound,
    /// Between `GHC.AE` write attempts (`ahci_enable_ahci()`: `msleep(10)`).
    pub ahci_enable_retry: Duration,
    /// BIOS/OS handoff: how long the BIOS may take without setting `BB`
    /// (AHCI §10.6.3: 25 ms).
    pub handoff_initial: Bound,
    /// Handoff with `BB` set: "a minimum of 2 seconds" (AHCI §10.6.3).
    pub handoff_busy: Bound,
    /// `PxCMD.CR` to clear after `ST` (`ahci_stop_engine()`: "This could be
    /// as long as 500 msec"; `ata_wait_register(.., 1, 500)`).
    pub engine_stop: Bound,
    /// `PxCMD.FR` to clear after `FRE` (`ahci_stop_fis_rx()`: "spec says
    /// 500ms, give it 1000"; `ata_wait_register(.., 10, 1000)`).
    pub fis_rx_stop: Bound,
    /// `PxCMD.CLO` to clear (`ahci_kick_engine()`, 500 ms).
    pub clo: Bound,
    /// Between the two software reset FISes (`ahci_do_softreset()`: "spec
    /// says at least 5us, but be generous and sleep for 1ms").
    pub srst_gap: Duration,
    /// Poll interval for `PxCI` during the first SRST FIS
    /// (`ata_wait_register(.., 1, timeout)`; the limit is the reset's
    /// remaining budget).
    pub srst_poll: Duration,
    /// COMRESET assertion (`sata_link_hardreset()`: "AHCI-1.1 10.4.2 says at
    /// least 1 ms").
    pub comreset_hold: Duration,
    /// After clearing `DET`, before debouncing (`sata_link_resume()`: "Some
    /// PHYs react badly if SStatus is pounded immediately after resuming.
    /// Delay 200ms"). Skipped with `ATA_LFLAG_NO_DEBOUNCE_DELAY`.
    pub resume_delay: Duration,
    /// The debounce schedule of a cold or error reset
    /// (`sata_deb_timing_normal`).
    pub debounce: DebounceTiming,
    /// The debounce schedule after a hotplug event
    /// (`sata_deb_timing_hotplug`).
    pub debounce_hotplug: DebounceTiming,
    /// After a reset before the first status read (`ATA_WAIT_AFTER_RESET`,
    /// 150 ms).
    pub wait_after_reset: Duration,
    /// Between `PxTFD` reads while waiting for `BSY` to clear
    /// (`ata_wait_ready()`: `ata_msleep(ap, 50)`; the limit is the reset's
    /// remaining budget).
    pub ready_poll: Duration,
    /// Per-attempt reset budgets (`ata_eh_reset_timeouts[]`: "most drives
    /// spin up by 10sec", "> 99% ... before 20sec", "give > 30 secs of
    /// idleness for outlier devices", "and sweet one last chance"). One
    /// attempt per entry.
    pub reset_deadlines: [Duration; 4],
    /// Minimum spacing between reset attempts (`ATA_EH_RESET_COOL_DOWN`,
    /// 5 s).
    pub reset_cool_down: Duration,
    /// IDENTIFY DEVICE attempts (`ata_eh_identify_timeouts[]`: 5 s, 10 s,
    /// 30 s "for true idiots").
    pub identify: [Duration; 3],
    /// READ LOG EXT attempts (`ata_eh_revalidate_timeouts[]`: 15 s, 15 s).
    pub read_log: [Duration; 2],
    /// FLUSH CACHE attempts (`ata_eh_flush_timeouts[]`: 15 s, 15 s, 30 s).
    pub flush: [Duration; 3],
    /// SET FEATURES and other internal commands (`ata_eh_other_timeouts[]`:
    /// 5 s, 10 s).
    pub other: [Duration; 2],
    /// SET FEATURES - transfer mode (`ata_dev_set_xfermode()`: "On some
    /// disks, this command causes spin-up, so we need longer timeout",
    /// 15 s).
    pub set_xfermode: Duration,
    /// SET FEATURES - spin-up for PUIS drives (`SETFEATURES_SPINUP_TIMEOUT`,
    /// 30 s).
    pub spinup: Duration,
    /// Poll interval for an internal command's completion. Not from Linux
    /// (which is interrupt driven); a caller with interrupts wakes the
    /// sleeping future early.
    pub cmd_poll: Duration,
    /// After waking a link from a low-power state (`ahci_set_lpm()`,
    /// `sata_link_scr_lpm()`: "wait 10ms to be sure we've come out of LPM
    /// state").
    pub lpm_wake: Duration,
    /// Device Sleep idle timeout to program into `PxDEVSLP.DITO`
    /// (`devslp_idle_timeout` module parameter, 1000 ms).
    pub devslp_idle: Duration,
    /// The I/O command deadline the caller should apply (SCSI disk default
    /// `SD_TIMEOUT`, 30 s). The data path never waits; this is how long to
    /// give a command before taking an [`ErrorSnapshot`] and recovering.
    pub io: Duration,
}

impl Timeouts {
    /// The Linux values.
    pub const LINUX: Self = Self {
        hba_reset: Bound::new(s(1), ms(10)),
        ahci_enable_retry: ms(10),
        handoff_initial: Bound::new(ms(25), ms(1)),
        handoff_busy: Bound::new(s(2), ms(1)),
        engine_stop: Bound::new(ms(500), ms(1)),
        fis_rx_stop: Bound::new(s(1), ms(10)),
        clo: Bound::new(ms(500), ms(1)),
        srst_gap: ms(1),
        srst_poll: ms(1),
        comreset_hold: ms(1),
        resume_delay: ms(200),
        debounce: DebounceTiming::NORMAL,
        debounce_hotplug: DebounceTiming::HOTPLUG,
        wait_after_reset: ms(150),
        ready_poll: ms(50),
        reset_deadlines: [s(10), s(10), s(35), s(5)],
        reset_cool_down: s(5),
        identify: [s(5), s(10), s(30)],
        read_log: [s(15), s(15)],
        flush: [s(15), s(15), s(30)],
        other: [s(5), s(10)],
        set_xfermode: s(15),
        spinup: s(30),
        cmd_poll: us(100),
        lpm_wake: ms(10),
        devslp_idle: s(1),
        io: s(30),
    };

    /// The debounce schedule for `which`.
    #[must_use]
    pub const fn debounce_for(&self, which: Debounce) -> DebounceTiming {
        match which {
            Debounce::Normal => self.debounce,
            Debounce::Hotplug => self.debounce_hotplug,
        }
    }
}

/// How many times the control path tries what Linux tries more than once
/// (D8.2). Bounded by time elsewhere: command and reset attempts are one
/// per [`Timeouts`] entry.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct Retries {
    /// `GHC.AE` writes (`ahci_enable_ahci()`: "Some controllers need
    /// AHCI_EN to be written multiple times. Try a few times before giving
    /// up and complaining", 5).
    pub ahci_enable: u8,
    /// `SControl` writes in `sata_link_resume()` ("Writes to SControl
    /// sometimes get ignored under certain controllers (ata_piix SIDPR).
    /// Make sure DET actually is cleared", 5).
    pub link_resume: u8,
}

impl Retries {
    /// The Linux values.
    pub const LINUX: Self = Self {
        ahci_enable: 5,
        link_resume: 5,
    };
}

/// Steps whose failure Linux ignores, for [`hw::ignore`].
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
enum Step {
    /// `ahci_port_init()`: "failed to stop engine" is only a warning.
    InitStopEngine,
    /// `ahci_port_init()`: "failed stop FIS RX" is only a warning.
    InitStopFisRx,
    /// `ahci_do_softreset()`: "failed to reset engine" is only a warning.
    SoftresetKick,
    /// `ahci_post_internal_cmd()` / `ahci_exec_polled_cmd()`:
    /// `ahci_kick_engine()`'s result is not checked.
    KickAfterCommand,
    /// `ahci_set_aggressive_devslp()`: "failed to enable/disable DEVSLP"
    /// is only a warning.
    DevslpFeature,
}

impl Label for Step {
    const DEVICE: &'static str = crate::DEVICE;
    fn name(&self) -> &'static str {
        match self {
            Step::InitStopEngine => "InitStopEngine",
            Step::InitStopFisRx => "InitStopFisRx",
            Step::SoftresetKick => "SoftresetKick",
            Step::KickAfterCommand => "KickAfterCommand",
            Step::DevslpFeature => "DevslpFeature",
        }
    }
}

// ---------------------------------------------------------------------------
// Controller
// ---------------------------------------------------------------------------

/// Caller-supplied configuration.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct Config {
    /// HBA quirks (`hpriv->flags`), from [`crate::quirks::board_for`].
    pub quirks: Quirks,
    /// The wait bounds and fixed delays (tests shorten them).
    pub timeouts: Timeouts,
    /// The retry counts.
    pub retries: Retries,
    /// `hpriv->mask_port_map`: ports to use, 0 meaning all implemented.
    pub mask_port_map: u32,
    /// `hpriv->saved_port_map` set by the platform: a port map to force
    /// instead of `PI`, 0 for none (`ahci_pci_save_initial_config()` sets
    /// it to 1 for the JMB361).
    pub force_port_map: u32,
    /// `ATA_LFLAG_NO_DEBOUNCE_DELAY`.
    pub no_debounce_delay: bool,
    /// `ATA_FLAG_NO_DIPM`.
    pub no_dipm: bool,
    /// Which hardreset the board needs.
    pub hardreset: HardresetVariant,
    /// `MV_PATA`: the Marvell PATA port whose `PxIE`/`PxIS`
    /// [`Controller::reset`] masks and clears
    /// (`ahci_pci_init_controller()`), from
    /// [`port_map_fixup`].
    pub mv_pata_port: Option<u8>,
}

impl Config {
    /// Linux's defaults for `quirks` alone.
    #[must_use]
    pub const fn new(quirks: Quirks) -> Self {
        Self {
            quirks,
            timeouts: Timeouts::LINUX,
            retries: Retries::LINUX,
            mask_port_map: 0,
            force_port_map: 0,
            no_debounce_delay: false,
            no_dipm: false,
            hardreset: HardresetVariant::Standard,
            mv_pata_port: None,
        }
    }
    /// Linux's defaults for a board from the PCI table.
    #[must_use]
    pub const fn for_board(board: &Board) -> Self {
        Self {
            quirks: board.quirks,
            no_debounce_delay: board.no_debounce_delay,
            no_dipm: board.no_dipm,
            hardreset: board.hardreset,
            ..Self::new(board.quirks)
        }
    }
    /// Linux's defaults for a PCI function: the board `ahci_pci_tbl[]`
    /// binds it to ([`board_for`]: id, class, subsystem and revision), or
    /// `None` if Linux's `ahci` would not bind. Read the key with
    /// [`PciKey::read_from`].
    ///
    /// The port map adjustments of `ahci_pci_save_initial_config()` are
    /// applied here ([`port_map_fixup`]): the JMB361's single port, the
    /// Marvell PATA port masked out.
    #[must_use]
    pub fn for_pci(key: PciKey) -> Option<Self> {
        board_for(key).map(|b| {
            // linux: ahci_pci_save_initial_config(): JMB361 "has only one
            // port"; MV_PATA "Disabling your PATA port".
            let f = port_map_fixup(key.id, b.quirks);
            Self {
                force_port_map: f.force,
                mask_port_map: f.mask,
                mv_pata_port: f.mv_pata_port,
                ..Self::for_board(&b)
            }
        })
    }

    /// [`for_pci`](Self::for_pci) for the function behind `pci`, with the
    /// binding decisions that need more than the key: an ICH6 whose `MAP`
    /// register says combined mode is left to `ata_piix` (`None`).
    // linux: ahci_init_one(): "controller is in combined mode, can't
    // enable AHCI mode"
    pub fn for_pci_function<C: PciConfig + ?Sized>(pci: &C) -> Option<Self> {
        let key = PciKey::read_from(pci);
        if ich6::combined_mode(key.id, pci.read8(ich6::ICH_MAP)) {
            return None;
        }
        Self::for_pci(key)
    }
}

/// What the HBA reveals about the platform beyond [`Config`]
/// ([`Controller::detect`]); the configuration stays as given.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Default)]
pub struct Detected {
    /// NVMe devices Intel RST remaps behind the ABAR
    /// (`hpriv->remapped_nvme`).
    pub remapped_nvme: u8,
}

impl Detected {
    /// Linux's `AHCI_HFLAG_NO_MSI` consequence: with remapped devices
    /// the legacy interrupt is shared, so do not use MSI.
    #[must_use]
    pub const fn no_msi(&self) -> bool {
        self.remapped_nvme != 0
    }
}

/// What a BIOS/OS handoff found (AHCI 1.3.1 §10.6.3).
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum Handoff {
    /// `CAP2.BOH` is clear: no handoff protocol.
    NotSupported,
    /// `BOHC.BOS` was already clear: the OS owns the HBA.
    AlreadyOwned,
    /// The BIOS released the semaphore within the initial 25 ms.
    Released,
    /// The BIOS set `BB` and released within the 2 s busy window.
    ReleasedAfterBusy,
}

/// The HBA: generic host control registers and the capability picture
/// the quirks leave.
///
/// See the [crate docs](crate) for the ownership and concurrency contract.
pub struct Controller<M: Mmio> {
    mmio: M,
    cfg: Config,
    cap: Cap,
    cap2: Cap2,
    vs: u32,
    port_map: u32,
    saved_cap: Cap,
    saved_cap2: Cap2,
    saved_port_map: u32,
    saved_port_cmd: [u32; MAX_PORTS],
    nr_ports: u8,
}

impl<M: Mmio> Controller<M> {
    /// Attach: read `CAP`, `VS`, `CAP2`, `PI` and each port's `PxCMD`
    /// capability bits, apply the quirks (`ahci_save_initial_config()`,
    /// [`CAP_MASKS`](crate::quirks::CAP_MASKS)), settle the port map; write
    /// nothing.
    ///
    /// Linux writes `GHC.AE` before reading `CAP`; this constructor does
    /// not, so that it changes nothing. `CAP`/`PI` are read-only and valid
    /// regardless of `AE` on every HBA Linux supports; call
    /// [`reset`](Self::reset) (or [`enable_ahci`](Self::enable_ahci)) next.
    pub fn new(mmio: M, cfg: Config) -> Result<Self, Error> {
        let ghc: Ghc = mmio.read(HOST_CTL);
        if ghc.raw() == u32::MAX {
            return Err(Error::Gone);
        }
        let saved_cap: Cap = mmio.read(HOST_CAP);
        let vs = mmio.read(HOST_VERSION);
        // "CAP2 register is only defined for AHCI 1.2 and later"
        let saved_cap2: Cap2 = if vs >= VERSION_1_2 {
            mmio.read(HOST_CAP2)
        } else {
            Cap2(0)
        };
        let (cap, cap2) = mask_caps(saved_cap, saved_cap2, cfg.quirks);

        // "Override the HBA ports mapping if the platform needs it"
        let pi = mmio.read(HOST_PORTS_IMPL);
        let mut port_map = pi;
        let mut saved_port_map = pi;
        if cfg.force_port_map != 0 && pi != cfg.force_port_map {
            port_map = cfg.force_port_map;
            saved_port_map = cfg.force_port_map;
        }
        if cfg.mask_port_map != 0 {
            port_map &= cfg.mask_port_map;
        }
        // "cross check port_map and cap.n_ports"
        if port_map != 0 && port_map.count_ones() > cap.nr_ports() {
            port_map = 0;
        }
        // "fabricate port_map from cap.nr_ports for < AHCI 1.3"
        if port_map == 0 && vs < VERSION_1_3 {
            port_map = u32::low_mask(cap.nr_ports());
            saved_port_map = port_map;
        }
        // "Preserve the ports capabilities defined by the platform."
        let mut saved_port_cmd = [0u32; MAX_PORTS];
        for (i, saved) in saved_port_cmd.iter_mut().enumerate() {
            if port_map & (1 << i) != 0 {
                *saved =
                    mmio.read(PORT_CMD.at(i, crate::regs::PORT_STRIDE)).raw() & PortCmd::CAP_MASK;
            }
        }
        // ahci_init_one(): "CAP.NP sometimes indicate the index of the last
        // enabled port, at other times, that of the last possible port"
        let nr_ports = cap.nr_ports().max(32 - port_map.leading_zeros()) as u8;
        Ok(Self {
            mmio,
            cfg,
            cap,
            cap2,
            vs,
            port_map,
            saved_cap,
            saved_cap2,
            saved_port_map,
            saved_port_cmd,
            nr_ports,
        })
    }

    /// `CAP` as the driver uses it (after quirks).
    #[must_use]
    pub const fn cap(&self) -> Cap {
        self.cap
    }
    /// `CAP2` after quirks (zero before AHCI 1.2).
    #[must_use]
    pub const fn cap2(&self) -> Cap2 {
        self.cap2
    }
    /// `VS`.
    #[must_use]
    pub const fn version(&self) -> u32 {
        self.vs
    }
    /// Ports the driver will use (`hpriv->port_map`).
    #[must_use]
    pub const fn port_map(&self) -> u32 {
        self.port_map
    }
    /// Number of port slots to consider (`host->n_ports`); not every one is
    /// in the port map.
    #[must_use]
    pub const fn nr_ports(&self) -> u8 {
        self.nr_ports
    }
    /// Is port `n` implemented and not masked?
    #[must_use]
    pub const fn has_port(&self, n: u8) -> bool {
        (n as usize) < MAX_PORTS && self.port_map & (1 << n) != 0
    }
    /// The implemented ports, ascending.
    pub fn ports(&self) -> impl Iterator<Item = u8> + '_ {
        (0..MAX_PORTS as u8).filter(move |n| self.has_port(*n))
    }
    /// The quirks in effect.
    #[must_use]
    pub const fn quirks(&self) -> Quirks {
        self.cfg.quirks
    }
    /// The configuration.
    #[must_use]
    pub const fn config(&self) -> &Config {
        &self.cfg
    }
    /// The wait bounds in use.
    #[must_use]
    pub const fn timeouts(&self) -> &Timeouts {
        &self.cfg.timeouts
    }
    /// The register region (ABAR).
    pub fn mmio(&self) -> &M {
        &self.mmio
    }
    /// Port `n`'s register block (address it with the `PORT_*` constants).
    pub fn port_regs(&self, n: u8) -> Window<&M> {
        Window::new(&self.mmio, port_offset(n as usize))
    }
    /// Command slots per port (`CAP.NCS + 1`).
    #[must_use]
    pub fn nr_cmd_slots(&self) -> u32 {
        self.cap.nr_cmd_slots()
    }
    /// Does the HBA (after quirks) do 64-bit DMA?
    #[must_use]
    pub fn dma_64bit(&self) -> bool {
        self.cap.is_set(Cap::S64A)
    }

    /// What [`Port::new`] needs for port `n`, with Linux's 168 PRDT entries
    /// per command table.
    pub fn port_config(&self, n: u8) -> Result<PortConfig, Invalid> {
        self.port_config_with(n, LINUX_MAX_PRDT as u16)
    }

    /// [`port_config`](Self::port_config) with a chosen PRDT size.
    pub fn port_config_with(&self, n: u8, prdt_entries: u16) -> Result<PortConfig, Invalid> {
        if !self.has_port(n) {
            return Err(Invalid::PortNotImplemented(n));
        }
        Ok(PortConfig {
            port: n,
            s64a: self.cap.is_set(Cap::S64A),
            sss: self.cap.is_set(Cap::SSS),
            clo: self.cap.is_set(Cap::SCLO),
            ncq: self.cap.is_set(Cap::SNCQ),
            alpm: self.cap.is_set(Cap::SALP),
            partial: self.cap.is_set(Cap::PSC),
            slumber: self.cap.is_set(Cap::SSC),
            devslp: self.cap2.is_set(Cap2::SDS) && self.cap2.is_set(Cap2::SADM),
            quirks: self.cfg.quirks,
            no_debounce_delay: self.cfg.no_debounce_delay,
            no_dipm: self.cfg.no_dipm,
            hardreset: self.cfg.hardreset,
            timeouts: self.cfg.timeouts,
            retries: self.cfg.retries,
            layout: PortLayout::new(self.cap.nr_cmd_slots(), prdt_entries)?,
        })
    }

    /// Has the HBA vanished (`GHC` reads all ones)?
    #[must_use]
    pub fn is_gone(&self) -> bool {
        self.mmio.read(HOST_CTL).raw() == u32::MAX
    }

    /// `ahci_enable_ahci()`: set `GHC.AE`, up to [`Retries::ahci_enable`]
    /// times [`Timeouts::ahci_enable_retry`] apart ("Some controllers need
    /// AHCI_EN to be written multiple times").
    pub async fn enable_ahci<H: Sleep + Diag>(&self, hal: &H) -> Result<(), Error> {
        let mut ghc: Ghc = self.mmio.read(HOST_CTL);
        if ghc.is_set(Ghc::AE) {
            return Ok(());
        }
        for _ in 0..self.cfg.retries.ahci_enable {
            ghc = ghc.with(Ghc::AE, 1);
            self.mmio.write(HOST_CTL, ghc);
            ghc = self.mmio.read(HOST_CTL); // flush && sanity check
            if ghc.is_set(Ghc::AE) {
                return Ok(());
            }
            hal.sleep(self.cfg.timeouts.ahci_enable_retry).await;
        }
        Err(Fault::AhciEnable { ghc: ghc.raw() }.into())
    }

    /// BIOS/OS handoff (AHCI 1.3.1 §10.6.3): set `BOHC.OOS`, wait for the
    /// BIOS to clear `BOS` (25 ms, or 2 s if it sets `BB`), then clear
    /// `OOC`. Linux's `ahci` has no equivalent; this is the spec procedure.
    pub async fn bios_handoff<H: Sleep + Diag>(&self, hal: &H) -> Result<Handoff, Error> {
        if !self.cap2.is_set(Cap2::BOH) {
            return Ok(Handoff::NotSupported);
        }
        let bohc: Bohc = self.mmio.read(HOST_BOHC);
        if !bohc.is_set(Bohc::BOS) {
            return Ok(Handoff::AlreadyOwned);
        }
        self.mmio.write(HOST_BOHC, bohc.with(Bohc::OOS, 1));
        let t = &self.cfg.timeouts;
        let initial = wait::bit(
            hal,
            Wait::BiosRelease,
            &self.mmio,
            HOST_BOHC,
            Bohc::BOS,
            false,
            t.handoff_initial,
        )
        .await;
        let released = match initial {
            Ok(_) => Handoff::Released,
            Err(wait::Waited::Gone { .. }) => return Err(Error::Gone),
            Err(wait::Waited::TimedOut { .. }) => {
                let b: Bohc = self.mmio.read(HOST_BOHC);
                if !b.is_set(Bohc::BB) {
                    return Err(Fault::Handoff { bohc: b.raw() }.into());
                }
                wait::bit(
                    hal,
                    Wait::BiosHandoff,
                    &self.mmio,
                    HOST_BOHC,
                    Bohc::BOS,
                    false,
                    t.handoff_busy,
                )
                .await?;
                Handoff::ReleasedAfterBusy
            }
        };
        // Acknowledge the ownership change (OOC is RW1C).
        let b: Bohc = self.mmio.read(HOST_BOHC);
        if b.is_set(Bohc::OOC) {
            self.mmio
                .write(HOST_BOHC, Bohc(0).with(Bohc::OOC, 1).with(Bohc::OOS, 1));
        }
        log!(hal, Info, "BIOS/OS handoff: {:?}", released);
        Ok(released)
    }

    /// `ahci_reset_controller()`: enable AHCI mode, set `GHC.HR`, wait up to
    /// 1 s for it to clear, re-enable AHCI mode, write the saved `CAP`,
    /// `CAP2`, `PI` and per-port capability bits back
    /// (`ahci_restore_initial_config()`, skipped with `NO_WRITE_TO_RO`),
    /// then quiet a Marvell PATA port (`MV_PATA`,
    /// `ahci_pci_init_controller()`). Follow with
    /// [`init_pci`](Self::init_pci) for the configuration-space half of
    /// `ahci_pci_reset_controller()`.
    pub async fn reset<H: Sleep + Diag>(&self, hal: &H) -> Result<(), Error> {
        self.enable_ahci(hal).await?;
        let ghc: Ghc = self.mmio.read(HOST_CTL);
        if !ghc.is_set(Ghc::HR) {
            self.mmio.write(HOST_CTL, ghc.with(Ghc::HR, 1));
            let _ = self.mmio.read(HOST_CTL); // flush
        }
        let t = &self.cfg.timeouts;
        wait::bit(
            hal,
            Wait::HbaReset,
            &self.mmio,
            HOST_CTL,
            Ghc::HR,
            false,
            t.hba_reset,
        )
        .await?;
        self.enable_ahci(hal).await?;
        if !self.cfg.quirks.contains(Quirks::NO_WRITE_TO_RO) {
            self.restore_initial_config();
        }
        self.quiet_mv_pata_port();
        log!(
            hal,
            Info,
            "HBA reset; AHCI {}.{:x}, {} ports (map {:#x}), {} slots, cap {:#x} cap2 {:#x}, quirks {:?}",
            self.vs >> 16,
            self.vs & 0xffff,
            self.port_map.count_ones(),
            self.port_map,
            self.cap.nr_cmd_slots(),
            self.cap.raw(),
            self.cap2.raw(),
            self.cfg.quirks
        );
        Ok(())
    }

    /// `ahci_restore_initial_config()`: "Some registers might be cleared on
    /// reset. Restore initial values."
    pub fn restore_initial_config(&self) {
        self.mmio.write(HOST_CAP, self.saved_cap);
        if self.saved_cap2.raw() != 0 {
            self.mmio.write(HOST_CAP2, self.saved_cap2);
        }
        self.mmio.write(HOST_PORTS_IMPL, self.saved_port_map);
        let _ = self.mmio.read(HOST_PORTS_IMPL); // flush
        for i in 0..MAX_PORTS {
            if self.port_map & (1 << i) != 0 {
                self.mmio.write(
                    PORT_CMD.at(i, crate::regs::PORT_STRIDE),
                    PortCmd(self.saved_port_cmd[i]),
                );
            }
        }
    }

    /// `MV_PATA`: the Marvell PATA port is outside the port map but still
    /// raises interrupts; mask them and clear what is pending
    /// ([`Config::mv_pata_port`]).
    // linux: ahci_pci_init_controller()
    fn quiet_mv_pata_port(&self) {
        let Some(n) = self.cfg.mv_pata_port else {
            return;
        };
        let regs = Window::new(&self.mmio, port_offset(usize::from(n)));
        regs.write(PORT_IRQ_MASK, PortIrq(0));
        let st: PortIrq = regs.read(PORT_IRQ_STAT);
        // All ones is an HBA that left the bus: nothing to acknowledge.
        if st.raw() != 0 && st.raw() != u32::MAX {
            regs.write(PORT_IRQ_STAT, st);
        }
    }

    /// `ahci_pci_reset_controller()`'s configuration-space half, after
    /// [`reset`](Self::reset): with `INTEL_PCS_QUIRK`, make sure the PCS
    /// register (`PCS_6`) enables every port in the port map
    /// ([`intel_pcs::fixup`]). Returns whether it wrote; a register
    /// reading all ones is a function that left the bus (`Gone`, nothing
    /// written).
    // linux: ahci_intel_pcs_quirk(): "If platform firmware failed to
    // enable ports, try to enable them here."
    pub fn init_pci<C: PciConfig + ?Sized>(&self, pci: &C) -> Result<bool, Error> {
        if !self.cfg.quirks.contains(Quirks::INTEL_PCS_QUIRK) {
            return Ok(false);
        }
        let pcs = pci.read16(intel_pcs::PCS_6);
        if pcs == u16::MAX {
            return Err(Error::Gone);
        }
        match intel_pcs::fixup(pcs, self.port_map) {
            Some(v) => {
                pci.write16(intel_pcs::PCS_6, v);
                Ok(true)
            }
            None => Ok(false),
        }
    }

    /// `ahci_remap_check()`: how many NVMe devices Intel RST mode hides
    /// behind this ABAR, for an HBA `id` whose ABAR is BAR `bar` of
    /// `bar_len` bytes. Linux then sets `NO_MSI` ("share the legacy
    /// interrupt across ahci and remapped devices"): a nonzero result
    /// tells the caller to use INTx ([`Detected::no_msi`]); the
    /// configuration is not changed.
    // linux: ahci_remap_check()
    #[must_use]
    pub fn detect(&self, id: PciId, bar: u8, bar_len: usize) -> Detected {
        let none = Detected { remapped_nvme: 0 };
        if id.vendor != vendor::INTEL
            || bar_len < remap::MIN_BAR_LEN
            || bar != crate::quirks::bar::STANDARD
        {
            return none;
        }
        let vscap = self.mmio.read32(remap::AHCI_VSCAP);
        if vscap == u32::MAX || vscap & 1 == 0 {
            return none;
        }
        // Linux reads REMAP_CAP as a quadword; only bits 0..3 matter.
        let cap = self.mmio.read32(remap::AHCI_REMAP_CAP);
        if cap == u32::MAX {
            return none;
        }
        let remapped_nvme = (0..remap::AHCI_MAX_REMAP)
            .filter(|&i| {
                cap & (1 << i) != 0
                    && self.mmio.read32(remap::dcc(i)) == remap::CLASS_STORAGE_EXPRESS
            })
            .count() as u8;
        Detected { remapped_nvme }
    }

    /// `GHC.IE = 1` (`ahci_init_controller()` tail).
    pub fn enable_interrupts(&self) {
        self.mmio.modify(HOST_CTL, |g| g.with(Ghc::IE, 1));
        let _ = self.mmio.read(HOST_CTL);
    }
    /// `GHC.IE = 0`.
    pub fn disable_interrupts(&self) {
        self.mmio.modify(HOST_CTL, |g| g.without(Ghc::IE));
    }
    /// `IS`: one bit per port with a pending interrupt. A peek: it
    /// acknowledges nothing ([`IrqHandle::take_irq`] does).
    #[must_use]
    pub fn irq_status(&self) -> u32 {
        self.mmio.read(HOST_IRQ_STAT)
    }

    /// The interrupt context's handle: the ABAR and the port map, nothing
    /// else, so it can live in an interrupt handler while a long control
    /// operation holds the controller and the ports.
    pub fn irq_handle(&self) -> IrqHandle<M>
    where
        M: Clone,
    {
        IrqHandle {
            mmio: self.mmio.clone(),
            port_map: self.port_map,
        }
    }
}

// ---------------------------------------------------------------------------
// Interrupts
// ---------------------------------------------------------------------------

/// The interrupt context (D5.2): reads and acknowledges the HBA's cause
/// registers and returns them as a plain value. It holds no driver state,
/// takes no `hal` and so cannot log or wait.
#[derive(Debug, Clone)]
pub struct IrqHandle<M> {
    mmio: M,
    port_map: u32,
}

/// One interrupt's worth of causes, taken by [`IrqHandle::take_irq`]: which
/// ports interrupted and each one's `PxIS`, already acknowledged.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct Irq {
    /// `IS & port_map`: the ports whose `PxIS` was read.
    pub ports: u32,
    /// `IS` read all ones: the HBA has left the bus. Nothing was
    /// acknowledged.
    pub gone: bool,
    status: [PortIrq; MAX_PORTS],
}

impl Irq {
    /// Nothing pending (Linux `IRQ_NONE`).
    pub const NONE: Self = Self {
        ports: 0,
        gone: false,
        status: [PortIrq(0); MAX_PORTS],
    };

    /// Port `n`'s acknowledged `PxIS` (zero if it did not interrupt). Hand
    /// it to that port's owner: [`Port::on_irq`].
    #[inline]
    #[must_use]
    pub const fn port(&self, n: u8) -> PortIrq {
        if (n as usize) < MAX_PORTS {
            self.status[n as usize]
        } else {
            PortIrq(0)
        }
    }

    /// Did anything interrupt?
    #[inline]
    #[must_use]
    pub const fn is_empty(&self) -> bool {
        self.ports == 0 && !self.gone
    }
}

impl<M: Mmio> IrqHandle<M> {
    /// `ahci_single_level_irq_intr()`: read `IS`, then for each implemented
    /// port with its bit set read `PxIS` and write it back (RW1C,
    /// `ahci_port_intr()`), then clear `IS` with the unmasked value ("it
    /// should be cleared after all the port events are cleared; otherwise,
    /// it will raise a spurious interrupt after each valid one", and "use
    /// the unmasked value to clear interrupt as spurious pending event on a
    /// dummy port might cause screaming IRQ").
    #[inline]
    pub fn take_irq(&self) -> Irq {
        let is: u32 = self.mmio.read(HOST_IRQ_STAT);
        if is == 0 {
            return Irq::NONE;
        }
        if is == u32::MAX {
            return Irq {
                gone: true,
                ..Irq::NONE
            };
        }
        let mut irq = Irq {
            ports: is & self.port_map,
            ..Irq::NONE
        };
        for n in hw::tags::Drain::of(irq.ports) {
            let regs = Window::new(&self.mmio, port_offset(n as usize));
            let st: PortIrq = regs.read(PORT_IRQ_STAT);
            regs.write(PORT_IRQ_STAT, st);
            irq.status[n as usize] = st;
        }
        self.mmio.write(HOST_IRQ_STAT, is);
        irq
    }

    /// The port map the handle dispatches over.
    #[must_use]
    pub const fn port_map(&self) -> u32 {
        self.port_map
    }
}

// ---------------------------------------------------------------------------
// Port: engine, FIS receive, power
// ---------------------------------------------------------------------------

/// Outcome of a link reset with recovery semantics.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct ResetOutcome {
    /// What answered the reset (`None` if the link is offline).
    pub class: DeviceClass,
    /// Slots that were in flight and are gone (the caller fails or
    /// retries them).
    pub aborted: u32,
}

/// Outcome of NCQ error recovery.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct NcqRecovery {
    /// The slot the device aborted (`ata_eh_analyze_ncq_error()`: "we've
    /// got the perpetrator, condemn it").
    pub failed: Slot,
    /// Its result task file from the log (status, error, LBA).
    pub tf: Taskfile,
    /// Every slot that was in flight (all are gone from the HBA now).
    pub aborted: u32,
    /// `aborted` minus `failed`: commands to retry ("all other failed
    /// commands for our link should be retried").
    pub retry: u32,
}

impl<M: Mmio, D: DmaBuffer> Port<M, D> {
    fn t(&self) -> &Timeouts {
        &self.config().timeouts
    }

    /// `ahci_port_init()` + `ahci_port_resume()`: make sure the port is not
    /// active (stop the engine and FIS receive), clear `PxSERR`, `PxIS` and
    /// the `IS` bit, power up (`SUD` if staggered spin-up, `ICC` active),
    /// program the command list and FIS addresses, enable FIS receive, start
    /// the engine (unless `DELAY_ENGINE`), clear `PMA`. Leaves the port
    /// frozen (`PxIE = 0`), as Linux does until the IRQ handler is
    /// registered; [`thaw`](Port::thaw) when ready.
    pub async fn init<H: Sleep + Diag>(&mut self, hal: &H) -> Result<(), Error> {
        match self.stop_engine(hal).await {
            Err(Error::Gone) => return Err(Error::Gone),
            r => ignore(hal, Step::InitStopEngine, r),
        }
        let r = self.stop_fis_rx(hal).await;
        ignore(hal, Step::InitStopFisRx, r);
        self.clear_pending_irq();
        // ahci_port_resume()
        self.power_up();
        self.start_fis_rx();
        if !self.config().quirks.contains(Quirks::DELAY_ENGINE) {
            self.start_engine();
        }
        // ahci_pmp_detach(): no port multiplier support here.
        self.regs().modify(PORT_CMD, |c| c.without(PortCmd::PMA));
        let mask = self.intr_mask().masked(PortIrq(!(1 << 23)));
        self.set_intr_mask(mask);
        self.set_frozen(true);
        Ok(())
    }

    /// `ahci_stop_engine()`: clear `PxCMD.ST` and wait up to 500 ms for `CR`
    /// to clear. A stopped engine drops every issued command (`PxCI` and
    /// `PxSACT` are cleared, AHCI §3.3.14), so the in-flight bookkeeping is
    /// flushed and the mask of what was in flight returned.
    pub async fn stop_engine<H: Sleep + Diag>(&mut self, hal: &H) -> Result<u32, Error> {
        // WAKE_BEFORE_STOP: "stopping a port's DMA engine while the port is
        // in ALPM state (partial or slumber) results in failures on subsequent
        // DMA engine starts. ... put the port back in active state before
        // stopping".
        if self.config().quirks.contains(Quirks::WAKE_BEFORE_STOP)
            && self.lpm_policy > LpmPolicy::MaxPower
        {
            self.wake_link(hal).await;
        }
        let cmd: PortCmd = self.regs().read(PORT_CMD);
        if cmd.raw() == u32::MAX {
            // "AHCI controller unavailable!"
            return Err(Error::Gone);
        }
        let aborted = self.abort_all();
        self.set_running(false);
        // "check if the HBA is idle"
        if !cmd.is_set(PortCmd::ST) && !cmd.is_set(PortCmd::CR) {
            return Ok(aborted);
        }
        self.regs().write(PORT_CMD, cmd.without(PortCmd::ST));
        let bound = self.t().engine_stop;
        wait::bit(
            hal,
            Wait::EngineStop,
            &self.regs(),
            PORT_CMD,
            PortCmd::CR,
            false,
            bound,
        )
        .await?;
        Ok(aborted)
    }

    /// `ahci_start_engine()`: set `PxCMD.ST`, read back.
    pub fn start_engine(&mut self) {
        let regs = self.regs();
        regs.modify(PORT_CMD, |c| c.with(PortCmd::ST, 1));
        let _ = regs.read(PORT_CMD);
        self.set_running(true);
    }

    /// `ahci_start_fis_rx()`: program `PxCLB(U)`/`PxFB(U)` and set `FRE`.
    /// "On HBAs that only support 32-bit addressing PxCLBU is read only
    /// '0'. When applying the AHCI_HFLAG_32BIT_ONLY quirk, PxCLBU is RW,
    /// and the reset value is Implementation Specific, so we need to clear
    /// it to 0."
    pub fn start_fis_rx(&mut self) {
        let clb = self.cmd_list_addr().0;
        let fb = self.rx_fis_addr().0;
        let s64a = self.config().s64a;
        let bit32 = self.config().quirks.contains(Quirks::BIT32_ONLY);
        let regs = self.regs();
        if s64a {
            regs.write(PORT_LST_ADDR_HI, (clb >> 32) as u32);
        } else if bit32 {
            regs.write(PORT_LST_ADDR_HI, 0);
        }
        regs.write(PORT_LST_ADDR, clb as u32);
        if s64a {
            regs.write(PORT_FIS_ADDR_HI, (fb >> 32) as u32);
        } else if bit32 {
            regs.write(PORT_FIS_ADDR_HI, 0);
        }
        regs.write(PORT_FIS_ADDR, fb as u32);
        regs.modify(PORT_CMD, |c| c.with(PortCmd::FRE, 1));
        let _ = regs.read(PORT_CMD);
    }

    /// `ahci_stop_fis_rx()`: clear `FRE`, wait up to 1 s for `FR`.
    pub async fn stop_fis_rx<H: Sleep + Diag>(&mut self, hal: &H) -> Result<(), Error> {
        self.regs().modify(PORT_CMD, |c| c.without(PortCmd::FRE));
        let bound = self.t().fis_rx_stop;
        wait::bit(
            hal,
            Wait::FisRxStop,
            &self.regs(),
            PORT_CMD,
            PortCmd::FR,
            false,
            bound,
        )
        .await?;
        Ok(())
    }

    /// `ahci_power_up()`: spin the device up (`SUD`) if the HBA does
    /// staggered spin-up, then `ICC = active`.
    pub fn power_up(&self) {
        let regs = self.regs();
        let mut cmd: PortCmd = regs.read(PORT_CMD);
        cmd = cmd.without(PortCmd::ICC);
        if self.config().sss {
            cmd = cmd.with(PortCmd::SUD, 1);
            regs.write(PORT_CMD, cmd);
        }
        regs.write(PORT_CMD, cmd.with(PortCmd::ICC, PortCmd::ICC_ACTIVE));
    }

    /// `ahci_power_down()`: only with staggered spin-up: `PxSCTL.DET = 0`,
    /// then clear `SUD` ("put device into listen mode").
    pub fn power_down(&self) {
        if !self.config().sss {
            return;
        }
        let regs = self.regs();
        regs.modify(PORT_SCR_CTL, |s| s.without(SControl::DET));
        regs.modify(PORT_CMD, |c| c.without(PortCmd::ICC).without(PortCmd::SUD));
    }

    /// `ahci_port_clear_pending_irq()`: clear `PxSERR`, `PxIS` and this
    /// port's `IS` bit.
    pub fn clear_pending_irq(&self) {
        let regs = self.regs();
        let serr: SError = regs.read(PORT_SCR_ERR);
        regs.write(PORT_SCR_ERR, serr);
        let irq: PortIrq = regs.read(PORT_IRQ_STAT);
        if irq.raw() != 0 {
            regs.write(PORT_IRQ_STAT, irq);
        }
        self.mmio().write(HOST_IRQ_STAT, 1u32 << self.number());
    }

    /// `ahci_kick_engine()`: stop the engine; if the device shows `BSY` or
    /// `DRQ`, issue Command List Override (if `CAP.SCLO`) and wait for it;
    /// restart the engine. Returns whether CLO was performed. Commands in
    /// flight are gone either way.
    pub async fn kick_engine<H: Sleep + Diag>(&mut self, hal: &H) -> Result<bool, Error> {
        let status = Status(self.tfd().status());
        if let Err(e) = self.stop_engine(hal).await {
            self.start_engine();
            return Err(e);
        }
        // "need to do CLO? always do CLO if PMP is attached (AHCI-1.3 9.2)"
        let busy = status.0 & (Status::BSY | Status::DRQ) != 0;
        if !busy {
            self.start_engine();
            return Ok(false);
        }
        if !self.config().clo {
            // -EOPNOTSUPP in Linux; callers carry on.
            self.start_engine();
            return Ok(false);
        }
        self.regs().modify(PORT_CMD, |c| c.with(PortCmd::CLO, 1));
        let bound = self.t().clo;
        let r = wait::bit(
            hal,
            Wait::CommandListOverride,
            &self.regs(),
            PORT_CMD,
            PortCmd::CLO,
            false,
            bound,
        )
        .await;
        self.start_engine();
        r?;
        Ok(true)
    }

    // -----------------------------------------------------------------------
    // Link state
    // -----------------------------------------------------------------------

    /// `PxSSTS`.
    #[must_use]
    pub fn sstatus(&self) -> SStatus {
        self.regs().read(PORT_SCR_STAT)
    }
    /// `ata_phys_link_online()`: `SStatus.DET == 3`.
    #[must_use]
    pub fn link_online(&self) -> bool {
        self.sstatus().is_online()
    }
    /// `ahci_dev_classify()`: the class from `PxSIG`.
    #[must_use]
    pub fn classify(&self) -> DeviceClass {
        DeviceClass::from_signature(self.regs().read(PORT_SIG))
    }
    /// `PxSIG`.
    #[must_use]
    pub fn signature(&self) -> u32 {
        self.regs().read(PORT_SIG)
    }
    /// The link power management policy last applied.
    #[must_use]
    pub const fn lpm_policy(&self) -> LpmPolicy {
        self.lpm_policy
    }

    /// `ata_wait_ready()` with `ahci_check_ready()`: poll `PxTFD.STS` every
    /// 50 ms until `BSY` clears. `0xff` while the link is online is treated
    /// as busy ("some SATA devices take a long time to clear 0xff after
    /// reset"); `0xff` with the link offline is "no device".
    pub async fn wait_ready<H: Sleep + Diag>(
        &self,
        hal: &H,
        deadline: Instant,
    ) -> Result<(), Error> {
        let limit = deadline.since(hal.now());
        let bound = Bound::new(limit, self.t().ready_poll);
        wait::until(hal, Wait::DeviceReady, bound, || {
            match Status(self.tfd().status()).check_ready() {
                Ready::Ready => Some(Ok(())),
                Ready::NoDevice if !self.link_online() => Some(Err(Fault::NoDevice)),
                Ready::NoDevice | Ready::Busy => None,
            }
        })
        .await??;
        Ok(())
    }

    /// `sata_link_debounce()`: wait for `DET` to be stable for
    /// `timing.duration`, sampling every `timing.interval`, within
    /// `min(deadline, now + timing.timeout)`. `DET == 1` (device present,
    /// no communication) is not accepted as stable until the deadline.
    async fn link_debounce<H: Sleep + Diag>(
        &self,
        hal: &H,
        timing: DebounceTiming,
        deadline: Instant,
    ) -> Result<(), Error> {
        let deadline = deadline.min(hal.now() + timing.timeout);
        let det = || self.sstatus().get(SStatus::DET);
        let mut last = det();
        let mut last_change = hal.now();
        loop {
            hal.sleep(timing.interval).await;
            let cur = det();
            let now = hal.now();
            if cur == last {
                if cur == SStatus::DET_PRESENT && now < deadline {
                    continue;
                }
                if now > last_change + timing.duration {
                    return Ok(());
                }
                continue;
            }
            // "unstable, start over"
            last = cur;
            last_change = now;
            // "If debouncing failed, return -EPIPE to tell upper layer to
            // lower link speed."
            if now > deadline {
                return Err(Fault::LinkUnstable.into());
            }
        }
    }

    /// `sata_link_resume()`: clear `DET` (keeping the speed field, `IPM =
    /// 3`), up to [`Retries::link_resume`] times until `SControl` reads back `0x300` in the
    /// `DET`/`IPM` nibbles ("Writes to SControl sometimes get ignored"),
    /// with the 200 ms pause before each read-back unless
    /// `no_debounce_delay`; debounce; clear `SError` ("some PHYs require
    /// this even for SRST to work").
    async fn link_resume<H: Sleep + Diag>(
        &self,
        hal: &H,
        timing: DebounceTiming,
        deadline: Instant,
    ) -> Result<(), Error> {
        let regs = self.regs();
        let delay = self.t().resume_delay;
        let mut resumed = false;
        let mut sctl = SControl(0);
        for _ in 0..self.config().retries.link_resume {
            let cur: SControl = regs.read(PORT_SCR_CTL);
            regs.write(PORT_SCR_CTL, SControl((cur.raw() & 0x0f0) | 0x300));
            if !self.config().no_debounce_delay {
                hal.sleep(delay).await;
            }
            sctl = regs.read(PORT_SCR_CTL);
            if sctl.raw() & 0xf0f == 0x300 {
                resumed = true;
                break;
            }
        }
        if !resumed {
            log!(
                hal,
                Warn,
                "port {}: failed to resume link (SControl {:#x})",
                self.number(),
                sctl.raw()
            );
            // Linux returns 0 here and lets onlineness decide.
            return Ok(());
        }
        self.link_debounce(hal, timing, deadline).await?;
        let serr: SError = regs.read(PORT_SCR_ERR);
        regs.write(PORT_SCR_ERR, serr);
        Ok(())
    }

    /// `sata_link_hardreset()` without the speed-limit step: COMRESET
    /// (`PxSCTL.DET = 1`, `IPM = 3`), hold 1 ms, resume. Returns whether
    /// the link came online.
    async fn link_hardreset<H: Sleep + Diag>(
        &self,
        hal: &H,
        timing: DebounceTiming,
        deadline: Instant,
    ) -> Result<bool, Error> {
        let regs = self.regs();
        let sctl: SControl = regs.read(PORT_SCR_CTL);
        regs.write(PORT_SCR_CTL, SControl((sctl.raw() & 0x0f0) | 0x301));
        let _ = regs.read(PORT_SCR_CTL); // sata_scr_write_flush
        hal.sleep(self.t().comreset_hold).await;
        self.link_resume(hal, timing, deadline).await?;
        Ok(self.link_online())
    }

    /// `ahci_do_hardreset()`: stop the engine, pre-fill the D2H FIS area
    /// with `BSY` so the signature FIS is unmistakable, clear pending
    /// interrupts, COMRESET and resume the link, wait for `BSY` to clear
    /// (`ahci_check_ready()`), restart the engine, classify from `PxSIG`.
    /// `budget` bounds the whole operation (Linux's `deadline`). Returns
    /// `DeviceClass::None` if the link stays offline.
    pub async fn hardreset<H: Hal>(
        &mut self,
        hal: &H,
        timing: DebounceTiming,
        budget: Duration,
    ) -> Result<DeviceClass, Error> {
        let deadline = hal.now() + budget;
        if let Err(Error::Gone) = self.stop_engine(hal).await {
            return Err(Error::Gone);
        }
        let mut busy = Taskfile::new(0);
        busy.command = Status::BSY;
        self.clear_d2h_area(&D2hFis::encode(&busy, 0, false));
        // The BSY pattern must be in memory before the HBA can post the
        // signature FIS over it (Linux: the memset precedes writel()).
        hal.fence(Fence::DmaWrite);
        self.clear_pending_irq();
        let online = self.link_hardreset(hal, timing, deadline).await;
        let online = match online {
            Ok(o) => o,
            Err(e) => {
                self.start_engine();
                return Err(e);
            }
        };
        if !online {
            self.start_engine();
            // An SStatus of all ones (DET = 0xf is reserved) is not an
            // offline link but a port that left the bus.
            if self.sstatus().raw() == u32::MAX {
                return Err(Error::Gone);
            }
            log!(
                hal,
                Info,
                "port {}: link offline after hardreset (SStatus {:#x})",
                self.number(),
                self.sstatus().raw()
            );
            return Ok(DeviceClass::None);
        }
        let ready = self.wait_ready(hal, deadline).await;
        self.start_engine();
        ready?;
        let class = self.classify();
        // vt8251 "doesn't clear BSY on signature FIS reception, request
        // follow-up softreset" (ahci_vt8251_hardreset() returns -EAGAIN).
        if self.config().hardreset == HardresetVariant::Vt8251 {
            return self.softreset(hal, deadline.since(hal.now())).await;
        }
        log!(
            hal,
            Info,
            "port {}: link up (SStatus {:#x}), signature {:#010x} -> {:?}",
            self.number(),
            self.sstatus().raw(),
            self.signature(),
            class
        );
        Ok(class)
    }

    /// `ahci_exec_polled_cmd()`: a Register H2D FIS in slot 0 with explicit
    /// header flags, issued and (optionally) waited for on `PxCI` bit 0.
    async fn exec_polled<H: Hal>(
        &mut self,
        hal: &H,
        tf: &Taskfile,
        flags: CmdHeaderFields,
        timeout: Option<Duration>,
    ) -> Result<(), Error> {
        if !self.is_idle() {
            return Err(Invalid::PortBusy {
                in_flight: self.in_flight(),
            }
            .into());
        }
        let fis = H2dFis::encode(tf, 0, false);
        self.write_raw(Slot(0), &fis, flags);
        self.kick(hal, Slot(0));
        match timeout {
            Some(to) => {
                // Slot 0's PxCI bit clears when the HBA has sent the FIS.
                let slot0: Field<u32> = Field::bit(0);
                let bound = Bound::new(to, self.t().srst_poll);
                let regs = self.regs();
                let r = wait::bit(
                    hal,
                    Wait::SoftresetFis,
                    &regs,
                    PORT_CMD_ISSUE,
                    slot0,
                    false,
                    bound,
                )
                .await;
                if let Err(e) = r {
                    let k = self.kick_engine(hal).await;
                    ignore(hal, Step::KickAfterCommand, k);
                    return Err(e.into());
                }
            }
            None => {
                let _ = self.regs().read(PORT_CMD_ISSUE); // flush
            }
        }
        Ok(())
    }

    /// `ahci_do_softreset()` for the host link: kick the engine, send a
    /// Device Control FIS with `SRST` set (header `R | C`), wait for it to
    /// be accepted, 1 ms, send one with `SRST` clear, then
    /// `ata_wait_after_reset()` and classify. With `SRST_TOUT_IS_OFFLINE`
    /// a readiness timeout is reported as `DeviceClass::None`.
    pub async fn softreset<H: Hal>(
        &mut self,
        hal: &H,
        budget: Duration,
    ) -> Result<DeviceClass, Error> {
        let deadline = hal.now() + budget;
        let r = self.kick_engine(hal).await;
        ignore(hal, Step::SoftresetKick, r);
        let mut tf = Taskfile::new(0);
        tf.ctl |= control::SRST;
        let first = CmdHeaderFields {
            reset: true,
            clear_busy: true,
            ..Default::default()
        };
        let msecs = deadline.since(hal.now());
        self.exec_polled(hal, &tf, first, Some(msecs)).await?;
        hal.sleep(self.t().srst_gap).await;
        tf.ctl &= !control::SRST;
        self.exec_polled(hal, &tf, CmdHeaderFields::default(), None)
            .await?;
        hal.sleep(self.t().wait_after_reset).await;
        match self.wait_ready(hal, deadline).await {
            Ok(()) => Ok(self.classify()),
            Err(Error::Timeout { .. })
                if self.config().quirks.contains(Quirks::SRST_TOUT_IS_OFFLINE) =>
            {
                log!(
                    hal,
                    Info,
                    "port {}: device not ready, treating as offline",
                    self.number()
                );
                Ok(DeviceClass::None)
            }
            Err(e) => Err(e),
        }
    }

    /// `ata_std_postreset()` + `ahci_postreset()`: clear `SError`, set
    /// `PxCMD.ATAPI` to match the class.
    pub fn postreset(&self, class: DeviceClass) {
        let regs = self.regs();
        let serr: SError = regs.read(PORT_SCR_ERR);
        regs.write(PORT_SCR_ERR, serr);
        let cmd: PortCmd = regs.read(PORT_CMD);
        let new = cmd.with(PortCmd::ATAPI, u32::from(class == DeviceClass::Atapi));
        if new != cmd {
            regs.write(PORT_CMD, new);
            let _ = regs.read(PORT_CMD);
        }
    }

    /// `ata_eh_reset()`: hardreset with `debounce`'s schedule from
    /// [`Timeouts`] and the `ata_eh_reset_timeouts[]`
    /// budgets (10 s, 10 s, 35 s, 5 s), at least `reset_cool_down` apart,
    /// retrying on timeout, an unstable link, or an online link with an
    /// unrecognised signature ("link online but device misclassified,
    /// retrying"). The port is frozen while resetting and thawed on
    /// success; the LPM policy is forgotten (`link->lpm_policy =
    /// ATA_LPM_UNKNOWN`).
    pub async fn reset_link<H: Hal>(
        &mut self,
        hal: &H,
        debounce: Debounce,
    ) -> Result<DeviceClass, Error> {
        let timing = self.t().debounce_for(debounce);
        let deadlines = self.t().reset_deadlines;
        let cool = self.t().reset_cool_down;
        let mut last_reset: Option<Instant> = None;
        let tries = deadlines.len();
        for (i, budget) in deadlines.iter().enumerate() {
            if let Some(lr) = last_reset {
                let until = lr + cool;
                let now = hal.now();
                if now < until {
                    hal.sleep(until.since(now)).await;
                }
            }
            self.freeze();
            last_reset = Some(hal.now());
            log!(
                hal,
                Info,
                "port {}: hard resetting link (try {} of {})",
                self.number(),
                i + 1,
                tries
            );
            let r = self.hardreset(hal, timing, *budget).await;
            let last = i + 1 == tries;
            match r {
                Ok(DeviceClass::Unknown) if !last => {
                    log!(
                        hal,
                        Warn,
                        "port {}: link online but device misclassified, retrying",
                        self.number()
                    );
                }
                Ok(class) => {
                    if class == DeviceClass::Unknown {
                        log!(
                            hal,
                            Warn,
                            "port {}: link online but device misclassified, device detection might fail",
                            self.number()
                        );
                    }
                    self.postreset(class);
                    self.thaw();
                    self.lpm_policy = LpmPolicy::Unknown;
                    return Ok(class);
                }
                Err(
                    Error::Timeout { .. } | Error::Device(Fault::LinkUnstable | Fault::NoDevice),
                ) if !last => {
                    log!(hal, Warn, "port {}: reset failed, retrying", self.number());
                }
                Err(e) => return Err(e),
            }
        }
        unreachable!("reset_deadlines is non-empty")
    }

    // -----------------------------------------------------------------------
    // Internal commands
    // -----------------------------------------------------------------------

    /// `ata_exec_internal()`: issue `cmd` on an idle port and wait for its
    /// completion, retrying on timeout with each successive bound in
    /// `timeouts` (`ata_internal_cmd_timeout()`). Returns the result task
    /// file; a device error (`ERR`/`DF`) is [`Fault::Command`], any other
    /// port error [`Fault::PortError`]; in both cases the engine is kicked
    /// (`ahci_post_internal_cmd()`) and the port left usable.
    pub async fn exec_internal<H: Hal>(
        &mut self,
        hal: &H,
        cmd: &Command,
        segments: &[Segment],
        timeouts: &[Duration],
    ) -> Result<Taskfile, Error> {
        if !self.is_idle() {
            return Err(Invalid::PortBusy {
                in_flight: self.in_flight(),
            }
            .into());
        }
        let opcode = cmd.opcode();
        let poll = self.t().cmd_poll;
        for (attempt, &limit) in timeouts.iter().enumerate() {
            let slot = self.reserve().ok_or(Invalid::PortBusy {
                in_flight: u32::MAX,
            })?;
            if let Err(e) = self.issue(hal, slot, cmd, segments) {
                self.release(slot);
                return Err(e.into());
            }
            let bit = slot.bit();
            let r = {
                let port = &*self;
                let what = Wait::Command { opcode };
                wait::until(hal, what, Bound::new(limit, poll), || {
                    let irq = port.irq_status();
                    if irq.has_error() {
                        return Some(Err(irq));
                    }
                    (port.done_mask() & bit != 0).then_some(Ok(()))
                })
                .await
            };
            match r {
                Ok(Ok(())) => {
                    hal.fence(Fence::DmaRead);
                    let tf = if cmd.protocol.result_from_pio_setup() {
                        self.pio_setup_fis().decode()
                    } else {
                        self.d2h_fis().decode()
                    };
                    self.release(slot);
                    // Completed FIS interrupts are ours to acknowledge.
                    let irq = self.irq_status();
                    if irq.raw() == u32::MAX {
                        // Gone since the command finished: acking all ones
                        // would claim errors nobody analysed.
                        return Err(Error::Gone);
                    }
                    if irq.raw() != 0 {
                        self.ack_irq(irq);
                    }
                    if tf.status().is_error() {
                        return Err(Fault::Command {
                            opcode,
                            status: tf.status(),
                            error: tf.error(),
                        }
                        .into());
                    }
                    return Ok(tf);
                }
                Ok(Err(irq)) if irq.raw() == u32::MAX => {
                    // PxIS of all ones: the HBA left the bus (bits 21:8 are
                    // reserved), not a port error.
                    self.release(slot);
                    return Err(Error::Gone);
                }
                Ok(Err(irq)) => {
                    let snap = self.error_snapshot();
                    self.clear_serror(snap.serror);
                    self.ack_irq(irq);
                    self.release(slot);
                    let k = self.kick_engine(hal).await;
                    ignore(hal, Step::KickAfterCommand, k);
                    if irq.is_set(PortIrq::TFES) && !irq.needs_freeze() {
                        return Err(Fault::Command {
                            opcode,
                            status: Status(snap.tfd.status()),
                            error: AtaError(snap.tfd.error()),
                        }
                        .into());
                    }
                    log!(
                        hal,
                        Error,
                        "port {}: command {:#04x} ({}) hit a port error: PxIS {:#x} SERR {:#x}",
                        self.number(),
                        opcode,
                        ata::opcode_name(opcode),
                        irq.raw(),
                        snap.serror.raw()
                    );
                    return Err(Fault::PortError {
                        irq,
                        serror: snap.serror,
                        tfd: snap.tfd.raw(),
                    }
                    .into());
                }
                Err(timeout) => {
                    // ata_internal_cmd_timed_out(): the next attempt gets the
                    // next, longer timeout.
                    let k = self.kick_engine(hal).await;
                    ignore(hal, Step::KickAfterCommand, k);
                    self.release(slot);
                    if attempt + 1 == timeouts.len() {
                        return Err(timeout.into());
                    }
                }
            }
        }
        Err(Invalid::NoTimeouts.into())
    }

    /// `ata_dev_read_id()`: IDENTIFY DEVICE (or IDENTIFY PACKET DEVICE for
    /// an ATAPI signature) into `buf` (at least 512 bytes), with the
    /// identify timeouts; falls back to the other IDENTIFY once if the
    /// device aborts ("Device or controller might have reported the wrong
    /// device class"); spins up a PUIS drive (`SETFEATURES_SPINUP`) and
    /// re-identifies when word 2 says the data is incomplete. SEMB
    /// signatures are identified as ATA ("some hard drives report SEMB
    /// sig").
    pub async fn identify<H: Hal, D2: DmaBuffer>(
        &mut self,
        hal: &H,
        buf: &mut D2,
        class: DeviceClass,
    ) -> Result<DeviceIdentity, Error> {
        if buf.len() < IDENTIFY_SIZE {
            return Err(Invalid::BufferTooSmall {
                need: IDENTIFY_SIZE,
                have: buf.len(),
            }
            .into());
        }
        let mut class = match class {
            DeviceClass::Semb => DeviceClass::Ata,
            DeviceClass::Ata | DeviceClass::Zac | DeviceClass::Atapi => class,
            DeviceClass::PortMultiplier => return Err(Unsupported::PortMultiplier.into()),
            other => return Err(Unsupported::Class(other).into()),
        };
        let timeouts = self.t().identify;
        let seg = [Segment::new(buf.bus_addr(), IDENTIFY_SIZE as u32)];
        let mut may_fallback = true;
        let mut tried_spinup = false;
        loop {
            let cmd = if class == DeviceClass::Atapi {
                ata::identify_packet_device()
            } else {
                ata::identify_device()
            };
            match self.exec_internal(hal, &cmd, &seg, &timeouts).await {
                Ok(_) => {}
                Err(Error::Device(Fault::Command { error, .. }))
                    if error.is_aborted() && may_fallback =>
                {
                    may_fallback = false;
                    class = if class == DeviceClass::Ata {
                        DeviceClass::Atapi
                    } else {
                        DeviceClass::Ata
                    };
                    continue;
                }
                Err(Error::Device(Fault::Command { error, .. })) if error.is_aborted() => {
                    // "both IDENTIFYs aborted, assuming NODEV"
                    return Err(Fault::NoDevice.into());
                }
                Err(e) => return Err(e),
            }
            may_fallback = false;
            buf.sync_for_cpu(0, IDENTIFY_SIZE);
            let id = Identify(DmaBytes(&*buf));
            let is_ata = id.is_ata() || id.is_cfa();
            if (class == DeviceClass::Atapi) == is_ata {
                log!(
                    hal,
                    Warn,
                    "port {}: failed to IDENTIFY (device reports invalid type)",
                    self.number()
                );
                return Err(Fault::InvalidIdentify.into());
            }
            if !tried_spinup && id.needs_spinup() {
                tried_spinup = true;
                let word2 = id.word(2);
                let spin = ata::set_features(features::SPINUP, 0);
                let to = [self.t().spinup];
                // "If the drive initially returned incomplete IDENTIFY info
                // (0x37c8), a failed SPINUP is fatal; 0x738c tolerates it."
                if let Err(e) = self.exec_internal(hal, &spin, &[], &to).await
                    && word2 != 0x738c
                {
                    log!(hal, Warn, "port {}: SPINUP failed ({})", self.number(), e);
                    return Err(e);
                }
                if word2 == 0x37c8 {
                    continue;
                }
            }
            let identity = id.identity(class);
            log!(
                hal,
                Info,
                "port {}: ATA-{}: {}, {}, {} sectors of {} B{}{}",
                self.number(),
                identity.major_version,
                core::str::from_utf8(identity.model_str()).unwrap_or("?"),
                core::str::from_utf8(identity.firmware_str()).unwrap_or("?"),
                identity.sectors,
                identity.logical_sector_size,
                if identity.lba48 { ", LBA48" } else { "" },
                if identity.ncq { ", NCQ" } else { "" }
            );
            return Ok(identity);
        }
    }

    /// `ata_dev_configure()` for an ATA disk: look up the device quirks,
    /// settle LBA48 / FLUSH EXT / NCQ depth / FUA / max sectors, enable
    /// FPDMA auto-activate where allowed (`ata_dev_config_ncq()`), and set
    /// the transfer mode (`ata_dev_set_mode()`: UDMA6 for SATA unless
    /// `NOSETXFER`). `adapter_vendor` is the PCI vendor, for
    /// `ATA_QUIRK_NO_NCQ_ON_ATI`. The write cache is left as found (Linux
    /// leaves it to the block layer); see [`set_write_cache`](Self::set_write_cache).
    pub async fn configure<H: Hal>(
        &mut self,
        hal: &H,
        id: &DeviceIdentity,
        adapter_vendor: u16,
    ) -> Result<DeviceConfig, Error> {
        if id.class == DeviceClass::Atapi {
            return Err(Unsupported::Class(DeviceClass::Atapi).into());
        }
        let quirks = dev_quirks(&id.model, &id.firmware);
        if !quirks.is_empty() {
            log!(
                hal,
                Warn,
                "port {}: model '{}', rev '{}', applying quirks: {:?}",
                self.number(),
                core::str::from_utf8(id.model_str()).unwrap_or("?"),
                core::str::from_utf8(id.firmware_str()).unwrap_or("?"),
                quirks
            );
        }
        if quirks.contains(DevQuirks::DISABLE) {
            log!(
                hal,
                Info,
                "port {}: unsupported device, disabling",
                self.number()
            );
            return Err(Unsupported::Class(id.class).into());
        }
        if !id.lba {
            return Err(Unsupported::ChsOnly.into());
        }
        let hq = self.config().quirks;
        // ata_dev_config_lba()
        let lba48 = id.lba48;
        let flush_ext = id.use_flush_ext();
        // ata_dev_config_ncq()
        let mut ncq = id.ncq && self.config().ncq && !quirks.contains(DevQuirks::NONCQ);
        if ncq && quirks.contains(DevQuirks::NO_NCQ_ON_ATI) && adapter_vendor == vendor::ATI {
            ncq = false;
        }
        let queue_depth = if ncq {
            id.queue_depth.min(self.slots())
        } else {
            1
        };
        let mut fpdma_aa = false;
        if ncq
            && !quirks.contains(DevQuirks::BROKEN_FPDMA_AA)
            && !hq.contains(Quirks::NO_FPDMA_AA)
            && id.fpdma_aa
        {
            let cmd = ata::set_sata_feature(sata::FPDMA_AA, true);
            let to = self.t().other;
            match self.exec_internal(hal, &cmd, &[], &to).await {
                Ok(_) => fpdma_aa = true,
                Err(Error::Device(Fault::Command { .. })) => {
                    log!(
                        hal,
                        Error,
                        "port {}: failed to enable AA (device error)",
                        self.number()
                    );
                }
                Err(e) => {
                    log!(
                        hal,
                        Error,
                        "port {}: failed to enable AA ({})",
                        self.number(),
                        e
                    );
                    return Err(e);
                }
            }
        }
        // ata_dev_config_fua(): LBA48, device FUA, NCQ supported, not NO_FUA.
        let fua = lba48 && id.fua && ncq && !quirks.contains(DevQuirks::NO_FUA);
        // max_sectors
        let mut max_sectors = ata::max_sectors(lba48);
        // ata_dev_knobble(): a PATA drive on a SATA bridge, unless BRIDGE_OK
        let knobble = !id.is_sata && !quirks.contains(DevQuirks::BRIDGE_OK);
        if knobble {
            log!(hal, Info, "port {}: applying bridge limits", self.number());
            max_sectors = ata::max_sectors(false);
        }
        if hq.contains(Quirks::SECT255) {
            max_sectors = 255;
        }
        if quirks.contains(DevQuirks::MAX_SEC) {
            max_sectors = max_sectors.min(MAX_SEC_LIMIT);
        }
        if quirks.contains(DevQuirks::MAX_SEC_LBA48) {
            max_sectors = ata::max_sectors(true);
        }
        // TRIM
        let trim = id.trim && !quirks.contains(DevQuirks::NOTRIM);
        let trim_limit_sectors = if quirks.contains(DevQuirks::MAX_TRIM_128M) {
            Some((128u64 << 20) / u64::from(id.logical_sector_size.max(1)))
        } else {
            None
        };
        // ata_dev_config_lpm(): NOLPM, or WD_BROKEN_LPM on a Gen1-only drive
        let wd_gen1 = quirks.contains(DevQuirks::WD_BROKEN_LPM) && id.sata_gen == 1;
        let ati_amd = quirks.contains(DevQuirks::NO_LPM_ON_ATI_AND_AMD)
            && (adapter_vendor == vendor::ATI || adapter_vendor == vendor::AMD);
        let lpm_ok = !quirks.contains(DevQuirks::NOLPM) && !wd_gen1 && !ati_amd;
        // ata_dev_set_mode(): SET FEATURES - transfer mode, UDMA6 on SATA.
        let udma = if knobble { 5 } else { 6 };
        let xfer_mode = xfer::UDMA_0 + id.max_udma_mode.unwrap_or(0).min(udma);
        let skip_setxfer = quirks.contains(DevQuirks::NOSETXFER) && id.is_sata;
        if skip_setxfer {
            log!(
                hal,
                Info,
                "port {}: configured for UDMA/{} (SET_XFERMODE skipped)",
                self.number(),
                udma_name(xfer_mode)
            );
        } else {
            let cmd = ata::set_xfer_mode(xfer_mode);
            let to = [self.t().set_xfermode];
            match self.exec_internal(hal, &cmd, &[], &to).await {
                Ok(_) => {
                    log!(
                        hal,
                        Info,
                        "port {}: configured for UDMA/{}",
                        self.number(),
                        udma_name(xfer_mode)
                    );
                }
                Err(Error::Device(Fault::Command { .. })) => {
                    // "if the device is actually configured correctly, ignore dev err"
                    log!(
                        hal,
                        Info,
                        "port {}: configured for UDMA/{} (device error ignored)",
                        self.number(),
                        udma_name(xfer_mode)
                    );
                }
                Err(e) => {
                    log!(
                        hal,
                        Error,
                        "port {}: failed to set xfermode ({})",
                        self.number(),
                        e
                    );
                    return Err(e);
                }
            }
        }
        if quirks.contains(DevQuirks::FIRMWARE_WARN) {
            log!(
                hal,
                Warn,
                "port {}: device requires firmware update to be fully functional",
                self.number()
            );
        }
        let cfg = DeviceConfig {
            quirks,
            lba48,
            flush_ext,
            ncq,
            queue_depth,
            fpdma_aa,
            fua,
            max_sectors,
            trim,
            trim_max_pages: id.dsm_max_pages,
            trim_limit_sectors,
            zero_after_trim: id.zero_after_trim || quirks.contains(DevQuirks::ZERO_AFTER_TRIM),
            lpm_ok,
            dipm_ok: lpm_ok && id.dipm && !self.config().no_dipm,
            xfer_mode,
        };
        log!(
            hal,
            Info,
            "port {}: {} sectors, max {} per command: {}{}",
            self.number(),
            id.sectors,
            max_sectors,
            if lba48 { "LBA48" } else { "LBA" },
            if ncq {
                if fpdma_aa { ", NCQ, AA" } else { ", NCQ" }
            } else if id.ncq {
                ", NCQ (not used)"
            } else {
                ""
            }
        );
        Ok(cfg)
    }

    /// SET FEATURES - enable/disable the volatile write cache
    /// (`SETFEATURES_WC_ON`/`WC_OFF`).
    pub async fn set_write_cache<H: Hal>(&mut self, hal: &H, on: bool) -> Result<(), Error> {
        let cmd = ata::set_features(
            if on {
                features::WC_ON
            } else {
                features::WC_OFF
            },
            0,
        );
        let to = self.t().other;
        self.exec_internal(hal, &cmd, &[], &to).await.map(|_| ())
    }

    /// FLUSH CACHE (EXT) with the flush timeouts (15 s, 15 s, 30 s), as a
    /// control-path operation (the data path issues `ata::flush_cache` like
    /// any other command).
    pub async fn flush<H: Hal>(&mut self, hal: &H, ext: bool) -> Result<(), Error> {
        let to = self.t().flush;
        self.exec_internal(hal, &ata::flush_cache(ext), &[], &to)
            .await
            .map(|_| ())
    }

    /// `ata_read_log_page()` for one 512-byte page into `buf`: READ LOG DMA
    /// EXT if `dma`, else READ LOG EXT (PIO).
    pub async fn read_log<H: Hal, D2: DmaBuffer>(
        &mut self,
        hal: &H,
        log: u8,
        page: u16,
        buf: &mut D2,
        dma: bool,
    ) -> Result<(), Error> {
        if buf.len() < SECTOR_SIZE {
            return Err(Invalid::BufferTooSmall {
                need: SECTOR_SIZE,
                have: buf.len(),
            }
            .into());
        }
        let cmd = if dma {
            ata::read_log_dma_ext(log, page, 1)?
        } else {
            ata::read_log_ext(log, page, 1)?
        };
        let seg = [Segment::new(buf.bus_addr(), SECTOR_SIZE as u32)];
        let to = self.t().read_log;
        self.exec_internal(hal, &cmd, &seg, &to).await?;
        buf.sync_for_cpu(0, SECTOR_SIZE);
        Ok(())
    }

    // -----------------------------------------------------------------------
    // Recovery
    // -----------------------------------------------------------------------

    /// NCQ device error (`PxIS.TFES` with `PxSACT` bits outstanding):
    /// `ahci_error_handler()` restarts the engine (which drops every
    /// command), then `ata_eh_analyze_ncq_error()` reads log page 10h to
    /// learn which tag the device aborted. `buf` receives the page. Every
    /// other in-flight command is reported for retry.
    pub async fn recover_ncq<H: Hal, D2: DmaBuffer>(
        &mut self,
        hal: &H,
        buf: &mut D2,
    ) -> Result<NcqRecovery, Error> {
        let ncq = self.ncq_in_flight();
        let snap = self.error_snapshot();
        self.clear_serror(snap.serror);
        self.ack_irq(snap.irq);
        let aborted = self.stop_engine(hal).await?;
        self.start_engine();
        self.read_log(hal, ata_log::SATA_NCQ, 0, buf, false).await?;
        let page: [u8; SECTOR_SIZE] = DmaBytes(&*buf).array_at(0);
        let Some(entry) = NcqErrorLog::parse(&page) else {
            log!(
                hal,
                Error,
                "port {}: log page 10h reports a non-queued error",
                self.number()
            );
            return Err(Fault::NcqLogUnusable { tag: None }.into());
        };
        if !entry.checksum_ok {
            log!(
                hal,
                Warn,
                "port {}: invalid checksum on log page 10h",
                self.number()
            );
        }
        if ncq & (1 << entry.tag) == 0 {
            log!(
                hal,
                Error,
                "port {}: log page 10h reported inactive tag {}",
                self.number(),
                entry.tag
            );
            return Err(Fault::NcqLogUnusable {
                tag: Some(entry.tag),
            }
            .into());
        }
        log!(
            hal,
            Warn,
            "port {}: NCQ error on tag {}: status {:#04x} error {:#04x} lba {:#x}",
            self.number(),
            entry.tag,
            entry.tf.status().0,
            entry.tf.error().0,
            entry.tf.lba()
        );
        Ok(NcqRecovery {
            failed: Slot(entry.tag),
            tf: entry.tf,
            aborted,
            retry: aborted & !(1 << entry.tag),
        })
    }

    /// `ata_eh_freeze_port()` + `ata_eh_reset()` + `ata_eh_thaw_port()`:
    /// freeze, stop the engine (dropping in-flight commands), clear pending
    /// interrupts, reset the link with Linux's escalation, thaw. The result
    /// says what is attached now and which slots were lost.
    pub async fn recover_reset<H: Hal>(
        &mut self,
        hal: &H,
        debounce: Debounce,
    ) -> Result<ResetOutcome, Error> {
        self.freeze();
        let aborted = match self.stop_engine(hal).await {
            Ok(a) => a,
            Err(Error::Gone) => return Err(Error::Gone),
            Err(_) => self.abort_all(),
        };
        self.clear_pending_irq();
        let class = self.reset_link(hal, debounce).await?;
        Ok(ResetOutcome { class, aborted })
    }

    // -----------------------------------------------------------------------
    // Link power management
    // -----------------------------------------------------------------------

    /// `sata_link_scr_lpm()`: program `PxSCTL.IPM` for `policy` (and `SPM`
    /// for a wakeup), then clear `SError.N`.
    async fn scr_lpm<H: Sleep + Diag>(
        &self,
        hal: &H,
        policy: LpmPolicy,
        spm_wakeup: bool,
        has_device: bool,
    ) {
        let regs = self.regs();
        let mut sctl: SControl = regs.read(PORT_SCR_CTL);
        let mut woken = false;
        match policy {
            LpmPolicy::MaxPower => {
                // disable all LPM transitions
                sctl = sctl.with(SControl::IPM, SControl::IPM_DISABLE_ALL);
                if spm_wakeup {
                    sctl = sctl.with(SControl::SPM, 0x4);
                    woken = true;
                }
            }
            LpmPolicy::MedPower => {
                // allow LPM to PARTIAL
                sctl = sctl.with(SControl::IPM, 0x6);
            }
            LpmPolicy::MedPowerWithDipm | LpmPolicy::MinPowerWithPartial | LpmPolicy::MinPower => {
                if has_device {
                    // "assume no restrictions on LPM transitions", then
                    // disallow what the HBA cannot do.
                    let mut ipm = 0;
                    if !self.config().partial {
                        ipm |= 0x1;
                    }
                    if !self.config().slumber {
                        ipm |= 0x2;
                    }
                    if !self.config().devslp {
                        ipm |= 0x4;
                    }
                    sctl = sctl.with(SControl::IPM, ipm);
                } else {
                    // "empty port, power off"
                    sctl = sctl.with(SControl::DET, SControl::DET_DISABLE);
                }
            }
            LpmPolicy::Unknown => {}
        }
        regs.write(PORT_SCR_CTL, sctl);
        if woken {
            hal.sleep(self.t().lpm_wake).await;
        }
        regs.write(PORT_SCR_ERR, SError::PHYRDY_CHG);
    }

    /// `ahci_set_lpm(ATA_LPM_MAX_POWER, ATA_LPM_WAKE_ONLY)`: bring the
    /// interface to active without changing policy (`WAKE_BEFORE_STOP`).
    async fn wake_link<H: Sleep + Diag>(&self, hal: &H) {
        if !self.config().alpm {
            return;
        }
        let regs = self.regs();
        regs.modify(PORT_CMD, |c| c.with(PortCmd::ICC, PortCmd::ICC_ACTIVE));
        let _ = regs.read(PORT_CMD);
        hal.sleep(self.t().lpm_wake).await;
    }

    /// `ata_eh_set_lpm()` → `ahci_set_lpm()`: apply a link power
    /// management policy. `hints.hipm` lets the HBA initiate transitions
    /// (`ALPE`/`ASP`); `dev` describes the attached device's DIPM/DevSlp
    /// support (`None` for an empty port). The `PRCS` interrupt is masked
    /// while LPM is active ("keeps us from getting woken up due to spurious
    /// phy ready interrupts").
    pub async fn set_lpm<H: Hal>(
        &mut self,
        hal: &H,
        policy: LpmPolicy,
        hints: LpmHints,
        dev: Option<&LpmDevice>,
    ) -> Result<(), Error> {
        let mut hints = hints;
        let has_device = dev.is_some();
        let dipm = dev.is_some_and(|d| d.dipm) && !self.config().no_dipm;
        // ata_eh_set_lpm(): "disable DIPM before changing link config"
        if dipm && policy < LpmPolicy::MedPowerWithDipm {
            let cmd = ata::set_sata_feature(sata::DIPM, false);
            let to = self.t().other;
            match self.exec_internal(hal, &cmd, &[], &to).await {
                Ok(_) | Err(Error::Device(Fault::Command { .. })) => {}
                Err(e) => return Err(e),
            }
        }
        if policy != LpmPolicy::MaxPower {
            hints.wake_only = false;
            let mask = self.intr_mask().masked(PortIrq(!(1 << 22)));
            self.set_intr_mask(mask);
            self.scr_lpm(hal, policy, false, has_device).await;
        }
        if self.config().alpm {
            let regs = self.regs();
            let mut cmd: PortCmd = regs.read(PORT_CMD);
            if policy == LpmPolicy::MaxPower || !hints.hipm {
                if !hints.wake_only {
                    cmd = cmd.without(PortCmd::ASP).without(PortCmd::ALPE);
                }
                cmd = cmd.with(PortCmd::ICC, PortCmd::ICC_ACTIVE);
                regs.write(PORT_CMD, cmd);
                let _ = regs.read(PORT_CMD);
                hal.sleep(self.t().lpm_wake).await;
                if hints.wake_only {
                    return Ok(());
                }
            } else {
                cmd = cmd.with(PortCmd::ALPE, 1);
                if policy == LpmPolicy::MinPower {
                    cmd = cmd.with(PortCmd::ASP, 1);
                } else if policy == LpmPolicy::MinPowerWithPartial {
                    cmd = cmd.without(PortCmd::ASP);
                }
                regs.write(PORT_CMD, cmd);
            }
        }
        // "set aggressive device sleep"
        if let Some(d) = dev.filter(|d| d.devslp && self.config().devslp) {
            let sleep = matches!(policy, LpmPolicy::MinPower | LpmPolicy::MinPowerWithPartial);
            self.set_aggressive_devslp(hal, sleep, d.devslp_timing)
                .await?;
        }
        if policy == LpmPolicy::MaxPower {
            self.scr_lpm(hal, policy, false, has_device).await;
            let mask = PortIrq(self.intr_mask().raw() | (1 << 22));
            self.set_intr_mask(mask);
        }
        // "host config updated, enable DIPM if transitioning to MIN_POWER"
        if dipm && policy >= LpmPolicy::MedPowerWithDipm {
            let cmd = ata::set_sata_feature(sata::DIPM, true);
            let to = self.t().other;
            match self.exec_internal(hal, &cmd, &[], &to).await {
                Ok(_) | Err(Error::Device(Fault::Command { .. })) => {}
                Err(e) => return Err(e),
            }
        }
        self.lpm_policy = policy;
        log!(hal, Info, "port {}: LPM policy {:?}", self.number(), policy);
        Ok(())
    }

    /// `ahci_set_aggressive_devslp()`: program `PxDEVSLP` (`DITO`, `MDAT`,
    /// `DETO`, `ADSE`) with the engine stopped and enable the device's
    /// DevSlp feature, or disable both.
    async fn set_aggressive_devslp<H: Hal>(
        &mut self,
        hal: &H,
        sleep: bool,
        timing: DevSlpTiming,
    ) -> Result<(), Error> {
        let regs = self.regs();
        let devslp: PortDevslp = regs.read(PORT_DEVSLP);
        if !devslp.is_set(PortDevslp::DSP) {
            log!(
                hal,
                Info,
                "port {}: port does not support device sleep",
                self.number()
            );
            return Ok(());
        }
        let to = self.t().other;
        if !sleep {
            if devslp.is_set(PortDevslp::ADSE) {
                regs.write(PORT_DEVSLP, devslp.without(PortDevslp::ADSE));
                let cmd = ata::set_sata_feature(sata::DEVSLP, false);
                let r = self.exec_internal(hal, &cmd, &[], &to).await;
                ignore(hal, Step::DevslpFeature, r);
            }
            return Ok(());
        }
        let dm = devslp.get(PortDevslp::DM);
        let idle_ms = self.t().devslp_idle.as_millis() as u32;
        let dito = (idle_ms / (dm + 1)).min(0x3ff);
        let dito_conf = devslp.get(PortDevslp::DITO);
        // "device sleep was already enabled and same dito"
        if devslp.is_set(PortDevslp::ADSE) && dito_conf == dito {
            return Ok(());
        }
        // "set DITO, MDAT, DETO and enable DevSlp, need to stop engine first"
        self.stop_engine(hal).await?;
        // "Use the nominal value 10 ms if the read MDAT is zero, the nominal
        // value of DETO is 20 ms."
        let (mdat, deto) = if timing.valid {
            (
                if timing.mdat == 0 {
                    10
                } else {
                    u32::from(timing.mdat)
                },
                if timing.deto == 0 {
                    20
                } else {
                    u32::from(timing.deto)
                },
            )
        } else {
            (10, 20)
        };
        let new = PortDevslp(devslp.raw() & !0x01ff_fffc)
            .with(PortDevslp::DITO, dito)
            .with(PortDevslp::MDAT, mdat)
            .with(PortDevslp::DETO, deto)
            .with(PortDevslp::ADSE, 1);
        self.regs().write(PORT_DEVSLP, new);
        self.start_engine();
        let cmd = ata::set_sata_feature(sata::DEVSLP, true);
        let r = self.exec_internal(hal, &cmd, &[], &to).await;
        ignore(hal, Step::DevslpFeature, r);
        Ok(())
    }

    /// `ata_dev_config_devslp()`: read the SATA Settings page of the
    /// Identify Device Data log and extract the DevSlp timing variables
    /// (`ATA_LOG_DEVSLP_OFFSET`, 8 bytes).
    pub async fn read_devslp_timing<H: Hal, D2: DmaBuffer>(
        &mut self,
        hal: &H,
        buf: &mut D2,
        dma: bool,
    ) -> Result<DevSlpTiming, Error> {
        self.read_log(
            hal,
            ata_log::IDENTIFY_DEVICE,
            u16::from(ata_log::PAGE_SATA_SETTINGS),
            buf,
            dma,
        )
        .await?;
        let page: [u8; 8] = DmaBytes(&*buf).array_at(0x30);
        Ok(DevSlpTiming {
            mdat: page[0] & 0x1f,
            deto: page[1],
            valid: page[7] & 0x80 != 0,
        })
    }
}

fn udma_name(mode: u8) -> u8 {
    mode.wrapping_sub(xfer::UDMA_0)
}

/// What `ata_dev_configure()` settles for an ATA disk.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct DeviceConfig {
    /// Device quirks (`dev->quirks`).
    pub quirks: DevQuirks,
    /// Use LBA48 commands (`ATA_DFLAG_LBA48`).
    pub lba48: bool,
    /// Use FLUSH CACHE EXT (`ATA_DFLAG_FLUSH_EXT`).
    pub flush_ext: bool,
    /// NCQ in use (`ATA_DFLAG_NCQ` and not `NCQ_OFF`).
    pub ncq: bool,
    /// Tags to use at once: `min(device depth, HBA slots)`, 1 without NCQ.
    pub queue_depth: u8,
    /// FPDMA auto-activate enabled.
    pub fpdma_aa: bool,
    /// FUA writes allowed (`ATA_DFLAG_FUA`): WRITE FPDMA QUEUED with FUA.
    pub fua: bool,
    /// Largest sector count per command (`dev->max_sectors`).
    pub max_sectors: u32,
    /// TRIM usable (`ata_id_has_trim()` and not `NOTRIM`).
    pub trim: bool,
    /// Max 512-byte TRIM pages per command (word 105; 0 = unspecified).
    pub trim_max_pages: u16,
    /// `ATA_QUIRK_MAX_TRIM_128M`: cap on sectors per TRIM, if any.
    pub trim_limit_sectors: Option<u64>,
    /// Reads of trimmed sectors return zeroes (device or quirk whitelist).
    pub zero_after_trim: bool,
    /// Link power management allowed on this device.
    pub lpm_ok: bool,
    /// Device-initiated power management allowed.
    pub dipm_ok: bool,
    /// The `XFER_*` mode programmed.
    pub xfer_mode: u8,
}

/// Linux `enum ata_lpm_policy`.
#[derive(Debug, Clone, Copy, PartialEq, Eq, PartialOrd, Ord)]
pub enum LpmPolicy {
    /// Keep firmware settings (`ATA_LPM_UNKNOWN`).
    Unknown,
    /// No power savings (`ATA_LPM_MAX_POWER`).
    MaxPower,
    /// HIPM to Partial (`ATA_LPM_MED_POWER`).
    MedPower,
    /// HIPM Partial, DIPM Partial and Slumber (`ATA_LPM_MED_POWER_WITH_DIPM`).
    MedPowerWithDipm,
    /// HIPM Partial and DevSleep, DIPM (`ATA_LPM_MIN_POWER_WITH_PARTIAL`).
    MinPowerWithPartial,
    /// HIPM Slumber and DevSleep, DIPM (`ATA_LPM_MIN_POWER`).
    MinPower,
}

/// `ATA_LPM_*` hints to `set_lpm`.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Default)]
pub struct LpmHints {
    /// `ATA_LPM_HIPM`: the HBA may initiate transitions (`ALPE`).
    pub hipm: bool,
    /// `ATA_LPM_WAKE_ONLY`: only wake the link (with `MaxPower`).
    pub wake_only: bool,
}

/// The attached device's power management capabilities, for `set_lpm`.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Default)]
pub struct LpmDevice {
    /// Device Initiated Power Management supported (`ata_id_has_dipm()`).
    pub dipm: bool,
    /// Device Sleep supported (`ATA_DFLAG_DEVSLP`).
    pub devslp: bool,
    /// DevSlp timing from the SATA Settings log page.
    pub devslp_timing: DevSlpTiming,
}

/// DevSlp timing variables (`dev->devslp_timing`, `ATA_LOG_DEVSLP_*`).
#[derive(Debug, Clone, Copy, PartialEq, Eq, Default)]
pub struct DevSlpTiming {
    /// Minimum DevSlp assertion time, ms (`ATA_LOG_DEVSLP_MDAT`).
    pub mdat: u8,
    /// DevSlp exit timeout, ms (`ATA_LOG_DEVSLP_DETO`).
    pub deto: u8,
    /// `ATA_LOG_DEVSLP_VALID`: the fields are meaningful.
    pub valid: bool,
}

// ---------------------------------------------------------------------------
// Error analysis
// ---------------------------------------------------------------------------

/// What to do about an [`ErrorSnapshot`]: the decisions of
/// `ahci_error_intr()`, `ata_eh_analyze_serror()` and
/// `ata_eh_analyze_tf()` as a value.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum Recovery {
    /// No error bit set; nothing to do.
    None,
    /// A non-NCQ command failed with a device error (`AC_ERR_DEV`): fail
    /// that command; the engine has halted on it, so
    /// [`Port::kick_engine`] (or a stop/start) before issuing more.
    DeviceError {
        /// The slot the HBA was executing (`PxCMD.CCS`).
        slot: Slot,
        /// `PxTFD` status.
        status: Status,
        /// `PxTFD` error.
        error: AtaError,
    },
    /// An NCQ command failed: [`Port::recover_ncq`] reads log page 10h.
    NcqError,
    /// Host bus / interface / unknown-FIS / HSM error: freeze and reset
    /// ([`Port::recover_reset`]). `hotplug` means a PhyRdy or connect
    /// change was also reported, so re-probe afterwards with
    /// [`DebounceTiming::HOTPLUG`].
    Reset {
        /// A hotplug event accompanied the error.
        hotplug: bool,
    },
    /// The link is not online and a presence change was reported: the
    /// device is gone (or arriving). Reset with hotplug timing and
    /// re-probe.
    LinkLost,
    /// `PxIS` read all ones (bits 21:8 are reserved, so no HBA reports
    /// it): the controller has left the bus. Stop using it; nothing
    /// the driver writes reaches it.
    Gone,
}

impl Recovery {
    /// Decide. `quirks` supplies `IGN_IRQ_IF_ERR` and `IGN_SERR_INTERNAL`.
    #[must_use]
    pub fn analyze(s: &ErrorSnapshot, quirks: Quirks) -> Self {
        if s.irq.raw() == u32::MAX {
            return Self::Gone;
        }
        let mut irq = s.irq;
        // "some controllers set IRQ_IF_ERR on device errors, ignore it"
        if quirks.contains(Quirks::IGN_IRQ_IF_ERR) {
            irq = irq.without(PortIrq::IFS);
        }
        let mut serr = s.serror;
        if irq.is_set(PortIrq::TFES) && quirks.contains(Quirks::IGN_SERR_INTERNAL) {
            serr = serr.without(SError::ERR_E);
        }
        // ata_eh_analyze_serror(): N/X are hotplug events on a host link.
        let hotplug = irq.is_set(PortIrq::PCS)
            || irq.is_set(PortIrq::PRCS)
            || serr.raw() & SError::HOTPLUG.raw() != 0;
        if hotplug && !s.sstatus.is_online() {
            return Self::LinkLost;
        }
        // ahci_error_intr(): host bus, interface fatal, unknown FIS, bad
        // PMP all set ATA_EH_RESET.
        let reset_bits = PortIrq(0)
            .with(PortIrq::HBFS, 1)
            .with(PortIrq::HBDS, 1)
            .with(PortIrq::IFS, 1)
            .with(PortIrq::UFS, 1)
            .with(PortIrq::IPMS, 1);
        if irq.raw() & reset_bits.raw() != 0 {
            return Self::Reset { hotplug };
        }
        // ata_eh_analyze_serror(): persistent/data -> ATA_BUS, protocol ->
        // HSM, internal -> SYSTEM; all reset.
        let serr_reset = SError(0)
            .with(SError::ERR_T, 1)
            .with(SError::ERR_C, 1)
            .with(SError::ERR_P, 1)
            .with(SError::ERR_E, 1);
        if serr.raw() & serr_reset.raw() != 0 {
            return Self::Reset { hotplug };
        }
        if hotplug {
            return Self::Reset { hotplug: true };
        }
        if irq.is_set(PortIrq::TFES) {
            if s.ncq_in_flight != 0 {
                // "There's no active qc on NCQ errors. It will be determined
                // by EH by reading log page 10h."
                return Self::NcqError;
            }
            let status = Status(s.tfd.status());
            let error = AtaError(s.tfd.error());
            // ata_eh_analyze_tf(): BSY/DRQ with ERR is an HSM violation;
            // ICRC is an ATA bus error; both reset.
            if status.is_hsm_violation() || error.is_interface_crc() {
                return Self::Reset { hotplug: false };
            }
            return Self::DeviceError {
                slot: Slot(s.ccs),
                status,
                error,
            };
        }
        Self::None
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn for_pci_reads_the_key_from_config_space() {
        use crate::quirks::{PciId, class};
        use sim::pci::ConfigBytes;
        let ich9 = PciId::new(0x8086, 0x2922);
        let pci = ConfigBytes::new()
            .with_id(ich9)
            .with_class(class::SATA_AHCI)
            .with_revision(2)
            .with_subsystem(PciId::new(0x1af4, 0x1100));
        let key = PciKey::read_from(&pci);
        assert_eq!(key.id, ich9);
        assert_eq!(key.class, class::SATA_AHCI);
        assert_eq!(key.subsystem, PciId::new(0x1af4, 0x1100));
        assert_eq!(key.revision, 2);
        let cfg = Config::for_pci(key).expect("ahci_pci_tbl binds ICH9");
        assert_eq!(cfg.quirks, Quirks::INTEL_PCS_QUIRK);
        assert_eq!(cfg.timeouts, Timeouts::LINUX);
        assert_eq!(cfg.retries, Retries::LINUX);
        // An unknown id binds through the AHCI class row, and only through it.
        let generic = ConfigBytes::new()
            .with_id(PciId::new(0x1234, 0x5678))
            .with_class(class::SATA_AHCI);
        assert!(Config::for_pci(PciKey::read_from(&generic)).is_some());
        let not_ahci = ConfigBytes::new().with_id(PciId::new(0x1234, 0x5678));
        assert!(Config::for_pci(PciKey::read_from(&not_ahci)).is_none());
    }
    use crate::regs::Tfd;

    fn snap() -> ErrorSnapshot {
        ErrorSnapshot {
            irq: PortIrq(0),
            serror: SError(0),
            tfd: Tfd(0x50),
            sstatus: SStatus(0x133),
            ci: 0,
            sact: 0,
            ccs: 0,
            in_flight: 0,
            ncq_in_flight: 0,
        }
    }

    #[test]
    fn analyze_decisions() {
        let q = Quirks::NONE;
        assert_eq!(Recovery::analyze(&snap(), q), Recovery::None);
        // non-NCQ taskfile error: the active slot
        let s = ErrorSnapshot {
            irq: PortIrq(0).with(PortIrq::TFES, 1),
            tfd: Tfd(0x0451),
            ccs: 3,
            in_flight: 1 << 3,
            ..snap()
        };
        assert_eq!(
            Recovery::analyze(&s, q),
            Recovery::DeviceError {
                slot: Slot(3),
                status: Status(0x51),
                error: AtaError(0x04)
            }
        );
        // same with NCQ in flight
        let s = ErrorSnapshot {
            ncq_in_flight: 0x5,
            ..s
        };
        assert_eq!(Recovery::analyze(&s, q), Recovery::NcqError);
        // HSM violation (BSY with ERR) resets
        let s = ErrorSnapshot {
            tfd: Tfd(0x04d1),
            ncq_in_flight: 0,
            ..s
        };
        assert_eq!(Recovery::analyze(&s, q), Recovery::Reset { hotplug: false });
        // ICRC resets
        let s = ErrorSnapshot {
            tfd: Tfd(0x8451),
            ..s
        };
        assert_eq!(Recovery::analyze(&s, q), Recovery::Reset { hotplug: false });
        // interface fatal error resets; ignored with IGN_IRQ_IF_ERR
        let s = ErrorSnapshot {
            irq: PortIrq(0).with(PortIrq::IFS, 1),
            ..snap()
        };
        assert_eq!(Recovery::analyze(&s, q), Recovery::Reset { hotplug: false });
        assert_eq!(
            Recovery::analyze(&s, Quirks::IGN_IRQ_IF_ERR),
            Recovery::None
        );
        // internal SError resets unless IGN_SERR_INTERNAL with a TF error
        let s = ErrorSnapshot {
            irq: PortIrq(0).with(PortIrq::TFES, 1),
            serror: SError::INTERNAL,
            tfd: Tfd(0x0451),
            ..snap()
        };
        assert_eq!(Recovery::analyze(&s, q), Recovery::Reset { hotplug: false });
        assert!(matches!(
            Recovery::analyze(&s, Quirks::IGN_SERR_INTERNAL),
            Recovery::DeviceError { .. }
        ));
        // PhyRdy change with the link gone
        let s = ErrorSnapshot {
            irq: PortIrq(0).with(PortIrq::PRCS, 1),
            sstatus: SStatus(0),
            ..snap()
        };
        assert_eq!(Recovery::analyze(&s, q), Recovery::LinkLost);
        // PhyRdy change with the link back: reset with hotplug timing
        let s = ErrorSnapshot {
            sstatus: SStatus(0x133),
            ..s
        };
        assert_eq!(Recovery::analyze(&s, q), Recovery::Reset { hotplug: true });
        // host bus error plus connect change
        let s = ErrorSnapshot {
            irq: PortIrq(0).with(PortIrq::HBFS, 1).with(PortIrq::PCS, 1),
            ..snap()
        };
        assert_eq!(Recovery::analyze(&s, q), Recovery::Reset { hotplug: true });
    }

    #[test]
    fn timeouts_are_linux() {
        let t = Timeouts::LINUX;
        assert_eq!(t.hba_reset, Bound::new(s(1), ms(10)));
        assert_eq!(t.engine_stop, Bound::new(ms(500), ms(1)));
        assert_eq!(t.fis_rx_stop, Bound::new(s(1), ms(10)));
        assert_eq!(t.debounce_for(Debounce::Hotplug), DebounceTiming::HOTPLUG);
        assert_eq!(
            t.debounce_for(Debounce::hotplug(false)),
            DebounceTiming::NORMAL
        );
        assert_eq!(Retries::LINUX.ahci_enable, 5);
        assert_eq!(
            t.reset_deadlines.map(|d| d.as_millis()),
            [10_000, 10_000, 35_000, 5_000]
        );
        assert_eq!(DebounceTiming::NORMAL.interval, Duration::from_millis(5));
        assert_eq!(DebounceTiming::HOTPLUG.duration, Duration::from_millis(500));
        assert_eq!(DebounceTiming::LONG.timeout, Duration::from_secs(5));
        assert!(LpmPolicy::MinPower > LpmPolicy::MaxPower);
    }
}
