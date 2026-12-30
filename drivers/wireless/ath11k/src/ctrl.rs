//! The control path: [`Config`] (the id-table row, the MHI parameters,
//! timeouts, retries), the lifecycle [`State`], and [`Controller`]: SoC
//! identification, the PCIe software reset (`ath11k_pci_sw_reset()`), the
//! firmware boot over MHI (`ath11k_pci_power_up()` → `ath11k_mhi_start()`),
//! Copy Engine ring setup (`ath11k_ce_init_pipes()`), the QMI bring-up to
//! firmware running (`boot.rs`), the HTC/WMI handshake, power-down, and the crash path
//! (`MHI_CB_EE_RDDM` → dump → reset).
//!
//! | Here | Linux |
//! |------|-------|
//! | [`Controller::new`] | `ath11k_pci_probe()` up to `ath11k_pci_claim()` (no I/O) |
//! | [`Controller::init_pci`] | `ath11k_pci_aspm_disable()`, `ath11k_pci_msi_enable()` |
//! | [`Controller::identify`] | `ath11k_pci_read_hw_version()` and the `hw_rev` ladder of `ath11k_pci_probe()` |
//! | [`Controller::power_up`] | `ath11k_pci_power_up()`: `ath11k_pci_sw_reset(true)`, `ath11k_mhi_start()`, `ath11k_pci_select_static_window()` |
//! | [`Controller::power_down`] | `ath11k_pci_power_down()` |
//! | [`Controller::tx_pipe`] / [`rx_pipe`](Controller::rx_pipe) | `ath11k_ce_init_ring()` + `ath11k_hal_srng_setup()` |
//! | [`Controller::qmi_bring_up`] (in [`crate::boot`]) | `ath11k_qmi_event_server_arrive()` … `ATH11K_QMI_EVENT_FW_READY` → `ath11k_qmi_firmware_start()` |
//! | [`Controller::htc_bring_up`] | `ath11k_htc_wait_target()`, `ath11k_htc_connect_service()` (WMI), `ath11k_htc_start()` |
//! | [`Controller::wmi_init`] | `ath11k_wmi_wait_for_service_ready()`, `ath11k_wmi_cmd_init()`, `ath11k_wmi_wait_for_unified_ready()` |
//! | [`Controller::on_irq`] / [`escalation`] | `mhi_intvec_threaded_handler()` → `ath11k_mhi_op_status_cb()` → `reset_work` |
//! | [`Controller::collect_dump`] | `ath11k_mhi_coredump()` / `mhi_download_rddm_image()` |

use core::time::Duration;

use hw::pci::pcie::ExpCap;
use hw::pci::{PCI_CAP_ID_MSI, PciKey};
use hw::time::{ms, s};
use hw::wait::{Bound, Paced};
use hw::{Barrier, Diag, DmaBuffer, Hal, Mmio, PciConfig, Segment, lifecycle, log};
use mhi::{Ee, Host, Image, MhiState};

use crate::ce::{RxPipe, TxPipe};
use crate::error::{Error, Fault, Invalid, Result, Unsupported, Wait, from_mhi};
use crate::hal::{self, CeRing, RingParams, ShadowPlan, Step};
use crate::link::Link;
use crate::mhi_cfg;
use crate::quirks::{self, Board, Bus, Chip, HwRev};
use crate::regs::{
    self, ACCESS_ALWAYS_OFF, PCIE_RXVECDB, PCIE_RXVECSTATUS, PCIE_SOC_GLOBAL_RESET,
    PCIE_SOC_WAKE_PCIE_LOCAL_REG, PCIE_TXVECDB, PCIE_TXVECSTATUS, SocHwVersion, soc,
};
use crate::window::Bar;
use crate::wire::board::Source;
use crate::wire::qmi::{HOST_BUILD_TYPE_SECONDARY, PhyCap, Platform, TargetCap};
use crate::wire::wmi::{self, ReadyEvent};

/// `MHISTATUS` (BAR offset; `ath11k/mhi.h`).
const MHISTATUS: usize = 0x48;
/// `MHICTRL`.
const MHICTRL: usize = 0x38;
/// `MHICTRL_RESET_MASK`.
const MHICTRL_RESET_MASK: u32 = 0x2;
/// `PCIE_SOC_GLOBAL_RESET_V`.
const PCIE_SOC_GLOBAL_RESET_V: u32 = 1;

/// Every bounded wait and fixed delay, with Linux's values.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct Timeouts {
    /// `ath11k_pci_sw_reset()`: `mdelay(100)` before anything.
    pub sw_reset: Duration,
    /// `ath11k_pci_enable_ltssm()`: `mdelay(5)` between tries on a dead
    /// link, and after the hot reset.
    pub ltssm: Duration,
    /// `ath11k_pci_set_link_reg()`: ten tries `mdelay(2)` apart.
    pub link_reg: Bound,
    /// `mdelay(10)` around the global reset and the debug registers, and
    /// after `MHICTRL_RESET` (`ath11k_mhi_set_mhictrl_reset()`).
    pub reset_settle: Duration,
    /// `ath11k_pci_force_wake()`: `mdelay(5)`.
    pub force_wake: Duration,
    /// The WLFW server's announcement, every QMI response
    /// (`ATH11K_QMI_WLANFW_TIMEOUT_MS`), and the memory request and memory
    /// ready indications (Linux waits for those without a bound).
    pub qmi: Bound,
    /// `FW_READY` after `M3_INFO` (Linux waits on its event queue without a
    /// bound; the QMI bound here).
    pub fw_ready: Bound,
    /// `WLAN_COLD_BOOT_CAL_TIMEOUT`: the whole cold-boot calibration.
    pub calibration: Bound,
    /// HTC READY (`ATH11K_HTC_WAIT_TIMEOUT_HZ`, twice: wait, then poll
    /// the pipes and wait again).
    pub htc_ready: Bound,
    /// A service connect (`ATH11K_HTC_CONN_SVC_TIMEOUT_HZ`).
    pub htc_connect: Bound,
    /// A WMI event (`WMI_SERVICE_READY_TIMEOUT_HZ`).
    pub wmi_event: Bound,
    /// Room to send a WMI command (`WMI_SEND_TIMEOUT_HZ`).
    pub wmi_send: Bound,
}

impl Timeouts {
    /// The Linux values; event waits poll every millisecond.
    pub const LINUX: Self = Self {
        sw_reset: ms(100),
        ltssm: ms(5),
        link_reg: Bound::new(ms(20), ms(2)),
        reset_settle: ms(10),
        force_wake: ms(5),
        qmi: Bound::new(s(10), ms(1)),
        fw_ready: Bound::new(s(10), ms(1)),
        calibration: Bound::new(s(60), ms(10)),
        htc_ready: Bound::new(s(2), ms(1)),
        htc_connect: Bound::new(s(1), ms(1)),
        wmi_event: Bound::new(s(5), ms(1)),
        wmi_send: Bound::new(s(3), ms(1)),
    };
}

/// Every retry count, with Linux's values.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct Retries {
    /// `ath11k_pci_enable_ltssm()`: writes of `PARM_LTSSM_VALUE` (5).
    pub ltssm: u32,
    /// Memory requests answered before giving up. Linux answers every
    /// `REQUEST_MEM_IND`; the firmware sends at most two (its big blocks,
    /// then the small chunks after a "delayed" answer).
    pub mem_requests: u32,
}

impl Retries {
    /// The Linux values.
    pub const LINUX: Self = Self {
        ltssm: 5,
        mem_requests: 4,
    };
}

/// What the controller is attached with.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct Config {
    /// What the function is.
    pub key: PciKey,
    /// Its id-table entry.
    pub board: Board,
    /// The MHI parameters (`ath11k_mhi_register()`).
    pub mhi: mhi::Config,
    /// The MSI address and first data word, when interrupts are used
    /// (`ath11k_pcic_get_msi_address()`, `ep_base_data`); `None`: the CE
    /// rings raise no MSI and are polled.
    pub msi: Option<(u64, u32)>,
    /// WMI control endpoints to connect (`wmi_ep_count`; `None`: the
    /// row's `max_radios` for multi-pdev chips, one for single-pdev).
    pub wmi_ep_count: Option<u8>,
    /// The host version string sent in `WLAN_CFG`.
    pub host_version: &'static str,
    /// ath12k `ATH12K_QMI_MEMORY_MODE_LOW_512_M` (`ath12k_core_get_memory_mode()`:
    /// a host with under 512 MiB): `HOST_CAP`'s `mem_cfg_mode` on QCN9274.
    pub low_mem: bool,
    /// ath12k QCN9274: `firmware-N.bin` advertises `ATH12K_FW_FEATURE_MLO`
    /// (the caller parses the container); `HOST_CAP` then carries the MLO
    /// fields. WCN7850 learns it from `PHY_CAP` instead.
    pub fw_mlo: bool,
    /// Peach: what `cnss2` tells the firmware about the platform in
    /// `HOST_CAP`. The other chips are sent none of it.
    pub platform: Platform<'static>,
    /// The wait bounds.
    pub timeouts: Timeouts,
    /// The retry counts.
    pub retries: Retries,
}

impl Config {
    /// Linux's defaults for a function in `ath11k_pci_id_table` or
    /// `ath12k_wifi7_pci_id_table`; `None` when neither binds. Callers
    /// write `Config::for_pci(PciKey::read_from(&cfg))`.
    #[must_use]
    pub fn for_pci(key: PciKey) -> Option<Self> {
        let board = quirks::board_for(key)?;
        let (table, timeout) = match board {
            Board::Qca6390 | Board::Wcn6855 => (quirks::MhiTable::Qca6390, 20_000),
            Board::Qcn9074 => (quirks::MhiTable::Qcn9074, 20_000),
            Board::Wcn7850 | Board::Qcc2072 => (quirks::MhiTable::Wcn7850, 90_000),
            Board::Qcn9274 => (quirks::MhiTable::Qcn9274, 90_000),
            Board::Peach => (quirks::MhiTable::Peach, 10_000),
        };
        Some(Self {
            key,
            board,
            mhi: mhi_cfg::mhi_config(table, timeout, regs::BAR_LEN),
            msi: None,
            wmi_ep_count: None,
            host_version: "WIN",
            low_mem: false,
            fw_mlo: false,
            platform: Platform {
                wake_msi: None,
                name: None,
                build_type: Some(HOST_BUILD_TYPE_SECONDARY),
                memory: None,
            },
            timeouts: Timeouts::LINUX,
            retries: Retries::LINUX,
        })
    }
}

/// The device's lifecycle.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum State {
    /// Attached; nothing touched.
    New,
    /// The SoC version picked the chip row.
    Identified,
    /// The PCIe software reset ran (`ath11k_pci_sw_reset()`).
    Reset,
    /// MHI took the firmware to mission mode.
    Booted,
    /// The QMI boot finished: `FW_READY`, then the CE layout and mission
    /// mode sent.
    FwReady,
    /// HTC and WMI are up.
    Running,
    /// Powered down.
    Off,
    /// The firmware crashed (SYS_ERR / RDDM).
    Crashed,
    /// A step failed or the device left the bus.
    Failed,
}

hw::staged! {
    State {
        New => Attached,
        Identified => Attached,
        Reset => Reset,
        Booted => Handoff,
        FwReady => Configured,
        Running => Running,
        Off => Stopped,
        Crashed => Failed,
        Failed => Failed,
    }
}

/// What the driver learns at run time.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Default)]
pub struct Detected {
    /// `TCSR_SOC_HW_VERSION` (major, minor).
    pub soc_version: (u8, u8),
    /// `TCSR_SOC_HW_SUB_VER`, when read.
    pub sub_version: u32,
    /// `PCI_EXP_LNKCTL_ASPMC` before [`Controller::init_pci`] cleared it.
    pub aspm: Option<u16>,
    /// The EE MHI reached.
    pub ee: Option<Ee>,
    /// `PARM_LTSSM` never read back as written.
    pub ltssm_unstable: bool,
    /// The WMI ready event.
    pub ready: Option<ReadyEvent>,
    /// `CAP`: chip and board ids, firmware version (`struct target_info`).
    pub target: TargetCap,
    /// `CAP`'s `fw_caps`.
    pub fw_caps: u64,
    /// ath12k `PHY_CAP`, when the firmware answered it.
    pub phy: Option<PhyCap>,
    /// `ab->qmi.num_radios` (ath12k: `PHY_CAP` or `def_num_link`).
    pub num_radios: u8,
    /// `HOST_CAP` advertised MLO (ath12k).
    pub mlo: bool,
    /// Where the board data came from.
    pub board: Option<Source>,
    /// `ab->qmi.cal_done`: `FW_READY` came once (sent in `HOST_CAP` from
    /// then on).
    pub cal_done: bool,
    /// "Delayed" memory answers given in the last bring-up.
    pub mem_delays: u32,
}

/// What the firmware left when it stopped.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct CrashInfo {
    /// The EE (`RDDM` after a crash with dump support).
    pub ee: Ee,
    /// `MHISTATUS.MHISTATE`.
    pub mhi_state: MhiState,
    /// `MHISTATUS.SYSERR`.
    pub syserr: bool,
    /// `BHI_ERRCODE`, `BHI_ERRDBG1..3` (`mhi_fw_load_error_dump()`).
    pub bhi: mhi::BhiError,
    /// `PCIE_Q6_COOKIE_ADDR`.
    pub q6_cookie: u32,
}

/// What Linux does next after an error or interrupt.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum Escalation {
    /// Nothing: the error concerns the call alone, or the device is gone.
    None,
    /// The firmware crashed into RDDM: [`Controller::collect_dump`], then
    /// [`Restart`](Self::Restart) (`ath11k_mhi_op_status_cb(MHI_CB_EE_RDDM)`
    /// → `reset_work`: `ath11k_core_reset()` with a coredump).
    CollectDump,
    /// `ath11k_core_reset()`: [`Controller::power_down`], then the whole
    /// bring-up again.
    Restart,
}

/// The pure decision behind Linux's error paths.
#[must_use]
pub const fn escalation(e: &Error) -> Escalation {
    match e {
        Error::Device(Fault::Mhi(m)) => match m.escalation {
            mhi::Escalation::None => Escalation::None,
            mhi::Escalation::Rddm => Escalation::CollectDump,
            mhi::Escalation::Recover | mhi::Escalation::PowerCycle => Escalation::Restart,
        },
        Error::Device(Fault::Crashed) => Escalation::CollectDump,
        Error::Timeout {
            waiting_for:
                Wait::MissionMode
                | Wait::QmiServer
                | Wait::QmiResponse
                | Wait::MemRequest
                | Wait::MemReady
                | Wait::FwReady
                | Wait::HtcReady
                | Wait::HtcConnect
                | Wait::WmiEvent,
            ..
        }
        | Error::Device(
            Fault::QmiResult { .. }
            | Fault::MemRequests(_)
            | Fault::HtcConnect { .. }
            | Fault::HtcCredits,
        ) => Escalation::Restart,
        _ => Escalation::None,
    }
}

/// One ath11k/ath12k PCIe function: the BAR with its window, the MHI
/// host, the chip row once identified, and the lifecycle. The Copy Engine
/// pipes ([`Link`]) and the QMI channels ([`QmiLink`](crate::QmiLink)) are separate
/// values the caller owns.
#[derive(Debug)]
pub struct Controller<M, D, const E: usize = 2> {
    bar: Bar<M>,
    pub(crate) mhi: Host<M, D, E>,
    pub(crate) cfg: Config,
    chip: Option<&'static Chip>,
    pub(crate) shadow: Option<ShadowPlan>,
    pub(crate) state: State,
    pub(crate) detected: Detected,
    /// `ATH11K_FLAG_DEVICE_INIT_DONE`: SoC accesses beyond
    /// `ACCESS_ALWAYS_OFF` take a wake vote on chips that need one.
    pub(crate) init_done: bool,
}

impl<M: Mmio + Clone, D: DmaBuffer, const E: usize> Controller<M, D, E> {
    /// Attach: BAR0 (`mmio`), and the MHI context, command ring and event
    /// ring buffers. Touches nothing.
    pub fn new(mmio: M, ctx: D, cmd: D, event_rings: [D; E], cfg: Config) -> Result<Self> {
        let map = quirks::chip(match cfg.board {
            Board::Qca6390 => HwRev::Qca6390Hw20,
            Board::Wcn6855 => HwRev::Wcn6855Hw20,
            Board::Qcn9074 => HwRev::Qcn9074Hw10,
            Board::Wcn7850 => HwRev::Wcn7850Hw20,
            Board::Qcn9274 => HwRev::Qcn9274Hw20,
            Board::Qcc2072 => HwRev::Qcc2072Hw10,
            Board::Peach => HwRev::PeachHw20,
        })
        .window_map();
        let host = Host::new(mmio.clone(), ctx, cmd, event_rings, cfg.mhi)
            .map_err(|e| from_mhi(e, mhi::Escalation::None))?;
        Ok(Self {
            bar: Bar::new(mmio, map, cfg.board.window_reg()),
            mhi: host,
            cfg,
            chip: None,
            shadow: None,
            state: State::New,
            detected: Detected::default(),
            init_done: false,
        })
    }

    /// The configuration.
    pub const fn config(&self) -> &Config {
        &self.cfg
    }
    /// The lifecycle state.
    pub const fn state(&self) -> State {
        self.state
    }
    /// What was learnt.
    pub const fn detected(&self) -> &Detected {
        &self.detected
    }
    /// The chip row, once identified.
    pub const fn chip(&self) -> Option<&'static Chip> {
        self.chip
    }
    /// The shadow-register plan (chips with shadow registers).
    pub const fn shadow_plan(&self) -> Option<&ShadowPlan> {
        self.shadow.as_ref()
    }
    /// The BAR register handle (for the data path's doorbells).
    pub const fn mmio(&self) -> &M {
        self.bar.mmio()
    }
    /// The MHI host.
    pub const fn mhi(&self) -> &Host<M, D, E> {
        &self.mhi
    }
    /// The MHI host, mutably (QMI runs over its channels).
    pub fn mhi_mut(&mut self) -> &mut Host<M, D, E> {
        &mut self.mhi
    }

    pub(crate) fn chip_or(&self) -> Result<&'static Chip> {
        self.chip.ok_or_else(|| Invalid::State.into())
    }

    fn mhi_err(&self, e: mhi::Error) -> Error {
        from_mhi(e, self.mhi.escalation(&e))
    }

    // ------------------------------------------------------------------
    // Configuration space
    // ------------------------------------------------------------------

    /// `ath11k_pci_aspm_disable()` and `ath11k_pci_msi_enable()`: clear
    /// `PCI_EXP_LNKCTL_ASPMC` (remembering it; "Disable ASPM during
    /// firmware download due to problems switching to AMSS state") and set
    /// `PCI_MSI_FLAGS_ENABLE`.
    pub fn init_pci<C: PciConfig + ?Sized>(&mut self, pci: &C) {
        if let Some(exp) = ExpCap::find(pci) {
            let l = exp.lnkctl(pci);
            self.detected.aspm = Some(l.get(hw::pci::pcie::Lnkctl::ASPMC));
            exp.modify_lnkctl(pci, |l| l.with(hw::pci::pcie::Lnkctl::ASPMC, 0));
        }
        if let Some(c) = pci.find_capability(PCI_CAP_ID_MSI) {
            let at = u16::from(c.offset) + 2;
            pci.write16(at, pci.read16(at) | 1);
        }
    }

    /// `ath11k_pci_aspm_restore()` (from `ath11k_pci_start()`, only with
    /// several MSI vectors: "MHI register reading in M2 causes system
    /// hang").
    pub fn restore_aspm<C: PciConfig + ?Sized>(&mut self, pci: &C) {
        if let (Some(exp), Some(v)) = (ExpCap::find(pci), self.detected.aspm.take()) {
            exp.modify_lnkctl(pci, |l| l.with(hw::pci::pcie::Lnkctl::ASPMC, v));
        }
    }

    // ------------------------------------------------------------------
    // Register access
    // ------------------------------------------------------------------

    /// `ath11k_pcic_read32()`: through the window, with an MHI wake vote
    /// once firmware is up on chips that need one.
    pub fn read32<B: Barrier + ?Sized>(&mut self, b: &B, offset: u32) -> u32 {
        let wake = self.needs_wake(offset);
        if wake {
            self.mhi.wake_get(b, true);
        }
        let v = self.bar.read32(offset);
        if wake {
            self.mhi.wake_put(b, false);
        }
        v
    }

    /// `ath11k_pcic_write32()`.
    pub fn write32<B: Barrier + ?Sized>(&mut self, b: &B, offset: u32, value: u32) {
        let wake = self.needs_wake(offset);
        if wake {
            self.mhi.wake_get(b, true);
        }
        self.bar.write32(offset, value);
        if wake {
            self.mhi.wake_put(b, false);
        }
    }

    fn needs_wake(&self, offset: u32) -> bool {
        self.init_done
            && offset >= ACCESS_ALWAYS_OFF
            && self.chip.is_some_and(|c| c.wake_for_access)
    }

    fn read_checked<B: Barrier + ?Sized>(&mut self, b: &B, offset: u32) -> Result<u32> {
        match self.read32(b, offset) {
            u32::MAX => Err(Error::Gone),
            v => Ok(v),
        }
    }

    // ------------------------------------------------------------------
    // Identification
    // ------------------------------------------------------------------

    /// The SoC-version ladder of `ath11k_pci_probe()`: read
    /// `TCSR_SOC_HW_VERSION` (and `TCSR_SOC_HW_SUB_VER` for WCN6855
    /// hw2.1), pick the chip row.
    pub fn identify<H: Diag + Barrier + ?Sized>(&mut self, hal: &H) -> Result<&'static Chip> {
        let (mut major, mut minor, mut sub) = (0, 0, 0);
        if self.cfg.board.reads_version() {
            let v = SocHwVersion(self.read_checked(hal, regs::TCSR_SOC_HW_VERSION.offset as u32)?);
            major = v.get(SocHwVersion::MAJOR) as u8;
            minor = v.get(SocHwVersion::MINOR) as u8;
            if self.cfg.board == Board::Wcn6855 && matches!(minor, 0x10 | 0x11) {
                sub = self.read_checked(hal, soc::TCSR_SOC_HW_SUB_VER)?;
            }
        }
        let rev = quirks::identify(self.cfg.board, major, minor, sub).map_err(Unsupported::Soc)?;
        let chip = quirks::chip(rev);
        if chip.bus != Bus::Pci {
            return Err(Unsupported::Bus.into());
        }
        self.detected.soc_version = (major, minor);
        self.detected.sub_version = sub;
        self.chip = Some(chip);
        self.shadow = ShadowPlan::for_chip(chip);
        self.bar = Bar::new(self.bar.mmio().clone(), chip.window_map(), chip.window_reg);
        lifecycle::enter(hal, &mut self.state, State::Identified);
        log!(hal, Info, "{} (soc {}.{:#x})", chip.name, major, minor);
        Ok(chip)
    }

    // ------------------------------------------------------------------
    // Reset and power
    // ------------------------------------------------------------------

    /// `ath11k_pci_sw_reset()`: on power-up the link fix-ups (LTSSM, hot
    /// reset, interrupt clear, QFPROM power, L1SS PHY values), then always
    /// the BHIe vector clear, the debug registers, the SoC global reset and
    /// `MHICTRL_RESET`.
    pub async fn sw_reset<H: Hal + ?Sized>(&mut self, hal: &H, power_on: bool) -> Result<()> {
        let t = self.cfg.timeouts;
        let chip = self.chip_or()?;
        hal.sleep(t.sw_reset).await;
        if power_on {
            self.enable_ltssm(hal).await?;
            // "This is a WAR for PCIE Hotreset."
            self.write32(hal, soc::PCIE_PCIE_INT_ALL_CLEAR, soc::PCIE_INT_CLEAR_ALL);
            let v = self.read_checked(hal, soc::WLAON_QFPROM_PWR_CTRL_REG)?;
            self.write32(
                hal,
                soc::WLAON_QFPROM_PWR_CTRL_REG,
                v & !soc::QFPROM_PWR_CTRL_VDD4BLOW_MASK,
            );
            if chip.fix_l1ss {
                // linux: ath11k_pci_fix_l1ss() result ignored in ath11k_pci_sw_reset()
                let r = self.fix_l1ss(hal, chip).await;
                hw::ignore(hal, Wait::LinkReg, r);
            }
        }
        // ath11k_mhi_clear_vector()
        let m = self.bar.mmio().clone();
        m.write(PCIE_TXVECDB, 0);
        m.write(PCIE_TXVECSTATUS, 0);
        m.write(PCIE_RXVECDB, 0);
        m.write(PCIE_RXVECSTATUS, 0);
        self.clear_dbg_registers(hal).await?;
        self.soc_global_reset(hal).await?;
        // ath11k_mhi_set_mhictrl_reset(): "After SOC_GLOBAL_RESET, MHISTATUS
        // may still have SYSERR bit set and thus need to set MHICTRL_RESET
        // to clear SYSERR."
        if m.read32(MHISTATUS) == u32::MAX {
            return Err(Error::Gone);
        }
        m.write32(MHICTRL, MHICTRL_RESET_MASK);
        hal.sleep(t.reset_settle).await;
        lifecycle::enter(hal, &mut self.state, State::Reset);
        Ok(())
    }

    /// `ath11k_pci_enable_ltssm()`.
    async fn enable_ltssm<H: Hal + ?Sized>(&mut self, hal: &H) -> Result<()> {
        let t = self.cfg.timeouts;
        let mut v = self.read32(hal, soc::PCIE_PCIE_PARF_LTSSM);
        let mut tries = 0;
        // "PCIE link seems very unstable after the Hot Reset"
        while v != soc::PARM_LTSSM_VALUE && tries < self.cfg.retries.ltssm {
            if v == u32::MAX {
                hal.sleep(t.ltssm).await;
            }
            self.write32(hal, soc::PCIE_PCIE_PARF_LTSSM, soc::PARM_LTSSM_VALUE);
            v = self.read32(hal, soc::PCIE_PCIE_PARF_LTSSM);
            tries += 1;
        }
        self.detected.ltssm_unstable = v != soc::PARM_LTSSM_VALUE;
        if v == u32::MAX {
            return Err(Error::Gone);
        }
        let hot_rst = self.chip_or()?.gcc_gcc_pcie_hot_rst;
        let v = self.read_checked(hal, hot_rst)?;
        self.write32(hal, hot_rst, v | soc::GCC_GCC_PCIE_HOT_RST_VAL);
        let _ = self.read32(hal, hot_rst);
        hal.sleep(t.ltssm).await;
        Ok(())
    }

    /// `ath11k_pci_set_link_reg()`: write until `(v & mask) == value`.
    async fn set_link_reg<H: Hal + ?Sized>(
        &mut self,
        hal: &H,
        offset: u32,
        value: u32,
        mask: u32,
    ) -> Result<()> {
        let v = self.read_checked(hal, offset)?;
        if v & mask == value {
            return Ok(());
        }
        let mut w = Paced::start(hal, Wait::LinkReg, self.cfg.timeouts.link_reg);
        let mut v = v;
        loop {
            self.write32(hal, offset, (v & !mask) | value);
            v = self.read_checked(hal, offset)?;
            if v & mask == value {
                w.ready(());
                return Ok(());
            }
            w.not_yet(v).await?;
        }
    }

    /// `ath11k_pci_fix_l1ss()`.
    async fn fix_l1ss<H: Hal + ?Sized>(&mut self, hal: &H, chip: &Chip) -> Result<()> {
        let r = chip.regs;
        self.set_link_reg(
            hal,
            r.pcie_qserdes_sysclk_en_sel,
            soc::PCIE_QSERDES_COM_SYSCLK_EN_SEL_VAL,
            soc::PCIE_QSERDES_COM_SYSCLK_EN_SEL_MSK,
        )
        .await?;
        let base = r.pcie_pcs_osc_dtct_config_base;
        let m = soc::PCIE_PCS_OSC_DTCT_CONFIG_MSK;
        self.set_link_reg(hal, base, soc::PCIE_PCS_OSC_DTCT_CONFIG1_VAL, m)
            .await?;
        self.set_link_reg(hal, base + 0x4, soc::PCIE_PCS_OSC_DTCT_CONFIG2_VAL, m)
            .await?;
        self.set_link_reg(hal, base + 0xc, soc::PCIE_PCS_OSC_DTCT_CONFIG4_VAL, m)
            .await
    }

    /// `ath11k_pci_clear_dbg_registers()`.
    async fn clear_dbg_registers<H: Hal + ?Sized>(&mut self, hal: &H) -> Result<()> {
        let t = self.cfg.timeouts.reset_settle;
        let _cookie = self.read32(hal, soc::PCIE_Q6_COOKIE_ADDR);
        let _ = self.read32(hal, soc::WLAON_WARM_SW_ENTRY);
        hal.sleep(t).await;
        // "write 0 to WLAON_WARM_SW_ENTRY to prevent Q6 from continuing
        // warm path and entering dead loop."
        self.write32(hal, soc::WLAON_WARM_SW_ENTRY, 0);
        hal.sleep(t).await;
        let _ = self.read32(hal, soc::WLAON_WARM_SW_ENTRY);
        // "A read clear register. clear the register to prevent Q6 from
        // entering wrong code path."
        if self.read32(hal, soc::WLAON_SOC_RESET_CAUSE_REG) == u32::MAX {
            return Err(Error::Gone);
        }
        Ok(())
    }

    /// `ath11k_pci_soc_global_reset()`, then `ath11k_pci_restore_window()`.
    async fn soc_global_reset<H: Hal + ?Sized>(&mut self, hal: &H) -> Result<()> {
        let t = self.cfg.timeouts.reset_settle;
        let m = self.bar.mmio().clone();
        let v = m.read(PCIE_SOC_GLOBAL_RESET);
        if v == u32::MAX {
            return Err(Error::Gone);
        }
        m.write(PCIE_SOC_GLOBAL_RESET, v | PCIE_SOC_GLOBAL_RESET_V);
        let _ = m.read(PCIE_SOC_GLOBAL_RESET);
        hal.sleep(t).await;
        // "Need to toggle V bit back otherwise stuck in reset status"
        m.write(PCIE_SOC_GLOBAL_RESET, v & !PCIE_SOC_GLOBAL_RESET_V);
        let _ = m.read(PCIE_SOC_GLOBAL_RESET);
        hal.sleep(t).await;
        if m.read(PCIE_SOC_GLOBAL_RESET) == u32::MAX {
            log!(hal, Warn, "link down error during global reset");
            return Err(Error::Gone);
        }
        self.bar.restore();
        Ok(())
    }

    /// `ath11k_pci_power_up()`: window back to 0, the software reset, the
    /// MHI boot to mission mode (`mhi_prepare_for_power_up()`,
    /// `mhi_sync_power_up()`), the static windows. Call
    /// [`init_pci`](Self::init_pci) first (ASPM off, MSI on). `image` is
    /// the firmware the caller placed in DMA memory: the SBL segment for
    /// BHI and the BHIe segments with their vector table.
    ///
    /// A chip whose row says [`power_cycled`](Chip::power_cycled) (Peach)
    /// gets no software reset: the caller has just powered it up, and it
    /// is in PBL.
    pub async fn power_up<H: Hal + ?Sized, D2: DmaBuffer>(
        &mut self,
        hal: &H,
        image: &mut Image<'_, D2>,
    ) -> Result<Ee> {
        let r = self.power_up_inner(hal, image).await;
        let to = match &r {
            Ok(_) => State::Booted,
            Err(_) => State::Failed,
        };
        lifecycle::enter(hal, &mut self.state, to);
        r
    }

    async fn power_up_inner<H: Hal + ?Sized, D2: DmaBuffer>(
        &mut self,
        hal: &H,
        image: &mut Image<'_, D2>,
    ) -> Result<Ee> {
        // The image the caller placed in memory is the device's from the
        // first register write on.
        hal.fence(hw::Fence::DmaWrite);
        let chip = self.chip_or()?;
        self.bar.forget();
        self.init_done = false;
        if !chip.power_cycled {
            self.sw_reset(hal, true).await?;
        }
        if let Err(e) = self.mhi.prepare(hal) {
            return Err(self.mhi_err(e));
        }
        let ee = match self.mhi.power_up(hal, image).await {
            Ok(ee) => ee,
            Err(e) => return Err(self.mhi_err(e)),
        };
        self.detected.ee = Some(ee);
        if chip.static_window_map {
            self.bar.select_static();
        }
        Ok(ee)
    }

    /// `ath11k_pci_power_down()`: force wake, MHI power down, the software
    /// reset without the link fix-ups (none on a
    /// [`power_cycled`](Chip::power_cycled) chip: cut its power next).
    /// Every pipe and QMI link becomes
    /// stale; the caller re-creates them after the next power-up.
    pub async fn power_down<H: Hal + ?Sized>(&mut self, hal: &H) -> Result<()> {
        let t = self.cfg.timeouts;
        let m = self.bar.mmio().clone();
        m.write(PCIE_SOC_WAKE_PCIE_LOCAL_REG, 1);
        hal.sleep(t.force_wake).await;
        if let Err(e) = self.mhi.power_down(hal, true).await {
            // linux: mhi_power_down() returns nothing; a device that is gone
            // shows up in the reset below.
            hw::ignore(hal, Wait::MissionMode, Err::<(), _>(self.mhi_err(e)));
        }
        self.init_done = false;
        let r = if self.chip_or()?.power_cycled {
            Ok(())
        } else {
            self.sw_reset(hal, false).await
        };
        let to = if r.is_ok() { State::Off } else { State::Failed };
        lifecycle::enter(hal, &mut self.state, to);
        r
    }

    // ------------------------------------------------------------------
    // Copy Engine setup
    // ------------------------------------------------------------------

    /// The BAR offset the host writes to move ring `kind` of pipe `ce`:
    /// its shadow register, or its pointer register through a static
    /// window.
    pub fn ce_doorbell(&self, kind: CeRing, ce: u8) -> Result<usize> {
        let chip = self.chip_or()?;
        let reg = hal::ce_pointer_reg(chip, kind, ce);
        if chip.supports_shadow_regs {
            let p = self.shadow.as_ref().ok_or(Unsupported::ShadowLayout)?;
            let i = p.index_of(reg).ok_or(Invalid::NoSuchPipe(ce))?;
            return Ok(ShadowPlan::bar_offset(chip, i) as usize);
        }
        let r = self.bar.window().route(reg);
        if r.select.is_some() {
            // A dynamic window would move under the control path.
            return Err(Unsupported::ShadowLayout.into());
        }
        Ok(r.bar as usize)
    }

    fn msi_for(&self, ce: u8) -> Option<(u64, u32)> {
        let chip = self.chip?;
        let (addr, base) = self.cfg.msi?;
        if chip.host_ce.get(ce as usize)?.polled() {
            return None;
        }
        // ath11k_ce_srng_msi_ring_params_setup(): `(ce % count) + start`.
        let u = chip.msi.user("CE")?;
        Some((addr, base + (u32::from(ce) % u.num_vectors) + u.base_vector))
    }

    fn program<B: Barrier + ?Sized>(&mut self, b: &B, chip: &Chip, p: &RingParams) {
        let (steps, n) = hal::hw_init(chip, p);
        // The ring memory was zeroed and published: order it before the
        // registers that point the device at it.
        b.fence(hw::Fence::DmaWrite);
        for s in &steps[..n] {
            match *s {
                Step::Write { reg, value } => self.write32(b, reg, value),
                Step::Modify { reg, mask, value } => {
                    let v = self.read32(b, reg);
                    self.write32(b, reg, (v & !mask) | (value & mask));
                }
            }
        }
    }

    /// `ath11k_ce_init_ring(HAL_CE_SRC)`: a send pipe for CE `ce` over
    /// `ring` (see [`crate::ce::ring_bytes`]), zeroed and programmed.
    /// `staging` gives it slots for [`TxPipe::send_bytes`].
    pub fn tx_pipe<B: Barrier + ?Sized, D2: DmaBuffer>(
        &mut self,
        b: &B,
        ce: u8,
        ring: D2,
        staging: Option<(D2, usize)>,
    ) -> Result<TxPipe<D2>> {
        let chip = self.chip_or()?;
        let a = *chip
            .host_ce
            .get(ce as usize)
            .ok_or(Invalid::NoSuchPipe(ce))?;
        if a.src_nentries == 0 {
            return Err(Invalid::NoSuchPipe(ce).into());
        }
        let entries = a.src_nentries.next_power_of_two();
        let db = self.ce_doorbell(CeRing::Src, ce)?;
        let mut p = TxPipe::new(ring, ce, entries, db, a.src_sz_max)?;
        if let Some((buf, slot)) = staging {
            p = p.with_staging(buf, slot)?;
        }
        p.reset();
        let params = RingParams::for_ce(
            CeRing::Src,
            ce,
            p.ring_addr().0,
            entries,
            p.ptr_addr().0,
            self.msi_for(ce),
            a.src_sz_max,
        );
        self.program(b, chip, &params);
        Ok(p)
    }

    #[allow(clippy::many_single_char_names)] // d, dp, s, sp: the four ring addresses
    /// `ath11k_ce_init_ring(HAL_CE_DST)` + `(HAL_CE_DST_STATUS)`: a receive
    /// pipe for CE `ce` with a pool of `src_sz_max`-byte slots.
    pub fn rx_pipe<B: Barrier + ?Sized, D2: DmaBuffer>(
        &mut self,
        b: &B,
        ce: u8,
        dst: D2,
        status: D2,
        pool: D2,
    ) -> Result<RxPipe<D2>> {
        let chip = self.chip_or()?;
        let a = *chip
            .host_ce
            .get(ce as usize)
            .ok_or(Invalid::NoSuchPipe(ce))?;
        if a.dest_nentries == 0 {
            return Err(Invalid::NoSuchPipe(ce).into());
        }
        let entries = a.dest_nentries.next_power_of_two();
        let dst_db = self.ce_doorbell(CeRing::Dst, ce)?;
        let st_db = self.ce_doorbell(CeRing::Status, ce)?;
        let mut p = RxPipe::new(
            dst,
            status,
            pool,
            ce,
            entries,
            a.src_sz_max as usize,
            dst_db,
            st_db,
        )?;
        p.reset();
        let [d, dp, s, sp] = p.addrs();
        let msi = self.msi_for(ce);
        self.program(
            b,
            chip,
            &RingParams::for_ce(CeRing::Dst, ce, d.0, entries, dp.0, msi, a.src_sz_max),
        );
        self.program(
            b,
            chip,
            &RingParams::for_ce(CeRing::Status, ce, s.0, entries, sp.0, msi, a.src_sz_max),
        );
        Ok(p)
    }

    // ------------------------------------------------------------------
    // Firmware bring-up (the QMI exchange is in `boot.rs`)
    // ------------------------------------------------------------------

    /// `ath11k_htc_wait_target()`, the WMI service connect, and
    /// `ath11k_htc_start()`. Returns the WMI control endpoint.
    pub async fn htc_bring_up<H: Hal + ?Sized, D2: DmaBuffer>(
        &mut self,
        hal: &H,
        link: &mut Link<D2>,
        buf: &mut [u8],
    ) -> Result<u8> {
        let t = self.cfg.timeouts;
        let m = self.bar.mmio().clone();
        let r = async {
            link.wait_ready(hal, &m, t.htc_ready, buf).await?;
            let eid = link
                .connect(
                    hal,
                    &m,
                    crate::wire::htc::svc::WMI_CONTROL,
                    t.htc_connect,
                    buf,
                )
                .await?;
            link.start(hal, &m)?;
            Ok(eid)
        }
        .await;
        if r.is_err() {
            lifecycle::enter(hal, &mut self.state, State::Failed);
        }
        r
    }

    /// `ath11k_wmi_wait_for_service_ready()`, `WMI_INIT_CMDID` with the
    /// caller's TLVs (`ath11k_wmi_cmd_init()`; the resource configuration
    /// is the MAC layer's), `ath11k_wmi_wait_for_unified_ready()`.
    pub async fn wmi_init<H: Hal + ?Sized, D2: DmaBuffer>(
        &mut self,
        hal: &H,
        link: &mut Link<D2>,
        eid: u8,
        init: &[(u16, &[u8])],
        buf: &mut [u8],
        deliver: &mut impl FnMut(crate::link::Rx, &[u8]),
    ) -> Result<ReadyEvent> {
        let t = self.cfg.timeouts;
        let m = self.bar.mmio().clone();
        let r = async {
            link.wmi_event(
                hal,
                &m,
                wmi::id::SERVICE_READY_EVENT,
                t.wmi_event,
                buf,
                deliver,
            )
            .await?;
            link.wmi_send(
                hal,
                &m,
                eid,
                wmi::id::INIT_CMD,
                init,
                t.wmi_send,
                buf,
                deliver,
            )
            .await?;
            let (a, z) = link
                .wmi_event(hal, &m, wmi::id::READY_EVENT, t.wmi_event, buf, deliver)
                .await?;
            Ok(ReadyEvent::decode(&buf[a..z])?)
        }
        .await;
        let to = if r.is_ok() {
            State::Running
        } else {
            State::Failed
        };
        lifecycle::enter(hal, &mut self.state, to);
        if let Ok(ev) = &r {
            self.detected.ready = Some(*ev);
            log!(hal, Info, "firmware ready, mac {:02x?}", ev.mac_addr);
        }
        r
    }

    // ------------------------------------------------------------------
    // Interrupts and crashes
    // ------------------------------------------------------------------

    /// The MHI interrupt side (`mhi_intvec_handler`): `Clone`, no hal.
    pub fn irq_handle(&self) -> Result<mhi::IrqHandle<M>> {
        self.mhi.irq_handle().map_err(|e| self.mhi_err(e))
    }

    /// Apply what the IRQ context read: `mhi_intvec_threaded_handler()`
    /// and `ath11k_mhi_op_status_cb()`.
    pub fn on_irq<H: Diag + ?Sized>(&mut self, hal: &H, irq: mhi::Irq) -> Escalation {
        let e = match self.mhi.on_irq(irq) {
            mhi::Escalation::None => Escalation::None,
            mhi::Escalation::Rddm => Escalation::CollectDump,
            mhi::Escalation::Recover | mhi::Escalation::PowerCycle => Escalation::Restart,
        };
        if e != Escalation::None {
            lifecycle::enter(hal, &mut self.state, State::Crashed);
        }
        e
    }

    /// Drain the MHI control event ring (state changes, EE changes): a
    /// crash reported as an event rather than an interrupt shows here.
    pub fn poll_mhi<H: Diag + Barrier + ?Sized>(&mut self, hal: &H) -> Result<Escalation> {
        loop {
            match self.mhi.poll_ctrl(hal) {
                Ok(Some(mhi::CtrlEvent::Rddm)) => {
                    lifecycle::enter(hal, &mut self.state, State::Crashed);
                    return Ok(Escalation::CollectDump);
                }
                Ok(Some(mhi::CtrlEvent::SysErr)) => {
                    lifecycle::enter(hal, &mut self.state, State::Crashed);
                    return Ok(if self.cfg.mhi.rddm {
                        Escalation::None
                    } else {
                        Escalation::Restart
                    });
                }
                Ok(Some(_)) => {}
                Ok(None) => return Ok(Escalation::None),
                Err(e) => return Err(self.mhi_err(e)),
            }
        }
    }

    /// The escalation for an error on this device.
    pub const fn escalation(&self, e: &Error) -> Escalation {
        escalation(e)
    }

    /// What the firmware left: EE, MHI state, the BHI error registers,
    /// the Q6 cookie.
    pub fn crash_info<B: Barrier + ?Sized>(&mut self, b: &B) -> Result<CrashInfo> {
        let m = self.bar.mmio().clone();
        let st = m.read32(MHISTATUS);
        if st == u32::MAX {
            return Err(Error::Gone);
        }
        let bhi = self.mhi.bhi_error().map_err(|e| self.mhi_err(e))?;
        let q6_cookie = self.read_checked(b, soc::PCIE_Q6_COOKIE_ADDR)?;
        Ok(CrashInfo {
            ee: self.mhi.ee(),
            mhi_state: MhiState(((st >> 8) & 0xff) as u8),
            syserr: st & (1 << 2) != 0,
            bhi,
            q6_cookie,
        })
    }

    /// `mhi_rddm_prepare()` + `mhi_download_rddm_image()`: program the
    /// receive vector over the caller's dump `segments` (table in `vector`)
    /// and wait for the device to fill them. The caller then writes the
    /// dump file ([`crate::wire::dump`]) and restarts.
    pub async fn collect_dump<H: Hal + ?Sized, D2: DmaBuffer>(
        &mut self,
        hal: &H,
        segments: &[Segment],
        vector: &mut D2,
    ) -> Result<()> {
        self.mhi
            .rddm_prepare(hal, segments, vector)
            .map_err(|e| self.mhi_err(e))?;
        match self.mhi.rddm_download(hal).await {
            Ok(_) => Ok(()),
            Err(e) => Err(self.mhi_err(e)),
        }
    }

    /// Give the buffers back: MHI context, command ring, event rings.
    pub fn into_buffers(self) -> (D, D, [D; E]) {
        self.mhi.into_buffers()
    }
}
