//! The control path of the core: [`Config`] (properties, timeouts,
//! retries), what the core reveals at attach ([`Detected`]), the lifecycle
//! [`State`], and [`Controller`]: attach (`dwc3_core_is_valid()`,
//! `dwc3_cache_hwparams()`, `dwc3_get_dr_mode()`, `dwc3_check_params()`),
//! core bring-up (`dwc3_core_init()`), the dual-role switch
//! (`__dwc3_set_mode()`, `dwc3_core_init_mode()`) with the xHCI window
//! handed to the caller in host role (`dwc3_host_init()`), and exit.
//!
//! | Here | Linux |
//! |------|-------|
//! | [`Controller::new`] | `dwc3_core_probe()` up to `dwc3_core_init()`: `dwc3_core_is_valid()`, `dwc3_cache_hwparams()`, `dwc3_get_num_ports()`, `dwc3_get_dr_mode()`, `dwc3_check_params()` (no writes) |
//! | [`Controller::init`] | `dwc3_core_init()` (PHY framework calls are the caller's) |
//! | [`Controller::start`] | `dwc3_core_init_mode()` |
//! | [`Controller::set_role`] | `__dwc3_set_mode()` (`dwc3_set_mode()`'s work item), `dwc3_host_init()` / `dwc3_host_exit()` |
//! | [`Controller::host_started`] | `dwc3_xhci_plat_start()` |
//! | [`Controller::exit`] | `dwc3_core_exit_mode()` |
//! | [`soft_reset`] | `dwc3_core_soft_reset()` |

use core::time::Duration;

use hw::pci::PciKey;
use hw::time::{ms, s, us};
use hw::wait::{self, Bound};
use hw::{Diag, DmaBuffer, Mmio, Sleep, Window, lifecycle, log};
use usb::wire::ch9::Speed;

use crate::error::{Error, Invalid, Result, Unsupported, Wait};
use crate::event::EventBuffer;
use crate::gadget::{Gadget, GadgetInfo};
use crate::quirks::{self, DrMode, HsPhyInterface, HsPhyMode, Properties, Quirks};
use crate::regs::{
    self, DCTL, DSTS, Dctl, GCTL, GCTL_PRTCAP_DEVICE, GCTL_PRTCAP_HOST, GCTL_PRTCAP_OTG, GFLADJ,
    GHWPARAMS0, GHWPARAMS1, GHWPARAMS2, GHWPARAMS3, GHWPARAMS4, GHWPARAMS5, GHWPARAMS6, GHWPARAMS7,
    GHWPARAMS8, GHWPARAMS9, GRXTHRCFG, GSBUSCFG0, GSNPSID, GTXTHRCFG, GUCTL, GUCTL1, GUCTL2,
    GUCTL3, GUID, GUSB2PHYCFG, GUSB3PIPECTL, Gctl, Gfladj, Gsbuscfg0, Guctl, Guctl1, Guctl2,
    Guctl3, Gusb2phycfg, Gusb3pipectl, LLUCTL, Lluctl, USBTRDTIM_UTMI_8_BIT, USBTRDTIM_UTMI_16_BIT,
    UTMI_PHYIF_8_BIT, UTMI_PHYIF_16_BIT, VER_NUMBER, VER_TYPE,
};
use crate::wire::hwparams::{
    self, HsPhy, HwMode, HwParams, Ip, PowerOpt, RefClk, SspRate, Version, rev,
};
use crate::wire::threshold::{self, Layout};

/// What this driver writes to `GUID` (Linux writes `LINUX_VERSION_CODE` "so
/// it's easy to figure out which kernel version a bug was found"): `"pure"`.
pub const GUID_VALUE: u32 = u32::from_be_bytes(*b"pure");

/// Every bounded wait and fixed delay of the core, with Linux's values.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct Timeouts {
    /// `DCTL.CSFTRST` to clear on most cores (`dwc3_core_soft_reset()`:
    /// 1000 polls 1 µs apart).
    pub soft_reset: Bound,
    /// The same on DWC_usb31 1.90a+ and DWC_usb32, whose clocks take
    /// "a little more than 50ms" to synchronise: 10 polls 20 ms apart.
    pub soft_reset_slow: Bound,
    /// After `CSFTRST` clears on DWC_usb31 1.80a and earlier, before the
    /// PHY domain is touched (50 ms).
    pub phy_sync: Duration,
    /// `GCTL.CORESOFTRESET` held during a role switch (`__dwc3_set_mode()`:
    /// "let's wait up to 100ms").
    pub mode_switch: Duration,
    /// `DSTS.DEVCTRLHLT` to follow `DCTL.RUN_STOP`
    /// (`dwc3_gadget_run_stop()`: 2000 sleeps of 1-2 ms).
    pub run_stop: Bound,
    /// An endpoint command's `CMDACT` (`dwc3_send_gadget_ep_cmd()`: 5000
    /// register reads with no delay; here 5 ms polled every microsecond).
    pub ep_cmd: Bound,
    /// A generic command's `CMDACT` (`dwc3_send_gadget_generic_command()`:
    /// 500 reads).
    pub generic_cmd: Bound,
    /// After an End Transfer without `CMDIOC` (`dwc3_send_gadget_ep_cmd()`:
    /// `mdelay(1)` "allows for the controller to handle the command
    /// completely before ... unmap").
    pub end_transfer_settle: Duration,
    /// ep0 back in its SETUP phase before a device-initiated disconnect
    /// (`DWC3_PULL_UP_TIMEOUT`, 500 ms).
    pub setup_phase: Bound,
    /// After a NoStream rejection, before the stream is forced to restart
    /// ([`Gadget::restart_stream`](crate::gadget::Gadget::restart_stream);
    /// `dwc3_gadget_endpoint_stream_event()`: `nostream_work` queued
    /// 100 ms out). The endpoint's owner waits it.
    pub nostream_restart: Duration,
}

impl Timeouts {
    /// The Linux values.
    pub const LINUX: Self = Self {
        soft_reset: Bound::new(ms(1), us(1)),
        soft_reset_slow: Bound::new(ms(200), ms(20)),
        phy_sync: ms(50),
        mode_switch: ms(100),
        run_stop: Bound::new(s(2), ms(1)),
        ep_cmd: Bound::new(ms(5), us(1)),
        generic_cmd: Bound::new(us(500), us(1)),
        end_transfer_settle: ms(1),
        setup_phase: Bound::new(ms(500), ms(1)),
        nostream_restart: ms(100),
    };

    /// The soft-reset bound for `version` (`dwc3_core_soft_reset()`).
    #[must_use]
    pub const fn soft_reset_for(&self, version: &Version) -> Bound {
        if version.slow_soft_reset() {
            self.soft_reset_slow
        } else {
            self.soft_reset
        }
    }
}

/// Retry counts, with Linux's values.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct Retries {
    /// `DWC3_ERR_RECOVERY_MAX`: core re-initialisations in a row before
    /// the controller is given up on (`dwc3_err_recovery_work()`).
    pub err_recovery: u32,
    /// `DWC3_ISOC_MAX_RETRIES`: isochronous Start Transfers into the
    /// future that may end in Bus Expiry before the transfer is ended and
    /// the next XferNotReady awaited (`__dwc3_gadget_start_isoc()`).
    pub isoc_start: u32,
}

impl Retries {
    /// The Linux values.
    pub const LINUX: Self = Self {
        err_recovery: 3,
        isoc_start: 5,
    };
}

/// The configuration a [`Controller`] is attached with.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct Config {
    /// The device properties (a PCI glue's, or the platform's).
    pub props: Properties,
    /// The wait bounds.
    pub timeouts: Timeouts,
    /// The retry counts.
    pub retries: Retries,
}

impl Config {
    /// `props` with Linux's timeouts and retries (a platform device: the
    /// caller translates its device tree / ACPI properties).
    #[must_use]
    pub const fn new(props: Properties) -> Self {
        Self {
            props,
            timeouts: Timeouts::LINUX,
            retries: Retries::LINUX,
        }
    }
    /// Linux's defaults for a PCI function `dwc3-pci.c` or `dwc3-haps.c`
    /// binds; `None` otherwise. Callers write
    /// `Config::for_pci(PciKey::read_from(&cfg))`.
    #[must_use]
    pub fn for_pci(key: PciKey) -> Option<Self> {
        quirks::board_for(key).map(|b| Self::new(b.props))
    }
}

/// The role the controller plays (`DWC3_GCTL_PRTCAP_*`, `enum usb_role`).
#[derive(Debug, Clone, Copy, PartialEq, Eq, Hash)]
pub enum Role {
    /// `DWC3_GCTL_PRTCAP_HOST`: the xHCI block owns the port.
    Host,
    /// `DWC3_GCTL_PRTCAP_DEVICE`: gadget mode.
    Device,
}

impl Role {
    const fn prtcap(self) -> u32 {
        match self {
            Self::Host => GCTL_PRTCAP_HOST,
            Self::Device => GCTL_PRTCAP_DEVICE,
        }
    }
}

hw::flags! {
    /// The properties `dwc3_host_init()` gives the `xhci-plat` device: the
    /// caller maps them onto its xHCI driver's configuration.
    pub struct XhciProps(u8) {
        /// The SG TRB cache limitation.
        SG_TRB_CACHE_SIZE = 0, "xhci-sg-trb-cache-size-quirk";
        /// 64-bit registers must be written high half first.
        WRITE_64_HI_LO = 1, "write-64-hi-lo-quirk";
        /// USB 3 LPM works (`snps,usb3_lpm_capable`).
        USB3_LPM_CAPABLE = 2, "usb3-lpm-capable";
        /// No USB 2 LPM (`snps,usb2-lpm-disable`).
        USB2_LPM_DISABLE = 3, "usb2-lpm-disable";
        /// Port Disable does not work (DWC_usb3 3.00a and earlier): avoid it.
        BROKEN_PORT_PED = 4, "quirk-broken-port-ped";
    }
}

/// What host role hands the caller: the xHCI register window (at
/// [`regs::XHCI_REGS_START`] of the block, [`XhciHandoff::len`] bytes; take
/// it with [`Controller::xhci_window`]) and the properties `xhci-plat`
/// would get. The caller drives it with its xHCI driver; dwc3 does not
/// depend on one.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct XhciHandoff {
    /// Offset of the window in the register block.
    pub base: usize,
    /// Length of the window.
    pub len: usize,
    /// The `xhci-plat` properties.
    pub props: XhciProps,
    /// `num-hc-interrupters`.
    pub num_hc_interrupters: u16,
    /// Root hub ports dwc3 powered off before handing over (Linux: "to
    /// avoid VBUS glitch happen when xhci get reset later").
    pub ports_powered_off: u32,
}

/// What a role switch did.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum RoleChange {
    /// Already in that role: nothing was touched.
    Unchanged,
    /// Now host: drive the xHCI window.
    Host(XhciHandoff),
    /// Now device: build a [`Gadget`] with [`Controller::gadget`] and
    /// connect it.
    Device,
}

/// The controller's lifecycle.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum State {
    /// Attached; nothing touched.
    New,
    /// `dwc3_core_init()` running.
    Initializing,
    /// Core initialised, no role yet.
    Ready,
    /// Host role: the xHCI window is the caller's.
    Host,
    /// Device role.
    Device,
    /// `dwc3_core_exit_mode()` done.
    Stopped,
    /// A bring-up step failed or the core left the bus.
    Failed,
}

hw::staged! {
    State {
        New => Attached,
        Initializing => Reset,
        Ready => Configured,
        Host => Handoff,
        Device => Running,
        Stopped => Stopped,
        Failed => Failed,
    }
}

/// What the core reveals about itself at attach, kept apart from the
/// caller's [`Config`] (cohesion D8.3a).
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct Detected {
    /// IP, revision and version type.
    pub version: Version,
    /// `GHWPARAMS0..9`.
    pub hwparams: HwParams,
    /// `dwc3_get_dr_mode()`: the mode after reconciling the property with
    /// what was synthesised.
    pub dr_mode: DrMode,
    /// `dwc3_check_params()`: the speed the core runs at.
    pub maximum_speed: Speed,
    /// `dwc3_check_params()`: the SuperSpeedPlus rate.
    pub max_ssp_rate: SspRate,
    /// `dwc->imod_interval`: 1 when the core has interrupt moderation
    /// (STAR 9000961433), else 0.
    pub imod_interval: u16,
    /// `num_usb2_ports` (1 unless host-only).
    pub usb2_ports: u8,
    /// `num_usb3_ports` (1 unless host-only).
    pub usb3_ports: u8,
}

/// `dwc3_get_dr_mode()`, for a driver built with both roles
/// (`CONFIG_USB_DWC3_DUAL_ROLE`): the synthesised mode wins; a DRD core
/// asked for OTG (or nothing) without a role source becomes a peripheral
/// on DWC_usb31 and DWC_usb3 3.30a+, which have no OTG block.
#[must_use]
pub const fn dr_mode(props: &Properties, hw: HwMode, version: &Version) -> DrMode {
    let asked = match props.dr_mode {
        DrMode::Unknown => DrMode::Otg,
        m => m,
    };
    match hw {
        HwMode::Gadget => DrMode::Peripheral,
        HwMode::Host => DrMode::Host,
        HwMode::Drd => {
            let role_source = props.quirks.contains(Quirks::USB_ROLE_SWITCH)
                || props.quirks.contains(Quirks::EXTCON);
            if matches!(asked, DrMode::Otg)
                && !role_source
                && !version.is_prior(Ip::Dwc3, rev::DWC3_330A)
            {
                DrMode::Peripheral
            } else {
                asked
            }
        }
    }
}

/// `dwc3_set_power_down_clk_scale()`: the new `GCTL` when the suspend
/// clock's 16 kHz scale (`DIV_ROUND_UP(rate, 16000)`) is above the current
/// field or the field is "questionably high" (3× or more); `None` to leave
/// it.
#[must_use]
pub const fn power_down_scale(gctl: u32, susp_clk_hz: u32) -> Option<u32> {
    if susp_clk_hz == 0 {
        return None;
    }
    let scale = susp_clk_hz.div_ceil(16000);
    // DWC3_GCTL_PWRDNSCALE_MASK: GENMASK(31, 19).
    let mask = 0xfff8_0000u32;
    let cur = gctl & mask;
    let want = (scale << 19) & mask;
    let high = (scale.saturating_mul(3) << 19) & mask;
    if cur < want || cur > high {
        Some((gctl & !mask) | want)
    } else {
        None
    }
}

/// `dwc3_core_soft_reset()`: `DCTL.CSFTRST` with `RUN_STOP` clear, waited
/// out under the version's bound, then the PHY synchronisation delay
/// DWC_usb31 1.80a and earlier need. A host-role core is left alone ("XHCI
/// driver will reset the host block").
pub async fn soft_reset<H, M>(
    hal: &H,
    regs: &M,
    version: &Version,
    t: &Timeouts,
    host_role: bool,
) -> Result<()>
where
    H: Sleep + Diag + ?Sized,
    M: Mmio,
{
    if host_role {
        return Ok(());
    }
    let d: Dctl = regs.read(DCTL);
    if d.is_all_ones() {
        return Err(Error::Gone);
    }
    // dwc3_gadget_dctl_write_safe(): never a link state change request.
    let d = d
        .with(Dctl::CSFTRST, 1)
        .without(Dctl::RUN_STOP)
        .without(Dctl::ULSTCHNGREQ);
    regs.write(DCTL, d);
    wait::bit(
        hal,
        Wait::CoreSoftReset,
        regs,
        DCTL,
        Dctl::CSFTRST,
        false,
        t.soft_reset_for(version),
    )
    .await?;
    if version.needs_phy_sync_delay() {
        hal.sleep(t.phy_sync).await;
    }
    Ok(())
}

/// `dwc3_enable_susphy()`: set or clear the PHY suspend enables of every
/// port, unless a quirk forbids suspending that PHY.
pub fn enable_susphy<M: Mmio>(regs: &M, quirks: Quirks, usb2: u8, usb3: u8, enable: bool) {
    for i in 0..usize::from(usb3) {
        let r = GUSB3PIPECTL.at(i, 4);
        let v: Gusb3pipectl = regs.read(r);
        let on = enable && !quirks.contains(Quirks::DIS_U3_SUSPHY);
        regs.write(r, v.with(Gusb3pipectl::SUSPHY, u32::from(on)));
    }
    for i in 0..usize::from(usb2) {
        let r = GUSB2PHYCFG.at(i, 4);
        let v: Gusb2phycfg = regs.read(r);
        let on = enable && !quirks.contains(Quirks::DIS_U2_SUSPHY);
        regs.write(r, v.with(Gusb2phycfg::SUSPHY, u32::from(on)));
    }
}

/// The xHCI extended capability walk of `dwc3_get_num_ports()`: USB 2 and
/// USB 3 root ports from the Supported Protocol capabilities, at most 256
/// capabilities deep. `None` if the window reads all ones.
#[must_use]
pub fn count_ports<M: Mmio>(xhci: &M) -> Option<(u32, u32)> {
    const HCCPARAMS1: usize = 0x10;
    const PROTOCOL: u32 = 2;
    let hcc = xhci.read32(HCCPARAMS1);
    if hcc == u32::MAX {
        return None;
    }
    let mut off = ((hcc >> 16) as usize) << 2;
    let (mut usb2, mut usb3) = (0u32, 0u32);
    let mut budget = 256;
    while off != 0 && budget > 0 {
        budget -= 1;
        let v = xhci.read32(off);
        if v == u32::MAX {
            return None;
        }
        if v & 0xff == PROTOCOL {
            let major = v >> 24;
            let count = (xhci.read32(off + 8) >> 8) & 0xff;
            match major {
                3 => usb3 += count,
                0..=2 => usb2 += count,
                _ => {}
            }
        }
        let next = ((v >> 8) & 0xff) as usize;
        off = if next == 0 { 0 } else { off + (next << 2) };
    }
    Some((usb2, usb3))
}

/// The core: its register block, the caller's configuration, what attach
/// found and the lifecycle state. One per controller, owned by the control
/// context; every method that writes takes `&mut self`.
#[derive(Debug)]
pub struct Controller<M> {
    regs: M,
    cfg: Config,
    detected: Detected,
    state: State,
    role: Option<Role>,
    recoveries: u32,
}

impl<M: Mmio> Controller<M> {
    /// Attach: identify the core and read its synthesis parameters,
    /// changing nothing (`dwc3_core_is_valid()`, `dwc3_cache_hwparams()`,
    /// for a host-only core `dwc3_get_num_ports()`, then
    /// `dwc3_get_dr_mode()` and `dwc3_check_params()`). `Gone` if the block
    /// reads all ones; `Unsupported(NotDwc3)` if `GSNPSID` is not a
    /// DesignWare USB3 core; `Unsupported(Role)` if the properties ask for
    /// a role the core was not built with.
    pub fn new(regs: M, cfg: Config) -> Result<Self> {
        let snpsid = regs.read(GSNPSID);
        if snpsid == u32::MAX {
            return Err(Error::Gone);
        }
        let (ver, ty) = if Version::needs_ver_number(snpsid) {
            (regs.read(VER_NUMBER), regs.read(VER_TYPE))
        } else {
            (0, 0)
        };
        let version = Version::identify(snpsid, ver, ty)
            .ok_or(Error::Unsupported(Unsupported::NotDwc3 { snpsid }))?;
        let mut p = [0u32; 10];
        for (i, r) in [
            GHWPARAMS0, GHWPARAMS1, GHWPARAMS2, GHWPARAMS3, GHWPARAMS4, GHWPARAMS5, GHWPARAMS6,
            GHWPARAMS7, GHWPARAMS8,
        ]
        .into_iter()
        .enumerate()
        {
            p[i] = regs.read(r);
        }
        if version.is_ip(Ip::Dwc32) {
            p[9] = regs.read(GHWPARAMS9);
        }
        if p[0] == u32::MAX && p[3] == u32::MAX {
            return Err(Error::Gone);
        }
        let hwparams = HwParams(p);
        let props = &cfg.props;
        // "Currently only DWC3 controllers that are host-only capable can
        // have more than one port."
        let (usb2, usb3) = if hwparams.mode() == HwMode::Host {
            let (u2, u3) =
                count_ports(&Window::new(&regs, regs::XHCI_REGS_START)).ok_or(Error::Gone)?;
            if u2 as usize > regs::USB2_MAX_PORTS || u3 as usize > regs::USB3_MAX_PORTS {
                return Err(Error::Unsupported(Unsupported::Role));
            }
            (u2 as u8, u3 as u8)
        } else {
            (1, 1)
        };
        let mode = dr_mode(props, hwparams.mode(), &version);
        match (props.dr_mode, hwparams.mode()) {
            (DrMode::Host, HwMode::Gadget) | (DrMode::Peripheral, HwMode::Host) => {
                return Err(Error::Unsupported(Unsupported::Role));
            }
            _ => {}
        }
        let (maximum_speed, max_ssp_rate) = hwparams::max_speed(
            props.maximum_speed,
            props.max_ssp_rate,
            version.ip,
            hwparams.ss_phy(),
        );
        let detected = Detected {
            version,
            hwparams,
            dr_mode: mode,
            maximum_speed,
            max_ssp_rate,
            imod_interval: u16::from(version.has_imod()),
            usb2_ports: usb2,
            usb3_ports: usb3,
        };
        Ok(Self {
            regs,
            cfg,
            detected,
            state: State::New,
            role: None,
            recoveries: 0,
        })
    }

    /// What attach found.
    #[must_use]
    pub const fn detected(&self) -> &Detected {
        &self.detected
    }
    /// The configuration as given.
    #[must_use]
    pub const fn config(&self) -> &Config {
        &self.cfg
    }
    /// The lifecycle state.
    #[must_use]
    pub const fn state(&self) -> State {
        self.state
    }
    /// The current role (`dwc->current_dr_role`), `None` before the first.
    #[must_use]
    pub const fn role(&self) -> Option<Role> {
        self.role
    }
    /// The register block.
    #[must_use]
    pub const fn regs(&self) -> &M {
        &self.regs
    }
    /// The xHCI register window ([`regs::XHCI_REGS_START`] onwards), for
    /// the caller's xHCI driver in host role.
    #[must_use]
    pub fn xhci_window(&self) -> Window<&M> {
        Window::new(&self.regs, regs::XHCI_REGS_START)
    }

    fn q(&self) -> Quirks {
        self.cfg.props.quirks
    }
    fn has(&self, q: Quirks) -> bool {
        self.cfg.props.quirks.contains(q)
    }

    /// `dwc3_ss_phy_setup()` for one USB 3 port.
    fn ss_phy_setup(&self, index: usize) {
        let r = GUSB3PIPECTL.at(index, 4);
        let mut v: Gusb3pipectl = self.regs.read(r);
        // "Make sure UX_EXIT_PX is cleared as that causes issues with some
        // PHYs"; SUSPENDENABLE clear before PHY init.
        v = v
            .without(Gusb3pipectl::UX_EXIT_PX)
            .without(Gusb3pipectl::SUSPHY);
        let set = |v: Gusb3pipectl, q, f| if self.has(q) { v.with(f, 1) } else { v };
        v = set(v, Quirks::U2SS_INP3, Gusb3pipectl::U2SSINP3OK);
        v = set(v, Quirks::DIS_RXDET_INP3, Gusb3pipectl::DISRXDETINP3);
        v = set(v, Quirks::REQ_P1P2P3, Gusb3pipectl::REQP1P2P3);
        if self.has(Quirks::DEL_P1P2P3) {
            v = Gusb3pipectl(v.0 | (1 << 19));
        }
        v = set(v, Quirks::DEL_PHY_POWER_CHG, Gusb3pipectl::DEPOCHANGE);
        v = set(v, Quirks::LFPS_FILTER, Gusb3pipectl::LFPSFILT);
        v = set(v, Quirks::RX_DETECT_POLL, Gusb3pipectl::RX_DETOPOLL);
        if self.has(Quirks::TX_DE_EMPHASIS) {
            // DWC3_GUSB3PIPECTL_TX_DEEPH(n) ORs the value in.
            v = Gusb3pipectl(v.0 | (u32::from(self.cfg.props.tx_de_emphasis) << 1));
        }
        if self.has(Quirks::DIS_DEL_PHY_POWER_CHG) {
            v = v.without(Gusb3pipectl::DEPOCHANGE);
        }
        self.regs.write(r, v);
    }

    /// `dwc3_hs_phy_setup()` for one USB 2 port.
    fn hs_phy_setup(&self, index: usize) {
        let r = GUSB2PHYCFG.at(index, 4);
        let mut v: Gusb2phycfg = self.regs.read(r);
        if self.detected.hwparams.hs_phy() == HsPhy::UtmiUlpi {
            match self.cfg.props.hsphy_interface {
                HsPhyInterface::Utmi => v = v.without(Gusb2phycfg::ULPI_UTMI),
                HsPhyInterface::Ulpi => {
                    v = v.with(Gusb2phycfg::ULPI_UTMI, 1);
                    self.regs.write(r, v);
                }
                HsPhyInterface::Unspecified => {}
            }
        }
        match self.cfg.props.hsphy_mode {
            HsPhyMode::Utmi => {
                v = v
                    .with(Gusb2phycfg::PHYIF, UTMI_PHYIF_8_BIT)
                    .with(Gusb2phycfg::USBTRDTIM, USBTRDTIM_UTMI_8_BIT);
            }
            HsPhyMode::Utmiw => {
                v = v
                    .with(Gusb2phycfg::PHYIF, UTMI_PHYIF_16_BIT)
                    .with(Gusb2phycfg::USBTRDTIM, USBTRDTIM_UTMI_16_BIT);
            }
            HsPhyMode::Unknown => {}
        }
        // "Ensure the GUSB2PHYCFG.SUSPHY is cleared prior to phy init."
        v = v.without(Gusb2phycfg::SUSPHY);
        v = v.with(
            Gusb2phycfg::ENBLSLPM,
            u32::from(!self.has(Quirks::DIS_ENBLSLPM)),
        );
        if self.has(Quirks::DIS_U2_FREECLK_EXISTS) || self.has(Quirks::GFLADJ_REFCLK_LPM_SEL) {
            v = v.without(Gusb2phycfg::U2_FREECLK_EXISTS);
        }
        if self.has(Quirks::ULPI_EXT_VBUS_DRV) {
            v = v.with(Gusb2phycfg::ULPIEXTVBUSDRV, 1);
        }
        self.regs.write(r, v);
    }

    /// `dwc3_ulpi_setup()`: the transceiver delay for a ULPI PHY.
    fn ulpi_setup(&self) {
        let ulpi = match self.detected.hwparams.hs_phy() {
            HsPhy::Ulpi => true,
            HsPhy::UtmiUlpi => self.cfg.props.hsphy_interface == HsPhyInterface::Ulpi,
            _ => false,
        };
        if !ulpi || !self.has(Quirks::ENABLE_USB2_TRANSCEIVER_DELAY) {
            return;
        }
        for i in 0..usize::from(self.detected.usb2_ports) {
            self.regs
                .modify(GUSB2PHYCFG.at(i, 4), |v| v.with(Gusb2phycfg::XCVRDLY, 1));
        }
    }

    /// `dwc3_core_setup_global_control()`.
    fn setup_global_control<H: Diag + ?Sized>(&self, hal: &H) {
        let v = &self.detected.version;
        let hw = &self.detected.hwparams;
        let mut g: Gctl = self.regs.read(GCTL);
        g = g.without(Gctl::SCALEDOWN);
        let host_capable = matches!(self.detected.dr_mode, DrMode::Host | DrMode::Otg);
        match hw.power_opt() {
            PowerOpt::Clock => {
                // STAR#9000588375: clock gating breaks xHCI compliance on
                // 2.10a..2.50a.
                if host_capable && v.is_within(Ip::Dwc3, rev::DWC3_210A, rev::DWC3_250A) {
                    g = g.with(Gctl::DSBLCLKGTNG, 1).with(Gctl::SOFITPSYNC, 1);
                } else {
                    g = g.without(Gctl::DSBLCLKGTNG);
                }
            }
            PowerOpt::Hibernation => g = g.with(Gctl::GBLHIBERNATIONEN, 1),
            PowerOpt::None | PowerOpt::Reserved => {}
        }
        // STAR#4846132: DWC_usb31 2.00a in host mode.
        if hw.power_opt() != PowerOpt::None
            && hw.mode() != HwMode::Gadget
            && v.is(Ip::Dwc31, rev::DWC31_200A)
        {
            g = g.with(Gctl::DSBLCLKGTNG, 1);
        }
        if hw.is_fpga() {
            log!(hal, Info, "Running with FPGA optimizations");
        }
        let scramble_off = self.has(Quirks::DISABLE_SCRAMBLE);
        if scramble_off && !hw.is_fpga() {
            log!(
                hal,
                Warn,
                "disable_scramble cannot be used on non-FPGA builds"
            );
        }
        g = g.with(Gctl::DISSCRAMBLE, u32::from(scramble_off && hw.is_fpga()));
        if self.has(Quirks::U2EXIT_LFPS) {
            g = g.with(Gctl::U2EXIT_LFPS, 1);
        }
        // "DWC3 revisions <1.90a have a bug where the device can fail to
        // connect at SuperSpeed and falls back to high-speed mode".
        if v.is_prior(Ip::Dwc3, rev::DWC3_190A) {
            g = g.with(Gctl::U2RSTECN, 1);
        }
        self.regs.write(GCTL, g);
    }

    /// `dwc3_frame_length_adjustment()` and `dwc3_ref_clk_period()`.
    fn clocks(&self) {
        let v = &self.detected.version;
        let p = &self.cfg.props;
        if !v.is_prior(Ip::Dwc3, rev::DWC3_250A) && p.fladj != 0 {
            let r: Gfladj = self.regs.read(GFLADJ);
            if r.get(Gfladj::FLADJ_30MHZ) != p.fladj {
                // Linux ORs the property in unmasked.
                let n = (r.0 & !Gfladj::FLADJ_30MHZ.mask())
                    | Gfladj::FLADJ_30MHZ_SDBND_SEL.mask()
                    | p.fladj;
                self.regs.write(GFLADJ, Gfladj(n));
            }
        }
        let clk = if p.ref_clk_hz != 0 {
            RefClk::from_rate(p.ref_clk_hz)
        } else {
            RefClk::from_period(p.ref_clk_period_ns)
        };
        let Some(c) = clk else { return };
        self.regs
            .modify(GUCTL, |g: Guctl| g.with(Guctl::REFCLKPER, c.period));
        if v.is_prior(Ip::Dwc3, rev::DWC3_250A) {
            return;
        }
        let lpm = self.has(Quirks::GFLADJ_REFCLK_LPM_SEL);
        self.regs.modify(GFLADJ, |f: Gfladj| {
            let f = f
                .with(Gfladj::REFCLK_FLADJ, c.fladj)
                .with(Gfladj::DECR_240MHZ, c.decr)
                .with(Gfladj::DECR_240MHZ_PLS1, u32::from(c.decr_pls1));
            if lpm {
                f.with(Gfladj::REFCLK_LPM_SEL, 1)
            } else {
                f
            }
        });
    }

    /// `dwc3_config_threshold()`.
    fn thresholds(&self) {
        let p = &self.cfg.props;
        let dwc3 = self.detected.version.is_ip(Ip::Dwc3);
        if !dwc3 && self.detected.dr_mode == DrMode::Host {
            let rx = self.regs.read(GRXTHRCFG).0;
            if let Some(n) = threshold::apply(
                rx,
                Layout::Dwc31Periodic,
                p.rx_thr_num_pkt_prd,
                p.rx_max_burst_prd,
            ) {
                self.regs.write(GRXTHRCFG, regs::Grxthrcfg(n));
            }
            let tx = self.regs.read(GTXTHRCFG);
            if let Some(n) = threshold::apply(
                tx,
                Layout::Dwc31Periodic,
                p.tx_thr_num_pkt_prd,
                p.tx_max_burst_prd,
            ) {
                self.regs.write(GTXTHRCFG, n);
            }
        }
        let (rxl, txl) = if dwc3 {
            (Layout::Dwc3Rx, Layout::Dwc3Tx)
        } else {
            (Layout::Dwc31, Layout::Dwc31)
        };
        let rx = self.regs.read(GRXTHRCFG).0;
        if let Some(n) = threshold::apply(rx, rxl, p.rx_thr_num_pkt, p.rx_max_burst) {
            self.regs.write(GRXTHRCFG, regs::Grxthrcfg(n));
        }
        let tx = self.regs.read(GTXTHRCFG);
        if let Some(n) = threshold::apply(tx, txl, p.tx_thr_num_pkt, p.tx_max_burst) {
            self.regs.write(GTXTHRCFG, n);
        }
    }

    /// `dwc3_core_init()`: PHY interface setup, the core soft reset, global
    /// control, clocks, bus configuration, the event buffer, and the
    /// version workarounds in `GUCTL1/2/3` and `LLUCTL`. The PHY
    /// framework's `phy_init()`/`phy_power_on()` and the ULPI bus are the
    /// caller's (before this). On failure the state is [`State::Failed`].
    pub async fn init<H, M2, D>(&mut self, hal: &H, ev: &mut EventBuffer<M2, D>) -> Result<()>
    where
        H: Sleep + Diag + ?Sized,
        M2: Mmio,
        D: DmaBuffer,
    {
        lifecycle::enter(hal, &mut self.state, State::Initializing);
        let r = self.init_inner(hal, ev).await;
        let to = if r.is_ok() {
            State::Ready
        } else {
            State::Failed
        };
        lifecycle::enter(hal, &mut self.state, to);
        r
    }

    async fn init_inner<H, M2, D>(&mut self, hal: &H, ev: &mut EventBuffer<M2, D>) -> Result<()>
    where
        H: Sleep + Diag + ?Sized,
        M2: Mmio,
        D: DmaBuffer,
    {
        let d = self.detected;
        let v = d.version;
        // dwc3_phy_setup()
        for i in 0..usize::from(d.usb3_ports) {
            self.ss_phy_setup(i);
        }
        for i in 0..usize::from(d.usb2_ports) {
            self.hs_phy_setup(i);
        }
        self.ulpi_setup();
        soft_reset(
            hal,
            &self.regs,
            &v,
            &self.cfg.timeouts,
            self.role == Some(Role::Host),
        )
        .await?;
        self.regs.write(GUID, GUID_VALUE);
        self.setup_global_control(hal);
        let g = self.regs.read(GCTL).0;
        if let Some(n) = power_down_scale(g, self.cfg.props.susp_clk_hz) {
            self.regs.write(GCTL, Gctl(n));
        }
        self.clocks();
        // dwc3_config_soc_bus()
        if let Some(info) = self.cfg.props.gsbuscfg0_reqinfo {
            self.regs.modify(GSBUSCFG0, |b: Gsbuscfg0| {
                b.with(Gsbuscfg0::REQINFO, u32::from(info))
            });
        }
        ev.program()?;
        // "ENDXFER polling is available on version 3.10a and later of the
        // DWC_usb3 controller. It is NOT available in the DWC_usb31".
        if v.is_within(Ip::Dwc3, rev::DWC3_310A, rev::ANY) {
            self.regs
                .modify(GUCTL2, |g: Guctl2| g.with(Guctl2::RST_ACTBITLATER, 1));
        }
        // STAR 9001285599: no PM timer ECN on 3.20a.
        if v.is(Ip::Dwc3, rev::DWC3_320A) {
            self.regs
                .modify(GUCTL2, |g: Guctl2| g.without(Guctl2::LC_TIMER));
        }
        if self.has(Quirks::RESUME_HS_TERMINATIONS) {
            self.regs
                .modify(GUCTL1, |g: Guctl1| g.with(Guctl1::RESUME_OPMODE_HS_HOST, 1));
        }
        if !v.is_prior(Ip::Dwc3, rev::DWC3_250A) {
            let mut g: Guctl1 = self.regs.read(GUCTL1);
            if !v.is_prior(Ip::Dwc3, rev::DWC3_290A) {
                g = g.with(Guctl1::DEV_L1_EXIT_BY_HW, 1);
            }
            if !v.is_prior(Ip::Dwc3, rev::DWC3_300A) {
                g = g.with(Guctl1::DEV_DECOUPLE_L1L2_EVT, 1);
            }
            for (q, f) in [
                (
                    Quirks::DIS_TX_IPGAP_LINECHECK,
                    Guctl1::TX_IPGAP_LINECHECK_DIS,
                ),
                (Quirks::PARKMODE_DISABLE_SS, Guctl1::PARKMODE_DISABLE_SS),
                (Quirks::PARKMODE_DISABLE_HS, Guctl1::PARKMODE_DISABLE_HS),
            ] {
                if self.has(q) {
                    g = g.with(f, 1);
                }
            }
            if v.is_within(Ip::Dwc3, rev::DWC3_290A, rev::ANY) {
                // Linux tests the property here; dwc3_check_params() has
                // not resolved an unknown speed yet.
                let usb2_only = matches!(
                    self.cfg.props.maximum_speed,
                    Some(Speed::Full | Speed::High)
                );
                g = g.with(Guctl1::DEV_FORCE_20_CLK_FOR_30_CLK, u32::from(usb2_only));
            }
            self.regs.write(GUCTL1, g);
        }
        self.thresholds();
        if d.hwparams.mode() != HwMode::Gadget
            && v.is_ip(Ip::Dwc31)
            && self.cfg.props.maximum_speed == Some(Speed::Super)
        {
            for i in 0..usize::from(d.usb3_ports) {
                self.regs.modify(LLUCTL.at(i, 0x80), |l: Lluctl| {
                    l.with(Lluctl::FORCE_GEN1, 1)
                });
            }
        }
        // STAR 9001346572: USB 2 internal retry on DWC_usb31 1.70a/1.80a.
        if v.is_within(Ip::Dwc31, rev::DWC31_170A, rev::DWC31_180A) {
            self.regs
                .modify(GUCTL3, |g: Guctl3| g.with(Guctl3::USB20_RETRY_DISABLE, 1));
        }
        Ok(())
    }

    /// `dwc3_set_prtcap()`: switch `GCTL.PRTCAPDIR`, first clearing the PHY
    /// suspend enables on a DRD core whose role changes (they "should be
    /// cleared during mode switching").
    pub fn set_prtcap(&mut self, mode: u32, ignore_susphy: bool) {
        let g: Gctl = self.regs.read(GCTL);
        if self.detected.hwparams.mode() == HwMode::Drd
            && !ignore_susphy
            && g.get(Gctl::PRTCAPDIR) != mode
        {
            self.susphy(false);
        }
        self.regs.write(GCTL, g.with(Gctl::PRTCAPDIR, mode));
    }

    fn susphy(&self, enable: bool) {
        enable_susphy(
            &self.regs,
            self.q(),
            self.detected.usb2_ports,
            self.detected.usb3_ports,
            enable,
        );
    }

    /// `dwc3_power_off_all_roothub_ports()`: clear `PORT_POWER` in every
    /// root port's PORTSC (read-modify-write, as Linux does). Returns the
    /// number of ports touched; 0 if the window reads all ones.
    fn power_off_root_ports(&self) -> u32 {
        let x = self.xhci_window();
        let w0 = x.read32(regs::xhci::CAPLENGTH);
        let p1 = x.read32(regs::xhci::HCSPARAMS1);
        if w0 == u32::MAX || p1 == u32::MAX {
            return 0;
        }
        let op = regs::xhci::caplength(w0);
        let ports = regs::xhci::max_ports(p1);
        for i in 0..ports as usize {
            let off = op + regs::xhci::PORTSC_BASE + regs::xhci::PORTSC_STRIDE * i;
            let v = x.read32(off);
            x.write32(off, v & !regs::xhci::PORT_POWER);
        }
        ports
    }

    /// `dwc3_host_init()` minus the platform device: power the root ports
    /// off, choose the `xhci-plat` properties, and `GUCTL3.SPLITDISABLE`
    /// when asked (`__dwc3_set_mode()`).
    fn host_init(&self) -> XhciHandoff {
        let ports = self.power_off_root_ports();
        let mut props = XhciProps::SG_TRB_CACHE_SIZE | XhciProps::WRITE_64_HI_LO;
        if self.has(Quirks::USB3_LPM_CAPABLE) {
            props |= XhciProps::USB3_LPM_CAPABLE;
        }
        if self.has(Quirks::USB2_LPM_DISABLE) {
            props |= XhciProps::USB2_LPM_DISABLE;
        }
        if self
            .detected
            .version
            .is_within(Ip::Dwc3, rev::ANY, rev::DWC3_300A)
        {
            props |= XhciProps::BROKEN_PORT_PED;
        }
        if self.has(Quirks::DIS_SPLIT) {
            self.regs
                .modify(GUCTL3, |g: Guctl3| g.with(Guctl3::SPLITDISABLE, 1));
        }
        XhciHandoff {
            base: regs::XHCI_REGS_START,
            len: regs::XHCI_REGS_END + 1,
            props,
            num_hc_interrupters: self.cfg.props.num_hc_interrupters.min(8),
            ports_powered_off: ports,
        }
    }

    /// `dwc3_core_init_mode()`: enter the role `dr_mode` gives. Host and
    /// peripheral modes switch `PRTCAPDIR` directly; OTG (a role switch or
    /// cable notifier) enters the default role through
    /// [`set_role`](Self::set_role). The OTG block's ID-pin machine
    /// (`dwc3_otg_init()`) is not implemented: an OTG core without a role
    /// source is `Unsupported(OtgBlock)`.
    pub async fn start<H, M2, D>(
        &mut self,
        hal: &H,
        ev: &mut EventBuffer<M2, D>,
    ) -> Result<RoleChange>
    where
        H: Sleep + Diag + ?Sized,
        M2: Mmio,
        D: DmaBuffer,
    {
        if !matches!(self.state, State::Ready) {
            return Err(Invalid::WrongRole.into());
        }
        match self.detected.dr_mode {
            DrMode::Peripheral => {
                self.set_prtcap(GCTL_PRTCAP_DEVICE, false);
                self.role = Some(Role::Device);
                lifecycle::enter(hal, &mut self.state, State::Device);
                Ok(RoleChange::Device)
            }
            DrMode::Host => {
                self.set_prtcap(GCTL_PRTCAP_HOST, false);
                self.role = Some(Role::Host);
                let h = self.host_init();
                lifecycle::enter(hal, &mut self.state, State::Host);
                Ok(RoleChange::Host(h))
            }
            DrMode::Otg | DrMode::Unknown => {
                let role_source = self.has(Quirks::USB_ROLE_SWITCH) || self.has(Quirks::EXTCON);
                if !role_source {
                    return Err(Unsupported::OtgBlock.into());
                }
                // dwc3_setup_role_switch(): the default mode.
                let role = if self.cfg.props.role_switch_default == DrMode::Host {
                    Role::Host
                } else {
                    Role::Device
                };
                self.set_role(hal, role, ev).await
            }
        }
    }

    /// `__dwc3_set_mode()`: leave the current role, reset the core on
    /// DWC_usb3 and DWC_usb31 before 1.90a (`GCTL.CORESOFTRESET` held
    /// [`Timeouts::mode_switch`]), switch `PRTCAPDIR`, and enter the new
    /// role. Leaving device role assumes the caller stopped its
    /// [`Gadget`] (`dwc3_gadget_exit()`); the event buffer is cleaned up
    /// here and set up again on entering it.
    pub async fn set_role<H, M2, D>(
        &mut self,
        hal: &H,
        role: Role,
        ev: &mut EventBuffer<M2, D>,
    ) -> Result<RoleChange>
    where
        H: Sleep + Diag + ?Sized,
        M2: Mmio,
        D: DmaBuffer,
    {
        if self.detected.dr_mode != DrMode::Otg {
            // dwc3_set_mode(): "if (dwc->dr_mode != USB_DR_MODE_OTG) return"
            return Err(Unsupported::Role.into());
        }
        if !matches!(self.state, State::Ready | State::Host | State::Device) {
            return Err(Invalid::WrongRole.into());
        }
        if self.role == Some(role) {
            return Ok(RoleChange::Unchanged);
        }
        match self.role {
            Some(Role::Host) => self.susphy(true),
            Some(Role::Device) => ev.cleanup()?,
            None => {}
        }
        if self.role.is_some() && self.detected.version.role_switch_core_reset() {
            self.regs
                .modify(GCTL, |g: Gctl| g.with(Gctl::CORESOFTRESET, 1));
            // "Wait for internal clocks to synchronized."
            hal.sleep(self.cfg.timeouts.mode_switch).await;
            let g: Gctl = self.regs.read(GCTL);
            if g.is_all_ones() {
                return Err(Error::Gone);
            }
            self.regs.write(GCTL, g.without(Gctl::CORESOFTRESET));
        }
        self.set_prtcap(role.prtcap(), false);
        self.role = Some(role);
        Ok(match role {
            Role::Host => {
                let h = self.host_init();
                lifecycle::enter(hal, &mut self.state, State::Host);
                RoleChange::Host(h)
            }
            Role::Device => {
                soft_reset(
                    hal,
                    &self.regs,
                    &self.detected.version,
                    &self.cfg.timeouts,
                    false,
                )
                .await?;
                ev.program()?;
                lifecycle::enter(hal, &mut self.state, State::Device);
                RoleChange::Device
            }
        })
    }

    /// `dwc3_xhci_plat_start()`: once the caller's xHCI driver has started
    /// the host, let the PHYs suspend.
    pub fn host_started(&self) {
        if self.role == Some(Role::Host) {
            self.susphy(true);
        }
    }

    /// The gadget side, for the device role: the device registers through
    /// `regs` (a handle to the same block), ep0's memory (at least
    /// [`gadget::EP0_MEM_BYTES`](crate::gadget::EP0_MEM_BYTES), 16-byte
    /// aligned). Touches nothing.
    pub fn gadget<M2: Mmio, D: DmaBuffer>(&self, regs: M2, ep0: D) -> Result<Gadget<M2, D>> {
        if self.role != Some(Role::Device) {
            return Err(Invalid::WrongRole.into());
        }
        Gadget::new(regs, ep0, self.gadget_info())
    }

    /// What a [`Gadget`] needs to know about this core.
    #[must_use]
    pub const fn gadget_info(&self) -> GadgetInfo {
        GadgetInfo {
            version: self.detected.version,
            hwparams: self.detected.hwparams,
            props: self.cfg.props,
            maximum_speed: self.detected.maximum_speed,
            max_ssp_rate: self.detected.max_ssp_rate,
            imod_interval: self.detected.imod_interval,
            timeouts: self.cfg.timeouts,
            retries: self.cfg.retries,
            usb2_ports: self.detected.usb2_ports,
            usb3_ports: self.detected.usb3_ports,
        }
    }

    /// `dwc3_core_exit_mode()`: drop the role ("de-assert DRVVBUS for HOST
    /// and OTG mode" by switching `PRTCAPDIR` to device without touching
    /// the PHY suspend bits).
    pub fn exit<H: Diag + ?Sized>(&mut self, hal: &H) {
        self.set_prtcap(GCTL_PRTCAP_DEVICE, true);
        self.role = None;
        lifecycle::enter(hal, &mut self.state, State::Stopped);
    }

    /// The core soft reset on its own (`dwc3_core_soft_reset()`).
    pub async fn soft_reset<H: Sleep + Diag + ?Sized>(&self, hal: &H) -> Result<()> {
        soft_reset(
            hal,
            &self.regs,
            &self.detected.version,
            &self.cfg.timeouts,
            self.role == Some(Role::Host),
        )
        .await
    }

    /// The role `GSTS.CURMOD` reports (0 device, 1 host), `None` if gone.
    #[must_use]
    pub fn current_mode(&self) -> Option<Role> {
        let g = self.regs.read(regs::GSTS);
        if g.is_all_ones() {
            return None;
        }
        Some(if g.get(regs::Gsts::CURMOD) == 1 {
            Role::Host
        } else {
            Role::Device
        })
    }

    /// The OTG role `GCTL.PRTCAPDIR` holds (`DWC3_GCTL_PRTCAP_OTG` is 3).
    #[must_use]
    pub fn prtcap(&self) -> u32 {
        self.regs.read(GCTL).get(Gctl::PRTCAPDIR)
    }

    /// `dwc3_err_recovery_work()`'s ladder: what to do after an error.
    /// A [`Fault::EventCount`](crate::Fault) or a gadget that stopped
    /// answering needs the core re-initialised (soft disconnect,
    /// [`init`](Self::init), reconnect); after
    /// [`Retries::err_recovery`] attempts in a row without a bus reset in
    /// between, give up. [`Controller::recovered`] resets the count.
    pub fn escalation(&mut self, e: &Error) -> Escalation {
        match e {
            Error::Gone => Escalation::Remove,
            Error::Device(crate::error::Fault::EventCount { .. }) | Error::Timeout { .. } => {
                self.recoveries += 1;
                if self.recoveries > self.cfg.retries.err_recovery {
                    Escalation::GiveUp
                } else {
                    Escalation::Reinit
                }
            }
            _ => Escalation::None,
        }
    }

    /// A USB reset arrived with no recovery in progress
    /// (`dwc3_gadget_reset_interrupt()`: "The controller is recovered").
    pub fn recovered(&mut self) {
        self.recoveries = 0;
    }

    /// Mark the controller failed (a caller that gave up).
    pub fn fail<H: Diag + ?Sized>(&mut self, hal: &H) {
        lifecycle::enter(hal, &mut self.state, State::Failed);
    }

    /// `DSTS.DEVCTRLHLT`: is the device controller halted? (Read by
    /// `dwc3_event_buffers_cleanup()`.)
    #[must_use]
    pub fn device_halted(&self) -> bool {
        self.regs.read(DSTS).is_set(regs::Dsts::DEVCTRLHLT)
    }

    /// `DWC3_GCTL_PRTCAP_OTG` for callers that inspect [`prtcap`](Self::prtcap).
    pub const PRTCAP_OTG: u32 = GCTL_PRTCAP_OTG;
}

/// What the caller does after an error ([`Controller::escalation`]).
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum Escalation {
    /// Nothing beyond reporting it.
    None,
    /// Re-initialise the core (`dwc3_err_recovery_work()`).
    Reinit,
    /// `DWC3_ERR_UNRECOVERABLE`: stop using the controller.
    GiveUp,
    /// The controller left the bus.
    Remove,
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn pwrdnscale() {
        // 32 kHz suspend clock: scale 2.
        assert_eq!(power_down_scale(0, 32_000), Some(2 << 19));
        assert_eq!(power_down_scale(2 << 19, 32_000), None);
        assert_eq!(power_down_scale(6 << 19, 32_000), None);
        assert_eq!(power_down_scale(7 << 19, 32_000), Some(2 << 19));
        assert_eq!(power_down_scale(0x1234, 0), None);
    }

    #[test]
    fn dr_mode_resolution() {
        let v330 = Version::identify(0x5533_330a, 0, 0).unwrap();
        let v300 = Version::identify(0x5533_300a, 0, 0).unwrap();
        let p = Properties::LINUX;
        assert_eq!(dr_mode(&p, HwMode::Drd, &v330), DrMode::Peripheral);
        assert_eq!(dr_mode(&p, HwMode::Drd, &v300), DrMode::Otg);
        assert_eq!(dr_mode(&p, HwMode::Gadget, &v300), DrMode::Peripheral);
        assert_eq!(dr_mode(&p, HwMode::Host, &v330), DrMode::Host);
        let rs = p.with(Quirks::USB_ROLE_SWITCH).dr_mode(DrMode::Otg);
        assert_eq!(dr_mode(&rs, HwMode::Drd, &v330), DrMode::Otg);
    }

    #[test]
    fn for_pci() {
        use hw::pci::{PciId, vendor};
        let c = Config::for_pci(PciKey::new(PciId::new(vendor::INTEL, 0x9a15))).unwrap();
        assert_eq!(c.props.dr_mode, DrMode::Peripheral);
        assert_eq!(c.timeouts, Timeouts::LINUX);
        assert!(Config::for_pci(PciKey::new(PciId::new(vendor::INTEL, 0x0001))).is_none());
    }
}
