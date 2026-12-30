//! Qualcomm UFSHCI / QUniPro with a QMP M-PHY.
//!
//! Use [`Controller::new_qcom`] after supplying the host clocks and
//! rails. It reads the IP revision and standard capabilities. The
//! controller takes the ordinary [`Controller::bring_up`] path, including
//! vendor processing on **each** HCE attempt and link retry. The same
//! path runs in [`Controller::reset_and_restore`]. The additional
//! [`Resources`] value is held only by the control context.
//!
//! linux: `drivers/scsi/ufs/ufs-qcom.c` in the Qualcomm kernel,
//! `drivers/ufs/host/ufs-qcom.c` for current timer field definitions,
//! and `drivers/phy/qualcomm/phy-qcom-ufs{,-qmp-v3}.c`. SM8850 follows
//! the same files and `phy-qcom-ufs-qmp-v4-canoe.c` in its 6.12 vendor
//! kernel.
//!
//! On SM8850 the host mapping `M` covers `ufs_mem` through `mcq_sqd`,
//! 0x2_3000 bytes, so that one window reaches the vendor and queue
//! registers. `mcq_vs` lies inside it at 0x2_0000.

use crate::platform::{Host, IdleTimer, Limits, Platform, Sealed, read, update};
use crate::quirks::{MAX_SUPP_MAC, McqOpr, ufs_vendor};
use crate::regs::{self as hci, Cap};
use crate::wire::{
    desc::ref_clk,
    uic::{self, PaLayerAttr, attr},
};
use crate::{Board, Controller, DevQuirks, Error, Fault, Invalid, LinkState, Quirks, Result, Wait};
use core::time::Duration;
use hw::time::{ms, us};
use hw::{Bound, Fence, Hal, Mmio, wait};

mod bus;
pub use bus::{Speed, bandwidth};
pub mod clock;
pub mod phy;
pub mod regs;
pub mod resources;
mod shared;
pub use clock::{Rates, Revision, Timers};
use qcom_ice as ice;
pub use resources::{Action, Gate, Reset, Resources};
pub use shared::{Floor, SharedIce, split};

/// `ufs_qcom_op_runtime_config()`: four 0x40-byte blocks per queue in
/// `mcq_sqd`, at its distance from `ufs_mem` in the SM8850 device tree.
const SM8850_QUEUES: McqOpr = McqOpr::Fixed {
    sqd: 0x2_1000,
    sqis: 0x2_1040,
    cqd: 0x2_1080,
    cqis: 0x2_10c0,
    stride: 0x100,
};

/// `KLU*` parts in `ufs_qcom_dev_fixups[]` that need de-emphasis.
const DEEMPHASIS: [&[u8]; 7] = [
    b"KLUEG4RHHD-B0G1",
    b"KLUFG8RHHD-B0G1",
    b"KLUGGARHHD-B0G1",
    b"KLUEG4RHHF-F0G1",
    b"KLUFG8RHHF-F0G1",
    b"KLUFG4NHHB-F0G1",
    b"KLUGG8NHHB-F0G1",
];

/// How an explicit [crate::pm::Target::Sleep] treats the QMP v3 PHY.
/// Automatic Hibern8 and rate changes never withdraw PHY supplies.
///
/// Use collapse only with retained PHY register and host domains,
/// powered HCE and ICE, and a readable PCS-ready bit on restoration.
/// The caller retains any separate host reference-pad vote.
#[derive(Debug, Default, Clone, Copy, PartialEq, Eq)]
pub enum RuntimePhy {
    /// Gate lane clocks and the device reference. Leave QMP powered.
    #[default]
    Retain,
    /// Power down the analogue block and withdraw all PHY resources.
    /// Use for a PHY-local `vddp-ref-clk` or an absent pad supply.
    Collapse,
    /// Preserve [Gate::Pad] across Hibern8. Select this when the gate
    /// controls the host's `qcom,vddp-ref-clk` supply, which can remain
    /// on even when the PLL's vote on the same regulator is withdrawn.
    CollapseKeepPad,
}

/// Mandatory holds and wait bounds in the Qualcomm integration.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct Timeouts {
    /// Low pulse and minimum recovery time for device reset.
    pub device_reset: Duration,
    /// Host reset assert time.
    pub host_reset: Duration,
    /// Clock settling time after host reset.
    pub host_release: Duration,
    /// Settling time after either edge of PHY reset.
    pub phy_reset: Duration,
    /// M-PHY PCS ready after SERDES_START or analogue power restoration.
    pub pcs: Bound,
    /// TX FSM after HCE.
    pub tx: Bound,
    /// REF_CLK stable before entering HS.
    pub reference: Duration,
    /// Extra margin after a device-reported bRefClkGatingWait.
    pub gating_margin: Duration,
    /// Minimum delay before gating REF_CLK on pre-3.0 devices.
    pub gating_min: Duration,
}

impl Timeouts {
    /// linux: `ufs_qcom_host_reset()`, `ufs_qcom_device_reset()`,
    /// `ufs_qcom_reset_assert()`, `ufs_qcom_phy_qmp_v3_is_pcs_ready()`,
    /// `ufs_qcom_check_hibern8()`, `ufs_qcom_dev_ref_clk_ctrl()`.
    pub const LINUX: Self = Self {
        device_reset: us(10),
        host_reset: us(200),
        host_release: ms(1),
        phy_reset: ms(1),
        pcs: Bound::new(ms(1000), us(10)),
        tx: Bound::new(ms(100), us(100)),
        reference: us(50),
        gating_margin: us(10),
        gating_min: us(1),
    };
}

/// The physical resources and limits are supplied by the embedder.
#[derive(Debug, Clone, Copy)]
pub struct Config {
    /// Common UFSHCI policy. QMP v3 hosts use the legacy doorbell.
    pub host: crate::Config,
    /// The attached PHY.
    pub phy: phy::Generation,
    /// Division of the inline engine, on revision 5 and later.
    pub shared_ice: Option<SharedIce>,
    /// Actual input rates at attachment.
    pub rates: Rates,
    /// External device clock in Hz, if the host programs bRefClkFreq.
    pub reference_hz: Option<u32>,
    /// Wired lanes and the PHY's maximum HS gear and series.
    pub limits: Limits,
    /// Bypass CFGREADY when the platform requires the sampling workaround.
    pub bypass_cfgready: bool,
    /// Auto-Hibern8 timer. `None` disables hardware idle entry.
    pub idle: Option<IdleTimer>,
    /// Additional platform waits.
    pub timeouts: Timeouts,
}

impl Config {
    /// QMP v3 defaults. The caller supplies clocks, lanes and link policy.
    pub const fn qmp_v3(rates: Rates, limits: Limits) -> Self {
        let mut host = crate::Config::for_board(Board {
            name: "qunipro",
            write_booster: true,
            ..Board::GENERIC
        });
        host.use_mcq = false;
        Self {
            host,
            phy: phy::Generation::V3,
            shared_ice: None,
            rates,
            reference_hz: None,
            limits,
            bypass_cfgready: false,
            idle: Some(IdleTimer::QCOM),
            timeouts: Timeouts::LINUX,
        }
    }

    /// SM8850 with QMP v4 and multi-queue. Take `limits` from
    /// [`sm8850_limits`]. The device tree lists 100 and 403 MHz for both
    /// clocks.
    pub const fn sm8850(rates: Rates, limits: Limits) -> Self {
        let mut c = Self::qmp_v3(rates, limits);
        c.phy = phy::Generation::V4Canoe;
        c.shared_ice = Some(SharedIce::SM8850);
        c.host.use_mcq = true;
        c.host.board.mcq = SM8850_QUEUES;
        c.host.board.mac = Some(MAX_SUPP_MAC);
        c
    }
}

/// The gear and series that both the controller and the soldered device
/// reach, before the link exists. The boot loader leaves the device's
/// specification version in a scratch register: a UFS 4 device gets the
/// HS-G5 calibration, anything older or unrecorded HS-G4.
///
/// linux: `ufs_qcom_setup_max_hs_gear()`, `ufs_qcom_parse_limits()`.
pub fn sm8850_limits<M: Mmio>(host: &M, lanes: u8) -> Result<Limits> {
    let revision = Revision::decode(read(host, regs::REG_UFS_HW_VERSION)?)?;
    if !phy::Generation::V4Canoe.serves(revision.major) {
        return Err(Invalid::PhyPairing(revision.major).into());
    }
    let max = (read(host, regs::REG_UFS_PARAM0)? >> 4 & 7) as u8;
    let device = read(host, regs::REG_UFS_DEBUG_SPARE_CFG)? >> 4 & 0xf;
    let limits = Limits {
        lanes,
        hs_gear: max.min(if device >= 4 { 5 } else { 4 }),
        series: crate::platform::Series::B,
    };
    limits.validate(phy::Generation::V4Canoe.max_gear())?;
    Ok(limits)
}

/// Completion queues with new entries, one bit per queue. For the shared
/// interrupt line. Queues with their own vector do not need it.
/// linux: `ufs_qcom_get_outstanding_cqs()`.
#[inline]
pub fn outstanding_queues<M: Mmio>(host: &M) -> Result<u32> {
    read(host, regs::UFS_MEM_CQIS_VS)
}

// An interrupted provider action is reversible. A dropped UIC timer
// command may still be executing and requires a cold link restart.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
enum RateState {
    Stable,
    Provider,
    Timers,
}

/// Controller-owned PHY, power sequence and timing state.
pub struct Qcom<P, R> {
    phy: phy::Qmp<P>,
    shared_ice: Option<SharedIce>,
    ice: Option<(ice::Engine<P>, ice::Profile)>,
    resources: crate::platform::Effects<Action, R>,
    live: usize,
    pad_held: bool,
    runtime_phy: RuntimePhy,
    vote_parked: bool,
    revision: Revision,
    limits: Limits,
    reference: Option<u32>,
    rates: Rates,
    timers: Timers,
    rate_state: RateState,
    bypass_cfgready: bool,
    idle: Option<IdleTimer>,
    timeouts: Timeouts,
}

impl<P: Mmio, R> Qcom<P, R> {
    /// Vendor hardware version from the host mapping.
    pub const fn revision(&self) -> Revision {
        self.revision
    }
    /// Policy selected for the next explicit runtime sleep.
    pub const fn runtime_phy(&self) -> RuntimePhy {
        self.runtime_phy
    }
    /// An interrupted clock provider request can be reconciled in
    /// Hibern8 by retrying [Controller::scale_clocks]. This remains true
    /// until repair of the corresponding timers has begun.
    pub const fn rate_pending(&self) -> bool {
        matches!(self.rate_state, RateState::Provider)
    }

    /// Last committed operating point.
    pub const fn rates(&self) -> Rates {
        self.rates
    }
    /// External resource provider.
    pub const fn resources(&self) -> &R {
        &self.resources.provider
    }
    /// A dropped provider operation awaiting repair.
    pub const fn pending_resource(&self) -> Option<Action> {
        self.resources.pending
    }
    /// Access the optional inline engine, for example to clone its IRQ handle.
    pub fn ice(&self) -> Option<&ice::Engine<P>> {
        self.ice.as_ref().map(|(engine, _)| engine)
    }
    /// Capabilities for the caller's slot provider.
    pub fn profile(&self) -> Option<ice::Profile> {
        self.ice_profile()
    }
    /// Return both mappings and the provider after shutdown.
    pub fn into_parts(self) -> (P, Option<ice::Engine<P>>, R) {
        (
            self.phy.into_inner(),
            self.ice.map(|(e, _)| e),
            self.resources.provider,
        )
    }
}

impl<M: Mmio> Controller<M> {
    /// Attach to a QUniPro host wired to the QMP PHY in `cfg`.
    /// Host registers and the complete PHY block are separate mappings.
    /// No external resource is acquired before [`Controller::enable`].
    pub fn new_qcom<P: Mmio, R: Resources<Action>>(
        mmio: M,
        phy: P,
        resources: R,
        cfg: Config,
    ) -> Result<Controller<M, Qcom<P, R>>> {
        if cfg
            .host
            .quirks
            .intersects(Quirks::EXYNOS | Quirks::FMP_PRDT)
        {
            return Err(Invalid::DescriptorMode.into());
        }
        cfg.limits.validate(cfg.phy.max_gear())?;
        if let Some(shared) = &cfg.shared_ice {
            shared.validate()?;
        }
        let reference = cfg
            .reference_hz
            .map(|hz| ref_clk::from_hz(u64::from(hz)).ok_or(Invalid::Clock(hz)))
            .transpose()?;
        let raw = read(&mmio, regs::REG_UFS_HW_VERSION)?;
        let revision = Revision::decode(raw)?;
        if !cfg.phy.serves(revision.major) {
            return Err(crate::Unsupported::Revision(raw).into());
        }
        let timers = Timers::for_rates(revision, cfg.rates)?;
        let mut host = cfg.host;
        host.lanes_per_direction = cfg.limits.lanes;
        host.use_mcq &= cfg.phy == phy::Generation::V4Canoe;
        // linux: ufs_qcom_advertise_quirks(), ufs_qcom_get_ufs_hci_version().
        let version = if revision.major == 2 {
            host.quirks = host.quirks.with(Quirks::BROKEN_UFS_HCI_VERSION);
            Some(hci::ufshci_version(2, 0))
        } else {
            None
        };
        if cfg.idle.is_none() {
            host.quirks = host.quirks.with(Quirks::BROKEN_AUTO_HIBERN8);
        }
        let platform = Qcom {
            phy: phy::Qmp::new(phy, cfg.phy, cfg.limits.lanes),
            shared_ice: cfg.shared_ice.filter(|_| revision.major >= 5),
            ice: None,
            resources: crate::platform::Effects::new(resources),
            live: 0,
            pad_held: false,
            runtime_phy: RuntimePhy::Retain,
            vote_parked: false,
            limits: cfg.limits,
            reference,
            revision,
            rates: cfg.rates,
            timers,
            rate_state: RateState::Stable,
            bypass_cfgready: cfg.bypass_cfgready,
            idle: cfg.idle,
            timeouts: cfg.timeouts,
        };
        Controller::attach(mmio, &host, platform, version)
    }

    /// Attach a separately mapped ICE block. Keep the engine's clock
    /// live while the host is powered. No keys cross this interface.
    /// The secure provider must handle [`Action::Ice`] on each reset.
    pub fn new_qcom_with_ice<P: Mmio, R: Resources<Action>>(
        mmio: M,
        phy: P,
        engine: ice::Engine<P>,
        resources: R,
        cfg: Config,
    ) -> Result<Controller<M, Qcom<P, R>>> {
        let mut host = Self::new_qcom(mmio, phy, resources, cfg)?;
        if !host.cap().is_set(Cap::CS)
            || host.quirks().intersects(
                Quirks::BROKEN_HCE | Quirks::BROKEN_CRYPTO_ENABLE | Quirks::CUSTOM_CRYPTO_PROFILE,
            )
        {
            return Err(crate::Unsupported::Crypto.into());
        }
        let profile = ice::Profile::discover(host.mmio()).map_err(ice_error)?;
        host.platform.ice = Some((engine, profile));
        Ok(host)
    }
}

pub(crate) fn ice_error(error: ice::Error) -> Error {
    match error {
        ice::Error::Gone => Error::Gone,
        ice::Error::Timeout { timeout, .. } => Error::Timeout {
            waiting_for: Wait::Ice,
            timeout,
        },
        ice::Error::Device(e) => Fault::Ice(e).into(),
        ice::Error::Unsupported(e) => crate::Unsupported::Ice(e).into(),
        ice::Error::Invalid(e) => crate::Invalid::Ice(e).into(),
    }
}

impl<P, R> Sealed for Qcom<P, R> {}
impl<P: Mmio, R> Host for Qcom<P, R> {
    // linux: ufs_qcom_dev_fixups[].
    fn fixups(&self, manufacturer: u16, model: &[u8], q: DevQuirks) -> DevQuirks {
        match manufacturer {
            // The older vendor kernels have no rows for these.
            ufs_vendor::SAMSUNG if self.phy.generation() != phy::Generation::V3 => {
                let q = q
                    .with(DevQuirks::PA_HIBER8TIME)
                    .with(DevQuirks::PA_TX_HSG1_SYNC_LENGTH);
                if DEEMPHASIS.iter().any(|m| model.starts_with(m)) {
                    q.with(DevQuirks::PA_TX_DEEMPHASIS_TUNING)
                } else {
                    q
                }
            }
            ufs_vendor::WDC => q.with(DevQuirks::HOST_PA_TACTIVATE),
            ufs_vendor::SKHYNIX | ufs_vendor::MICRON => q.with(DevQuirks::DELAY_BEFORE_LPM),
            _ => q,
        }
    }
    fn limits(&self) -> Option<Limits> {
        Some(self.limits)
    }
    fn reference(&self) -> Option<u32> {
        self.reference
    }
    fn ice_profile(&self) -> Option<ice::Profile> {
        self.ice.as_ref().map(|(_, profile)| *profile)
    }
    fn idle(&self) -> Option<IdleTimer> {
        self.idle
    }
    const GATES_REFERENCE: bool = true;
}

impl<P: Mmio, R: Resources<Action>> Qcom<P, R> {
    async fn start_phy<H: Hal + ?Sized, M: Mmio>(&mut self, h: &H, m: &M) -> Result<()> {
        // linux: ufs_qcom_power_up_sequence(), ufs_qcom_hce_enable_notify().
        // A retry can reach here with the previous lane clocks still live.
        let base = self.base();
        if self.live > base {
            self.gates(h, base).await?;
        }
        self.reset(h).await?;
        // From revision 6 the reset has powered the PHY, and linux leaves its power
        // control alone until calibration.
        if self.live != base {
            self.gates(h, base).await?;
        }
        self.phy
            .calibrate(h, m, self.limits, &self.timeouts)
            .await?;
        update(m, regs::REG_UFS_CFG1, regs::QUNIPRO_SEL, regs::QUNIPRO_SEL)?;
        // linux: ufs_qcom_select_unipro_mode().
        if self.revision.major >= 5 {
            update(m, regs::REG_UFS_CFG0, regs::CFG0_LEGACY, 0)?;
        }
        h.fence(Fence::Full);
        self.gates(h, base + 2 * usize::from(self.limits.lanes))
            .await?;
        if let Some((engine, _)) = &mut self.ice {
            engine.start(h).await.map_err(ice_error)?;
        }
        Ok(())
    }
}

impl<P: Mmio, R: Resources<Action>, H: Hal + ?Sized> Platform<H> for Qcom<P, R> {
    async fn recover_resources(&mut self, _h: &H) -> Result<()> {
        self.resources.recover().await
    }
    async fn prepare<M: Mmio>(c: &mut Controller<M, Self>, h: &H) -> Result<()> {
        let (m, platform) = c.regions();
        if let Err(e) = platform.start_phy(h, m).await {
            if platform.resources.pending.is_some() {
                return Err(e);
            }
            if let Some((engine, _)) = &mut platform.ice {
                hw::ignore(h, Wait::IceCleanup, engine.stop(h).map_err(ice_error));
            }
            hw::ignore(h, Wait::ClockCleanup, platform.gates(h, 0).await);
            return Err(e);
        }
        Ok(())
    }

    async fn enabled<M: Mmio>(c: &mut Controller<M, Self>, h: &H) -> Result<()> {
        if let Some(shared) = c.platform.shared_ice {
            shared.program(c.mmio(), h)?;
        }
        if let Some(profile) = c.platform.ice_profile() {
            c.platform
                .resources
                .apply(Action::Ice(Some(profile)))
                .await?;
        }
        // linux: ufs_qcom_check_hibern8().
        let mut wait = wait::Paced::start(h, Wait::TxHibern8, c.platform.timeouts.tx);
        loop {
            let state = c.dme_get(h, regs::MPHY_TX_FSM_STATE).await?;
            if state == regs::TX_FSM_HIBERN8 {
                wait.ready(());
                return Ok(());
            }
            wait.not_yet(state).await?;
        }
    }

    async fn train<M: Mmio>(c: &mut Controller<M, Self>, h: &H) -> Result<()> {
        // linux: ufs_qcom_link_startup_notify(),
        // ufs_qcom_enable_hw_clk_gating(). QUniPro does not consume
        // TX_SYMBOL_CLK_NS_US or PA_LINK_STARTUP_TIMER.
        let t = c.platform.timers;
        c.system_timer(h, t)?;
        c.platform.phy.line_cfg(h, true)?;
        c.unipro_timer(h, t).await?;
        c.platform.rate_state = RateState::Stable;
        let all = regs::REG_UFS_CFG2_CGC_EN_ALL;
        update(c.mmio(), regs::REG_UFS_CFG2, all, all)?;
        if c.platform.revision.major >= 5 {
            let unused = regs::UNUSED_UNIPRO_CLK_GATED;
            update(c.mmio(), regs::UFS_AH8_CFG, unused, unused)?;
        }
        h.fence(Fence::Full);
        if c.platform.revision.major >= 3 {
            c.dme_modify(h, regs::DL_VS_CLK_CFG, 0x3ff, 0x3ff).await?;
            c.dme_modify(h, regs::PA_VS_CLK_CFG_REG, 0x1ff, 0x1ff)
                .await?;
        }
        // The controller otherwise rejects query requests over an unset
        // encryption configuration. linux: ufs_qcom_link_startup_notify().
        if c.platform.revision.major >= 5 {
            let check = regs::UTP_SCSI_CHECK_DIS;
            update(c.mmio(), regs::REG_UFS_CFG1, check, check)?;
            h.fence(Fence::Full);
        }
        if c.version() > hci::ufshci_version(1, 1) {
            c.dme_set(h, attr::PA_LOCAL_TX_LCC_ENABLE, 0).await?;
        }
        // linux: ufs_qcom_bypass_cfgready_signal().
        if c.platform.bypass_cfgready {
            c.dme_modify(h, regs::PA_VS_CONFIG_REG1, 1 << 23, 1 << 23)
                .await?;
            c.dme_modify(
                h,
                regs::PA_VS_CONFIG_REG2,
                (1 << 26) | (1 << 5) | (3 << 6),
                2 << 6,
            )
            .await?;
        }
        Ok(())
    }

    async fn linked<M: Mmio>(c: &mut Controller<M, Self>, h: &H) -> Result<()> {
        // linux: ufs_qcom_link_startup_post_change().
        if c.version() <= hci::ufshci_version(1, 1) {
            c.platform.phy.line_cfg(h, false)?;
        }
        if c.cap().is_set(Cap::AUTOH8) && !c.quirks().contains(Quirks::BROKEN_AUTO_HIBERN8) {
            let mask = regs::UFS_HW_CLK_CTRL_EN;
            update(c.mmio(), regs::UFS_AH8_CFG, mask, mask)?;
            h.fence(Fence::Full);
        }
        c.platform
            .resources
            .apply(Action::Bandwidth(Some(PaLayerAttr::AFTER_LINK_STARTUP)))
            .await?;
        c.platform.vote_parked = false;
        Ok(())
    }

    async fn tune<M: Mmio>(c: &mut Controller<M, Self>, h: &H) -> Result<()> {
        // linux: ufs_qcom_apply_dev_quirks(), ufs_qcom_override_pa_h8time().
        if c.dev_quirks().contains(DevQuirks::HOST_PA_SAVECONFIGTIME) {
            c.dme_modify(h, regs::PA_VS_CONFIG_REG1, 1 << 12, 1 << 12)
                .await?;
        }
        c.tune_activation(h).await?;
        if c.dev_quirks().contains(DevQuirks::PA_HIBER8TIME) {
            let ticks = c.dme_get(h, attr::PA_HIBERN8TIME).await?;
            c.dme_set(
                h,
                attr::PA_HIBERN8TIME,
                ticks.checked_add(1).ok_or(Fault::Timing)?,
            )
            .await?;
        }
        // linux: ufs_qcom_override_pa_tx_hsg1_sync_len().
        if c.dev_quirks().contains(DevQuirks::PA_TX_HSG1_SYNC_LENGTH) {
            c.dme_peer_set(h, attr::PA_TX_HSG1_SYNC_LENGTH, 0x4a)
                .await?;
        }
        Ok(())
    }

    async fn prepare_mode<M: Mmio>(
        c: &mut Controller<M, Self>,
        h: &H,
        mode: PaLayerAttr,
    ) -> Result<()> {
        // linux: ufs_qcom_pwr_change_notify().
        if !c.pwr_info().any_fast() && mode.any_fast() {
            c.device_clock(h, true).await?;
        }
        if c.dev_quirks().contains(DevQuirks::PA_TX_DEEMPHASIS_TUNING) {
            c.platform.phy.equalize(h)?;
        }
        let adapt = if mode.any_fast() && mode.gear_tx >= 4 {
            attr::PA_INITIAL_ADAPT
        } else {
            attr::PA_NO_ADAPT
        };
        let result = c.dme_set(h, attr::PA_TXHSADAPTTYPE, adapt).await;
        // Older UniPro implementations predate the adaptation attribute.
        if matches!(
            result,
            Err(Error::Device(Fault::Uic {
                result: uic::result::INVALID_ATTR,
                ..
            }))
        ) {
            hw::ignore(h, Wait::DmeSet, result);
            Ok(())
        } else {
            result
        }
    }

    fn wake<M: Mmio>(
        c: &mut Controller<M, Self>,
        _h: &H,
    ) -> impl core::future::Future<Output = Result<()>> {
        let p = &c.platform;
        let lanes = usize::from(p.limits.lanes);
        core::future::ready(if p.pending_resource().is_some() || p.rate_pending() {
            Err(Invalid::ResourcePending.into())
        } else if p.rate_state != RateState::Stable
            || p.vote_parked
            || p.live != p.base() + 2 * lanes
        {
            Err(Invalid::LinkState.into())
        } else {
            Ok(())
        })
    }

    async fn finish_mode<M: Mmio>(
        c: &mut Controller<M, Self>,
        h: &H,
        mode: PaLayerAttr,
    ) -> Result<()> {
        c.system_timer(h, c.platform.timers)?;
        c.platform
            .resources
            .apply(Action::Bandwidth(Some(mode)))
            .await?;
        if c.pwr_info().any_fast() && !mode.any_fast() {
            c.device_clock(h, false).await?;
        }
        Ok(())
    }
}

impl<M: Mmio, P: Mmio, R: Resources<Action>> Controller<M, Qcom<P, R>> {
    async fn dme_modify<H: Hal + ?Sized>(
        &mut self,
        h: &H,
        attr: u16,
        mask: u32,
        value: u32,
    ) -> Result<()> {
        let old = self.dme_get(h, attr).await?;
        self.dme_set(h, attr, (old & !mask) | (value & mask)).await
    }

    fn system_timer<H: Hal + ?Sized>(&self, h: &H, t: Timers) -> Result<()> {
        if read(self.mmio(), regs::REG_UFS_SYS1CLK_1US)? != t.sys1clk {
            self.mmio().write(regs::REG_UFS_SYS1CLK_1US, t.sys1clk);
            h.fence(Fence::Full);
            read(self.mmio(), regs::REG_UFS_SYS1CLK_1US)?;
        }
        Ok(())
    }

    async fn unipro_timer<H: Hal + ?Sized>(&mut self, h: &H, t: Timers) -> Result<()> {
        let old = self.dme_get(h, regs::DME_VS_CORE_CLK_CTRL).await?;
        self.dme_set(h, regs::DME_VS_CORE_CLK_CTRL, t.core_clock(old))
            .await?;
        if let Some(value) = t.cycles_40ns {
            self.dme_modify(
                h,
                regs::PA_VS_CORE_CLK_40NS_CYCLES,
                regs::PA_VS_CORE_CLK_40NS_CYCLES_MASK,
                value,
            )
            .await?;
        }
        Ok(())
    }

    /// Give each completion queue its own message-signalled interrupt.
    /// The controller writes the queue number to `doorbell`, which the
    /// caller got from its interrupt controller. Call after every
    /// multi-queue bring-up, since a host reset clears it.
    ///
    /// linux: `ufshcd_mcq_config_esi()`, `ufs_qcom_config_esi()`,
    /// `ufshcd_mcq_enable_esi()`.
    pub fn enable_queue_interrupts<H: Hal + ?Sized>(
        &mut self,
        h: &H,
        doorbell: hw::BusAddr,
    ) -> Result<()> {
        if !self.use_mcq() {
            return Err(crate::Unsupported::Mcq.into());
        }
        if self.state() != crate::State::Operational {
            return Err(Invalid::LinkState.into());
        }
        let m = self.mmio();
        m.write(hci::REG_UFS_ESILBA, doorbell.0 as u32);
        m.write(hci::REG_UFS_ESIUBA, (doorbell.0 >> 32) as u32);
        if self.platform.revision.major == 6 {
            let vectors = (regs::MAX_ESI_VEC - 1) << regs::ESI_VEC_MASK.trailing_zeros();
            update(m, regs::REG_UFS_CFG3, regs::ESI_VEC_MASK, vectors)?;
        }
        let enable = hci::ESI_ENABLE;
        update(m, hci::REG_UFS_MEM_CFG, enable, enable)?;
        h.fence(Fence::Full);
        Ok(())
    }

    /// Select the next runtime sleep policy without changing hardware.
    /// Call after attach or between PM sessions with an active link.
    /// [RuntimePhy::Retain] is the default on every revision.
    pub fn set_runtime_phy(&mut self, policy: RuntimePhy) -> Result<()> {
        if !matches!(
            (self.state(), self.link()),
            (crate::State::Reset, LinkState::Off) | (crate::State::Operational, LinkState::Active)
        ) {
            return Err(Invalid::LinkState.into());
        }
        if self.platform.pending_resource().is_some() {
            return Err(Invalid::ResourcePending.into());
        }
        self.platform.runtime_phy = policy;
        Ok(())
    }

    /// linux: `ufs_qcom_dev_ref_clk_ctrl()`.
    async fn device_clock<H: Hal + ?Sized>(&self, h: &H, enable: bool) -> Result<()> {
        let value = read(self.mmio(), regs::REG_UFS_CFG1)?;
        let mask = regs::DEV_REF_CLK_EN;
        if (value & mask != 0) == enable {
            return Ok(());
        }
        let t = self.platform.timeouts;
        if !enable {
            let delay = if self.ref_gate_wait_us == 0 {
                t.gating_min
            } else {
                us(self.ref_gate_wait_us as u64).saturating_add(t.gating_margin)
            };
            wait::delay(h, delay).await;
        }
        update(
            self.mmio(),
            regs::REG_UFS_CFG1,
            mask,
            if enable { mask } else { 0 },
        )?;
        h.fence(Fence::Full);
        if enable {
            wait::delay(h, t.reference).await;
        }
        Ok(())
    }

    // Only touch counters after both provider rates are known. Mark
    // them uncertain before the first UIC operation can suspend.
    async fn repair_timers<H: Hal + ?Sized>(&mut self, h: &H) -> Result<()> {
        self.recover_resources(h).await?;
        self.platform.rate_state = RateState::Timers;
        let timers = self.platform.timers;
        self.system_timer(h, timers)?;
        self.unipro_timer(h, timers).await?;
        self.platform.rate_state = RateState::Stable;
        Ok(())
    }

    /// Change the UTP and QUniPro clocks with the link in Hibern8.
    /// Stop submissions before this call. Timers precede an upshift and
    /// follow a downshift. A provider failure rolls the timers back
    /// before waking the link. If [Qcom::rate_pending] after an error
    /// or cancellation, retry this method with the intended rates or
    /// [Qcom::rates] to keep the old operating point. The link remains
    /// in Hibern8 through repair. A cancelled UIC command requires reset.
    ///
    /// linux: `ufs_qcom_clk_scale_notify()`, `ufs_qcom_clk_scale_up_pre_change()`,
    /// `ufs_qcom_clk_scale_down_post_change()`.
    pub async fn scale_clocks<H: Hal + ?Sized>(&mut self, h: &H, rates: Rates) -> Result<()> {
        let parked = self.link() == LinkState::Hibern8 && self.platform.rate_pending();
        if !parked {
            self.recover_resources(h).await?;
            if self.link() != LinkState::Active {
                return Err(Invalid::LinkState.into());
            }
        }
        let old = self.platform.rates;
        if rates == old {
            if parked {
                self.repair_timers(h).await?;
                self.hibern8_exit(h).await?;
            }
            return Ok(());
        }
        let next = Timers::for_rates(self.platform.revision, rates)?;
        let up = rates.core >= old.core && rates.unipro >= old.unipro;
        if !up && (rates.core > old.core || rates.unipro > old.unipro) {
            return Err(Invalid::Clock(rates.unipro).into());
        }
        if parked {
            self.repair_timers(h).await?;
        } else {
            self.idle_lists()?;
            self.hibern8_enter(h).await?;
        }
        self.platform.rate_state = RateState::Timers;
        let r = async {
            if up {
                self.system_timer(h, next)?;
                self.unipro_timer(h, next).await?;
            } else {
                self.dme_modify(h, regs::DME_VS_CORE_CLK_CTRL, regs::CORE_CLK_DIV_EN, 0)
                    .await?;
            }
            self.platform.rate_state = RateState::Provider;
            self.platform.resources.apply(Action::Rates(rates)).await?;
            self.platform.rate_state = RateState::Timers;
            self.platform.rates = rates;
            self.platform.timers = next;
            if !up {
                self.system_timer(h, next)?;
                self.unipro_timer(h, next).await?;
            }
            Ok(())
        }
        .await;
        if r.is_err() {
            if !self.platform.rate_pending()
                && matches!(r, Err(Error::Gone | Error::Timeout { .. }))
            {
                // An unacknowledged UIC request must not be replayed.
                return r;
            }
            self.repair_timers(h).await?;
        } else {
            self.platform.rate_state = RateState::Stable;
        }
        self.hibern8_exit(h).await?;
        r
    }

    /// Stop a drained host and release the PHY and lane clocks. The
    /// caller excludes submissions and retains the host power domain
    /// until this completes. A later bring-up reacquires the resources.
    pub async fn power_off<H: Hal + ?Sized>(&mut self, h: &H) -> Result<()> {
        self.recover_resources(h).await?;
        self.idle_lists()?;
        if self.link() == LinkState::Active {
            self.hibern8_enter(h).await?;
        }
        self.stop(h).await?;
        // No rate change can still be resumed. Startup always
        // reprograms the counters from the last committed pair.
        self.platform.rate_state = RateState::Stable;
        if let Some((engine, _)) = &mut self.platform.ice {
            self.platform.resources.apply(Action::Ice(None)).await?;
            engine.stop(h).map_err(ice_error)?;
        }
        self.device_clock(h, false).await?;
        self.platform
            .resources
            .apply(Action::Reset(Reset::Device, true))
            .await?;
        self.platform.gates(h, 0).await?;
        self.platform
            .resources
            .apply(Action::Bandwidth(None))
            .await?;
        self.platform.vote_parked = true;
        self.enter(h, crate::State::Reset);
        Ok(())
    }
}

impl<P: Mmio, R: Resources<Action>, H: Hal + ?Sized> crate::pm::Embedded<H> for Qcom<P, R> {
    // linux: ufs_qcom_set_bus_vote() at PRE_CHANGE before clock enable.
    async fn access<M: Mmio>(c: &mut Controller<M, Self>) -> Result<()> {
        if c.platform.vote_parked {
            let mode = *c.pwr_info();
            c.platform
                .resources
                .apply(Action::Bandwidth(Some(mode)))
                .await?;
            c.platform.vote_parked = false;
        }
        Ok(())
    }
    // linux: ufs_qcom_suspend(), ufs_qcom_resume(), ufs_qcom_setup_clocks().
    // A Hibern8 analogue collapse retains the digital configuration.
    // Never reset the host, recalibrate, or toggle SERDES_START here.
    async fn park<M: Mmio>(c: &mut Controller<M, Self>, h: &H, parked: bool) -> Result<()> {
        if c.link() != LinkState::Hibern8 {
            return Err(Invalid::LinkState.into());
        }
        let policy = c.platform.runtime_phy;
        let base = c.platform.base();
        if parked {
            // A previous attempt may already have withdrawn part of
            // the PHY prefix. Do not re-enable it to park the lanes.
            if c.platform.live > base {
                c.platform.gates(h, base).await?;
            }
            c.device_clock(h, false).await?;
            if policy != RuntimePhy::Retain {
                c.platform
                    .collapse(h, policy == RuntimePhy::CollapseKeepPad)
                    .await?;
            }
            if !c.platform.vote_parked {
                c.platform.resources.apply(Action::Bandwidth(None)).await?;
                c.platform.vote_parked = true;
            }
            Ok(())
        } else {
            let mode = *c.pwr_info();
            <Self as crate::pm::Embedded<H>>::access(c).await?;
            if policy != RuntimePhy::Retain && c.platform.live <= base {
                c.platform.gates(h, base).await?;
                c.platform.phy.ready(h, &c.platform.timeouts).await?;
            }
            if mode.any_fast() {
                if read(c.mmio(), regs::REG_UFS_CFG1)? & regs::DEV_REF_CLK_EN != 0 {
                    // A cancelled settle delay may have left the clock on.
                    wait::delay(h, c.platform.timeouts.reference).await;
                } else {
                    c.device_clock(h, true).await?;
                }
            }
            let lanes = usize::from(c.platform.limits.lanes);
            c.platform.gates(h, base + 2 * lanes).await
        }
    }

    async fn shutdown<M: Mmio>(c: &mut Controller<M, Self>, h: &H) -> Result<()> {
        c.power_off(h).await
    }
}
