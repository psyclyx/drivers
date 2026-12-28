//! QUniPro and QMP extensions of [`UfsModel`]. The host is at offset
//! zero, through the SM8850 queue registers. Supply a second view at
//! [`PHY`] for the M-PHY, whose layout follows [`ModelConfig::phy`].
//!
//! Lock is conditional on the reset sequence, two PLL banks, RX/TX
//! calibration and live supplies. HCE and link startup also require
//! symbol clocks and valid UniPro timers. The model does not simulate
//! the analogue waveform.

use core::time::Duration;

use crate::{UfsModel, off};
use hw::{Instant, Reg, time::us};
use qcom_ice_model as ice;
use sim::{Ctx, Device, Presence, Sim, Width, regfile::DwordRegs};
use ufs::qcom::{
    Action, Gate, Rates, Reset,
    phy::{Generation, canoe::regs as c, regs as p},
    regs as r,
};
use ufs::wire::{
    desc::attr_idn,
    uic::{attr, mib, opcode},
};

/// Offset of the independent QMP mapping in the simulated aperture.
pub const PHY: usize = 0x2_4000;
/// Optional non-secure ICE window.
pub const ICE: usize = PHY + 0x2000;
/// `mcq_sqd` on SM8850: 0x100 bytes per queue, in four blocks.
const SQD: usize = 0x2_1000;

/// Where the standard model keeps an SM8850 queue register.
const fn queue_register(off: usize) -> usize {
    let rel = off - SQD;
    let block = [0, 0x14, 0x1c, 0x24][rel % 0x100 / 0x40];
    crate::OPR_BASE + crate::OPR_STRIDE * (rel / 0x100) + block + rel % 0x40
}

/// Descriptor metadata observed by the host. The RAM disk is plaintext.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct IceRequest {
    /// Logical keyslot selected by the transfer.
    pub slot: u8,
    /// Full 64-bit data unit number.
    pub dun: u64,
}

pub(super) struct IceDma {
    restored: bool,
    last_slot: u8,
    requests: Vec<IceRequest>,
}

impl IceDma {
    pub(super) fn valid(&mut self, descriptor: &ufs::wire::utrd::Utrd, code: u8) -> bool {
        let h = descriptor.header;
        if !h.enable_crypto {
            return h.cci == 0 && h.dunl == 0 && h.dunu == 0;
        }
        if !self.restored
            || h.cci > self.last_slot
            || code != ufs::wire::upiu::trans::COMMAND
            || descriptor.prd_table_length == 0
        {
            return false;
        }
        self.requests.push(IceRequest {
            slot: h.cci,
            dun: (u64::from(h.dunu) << 32) | u64::from(h.dunl),
        });
        true
    }
}

/// Static properties of the two device blocks.
#[derive(Clone, Debug, PartialEq, Eq)]
pub struct ModelConfig {
    /// Common UFSHCI and device configuration.
    pub host: crate::ModelConfig,
    /// Hardware version, with major in the top nibble.
    pub revision: u32,
    /// Attached PHY.
    pub phy: Generation,
    /// UFS major version recorded by the boot loader.
    pub device: u8,
    /// Frequencies driven by the simulated clock provider.
    pub rates: Rates,
    /// Time from SERDES_START or restored analogue clocks to PCS ready.
    pub lock: Duration,
    /// Additional TX synchronisation delay after HCE is observed.
    pub tx_delay: Duration,
    /// bRefClkGatingWait in microseconds.
    pub gating_wait: u8,
    /// Independent ICE if the host advertises CAP.CS.
    pub ice: Option<ice::ModelConfig>,
}

impl Default for ModelConfig {
    fn default() -> Self {
        Self {
            host: crate::ModelConfig::default(),
            revision: 0x3001_0002,
            phy: Generation::V3,
            device: 0,
            rates: Rates {
                core: 180_000_000,
                unipro: 150_000_000,
            },
            lock: us(40),
            tx_delay: us(180),
            gating_wait: 37,
            ice: None,
        }
    }
}

impl ModelConfig {
    /// SM8850 with a UFS 4 device.
    #[must_use]
    pub fn sm8850() -> Self {
        Self {
            host: crate::ModelConfig {
                mcq_queues: 8,
                max_hs_gear: 5,
                spec_version: 0x0410,
                ..crate::ModelConfig::mcq()
            },
            revision: 6 << 28,
            phy: Generation::V4Canoe,
            device: 4,
            rates: Rates {
                core: 403_000_000,
                unipro: 403_000_000,
            },
            ..Self::default()
        }
    }
}

// Registers of the PHY's control flow.
struct Layout {
    power: usize,
    line_cfg: usize,
    start: usize,
    ready: usize,
}

/// Faults consumed by the PHY and provider, independent of UFS protocol
/// faults injected through [`QcomModel::host_mut`].
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum Fault {
    /// The SERDES never locks.
    Pcs,
    /// Ignore the next request for the selected analogue power state.
    Power(bool),
    /// Keep the TX FSM in DISABLED.
    TxFsm,
    /// Reject the next matching supply or clock request.
    Resource(Action),
    /// Fail the next automatic idle entry.
    AutoHibern8,
    /// CGE write does not stick.
    RejectCrypto,
}

/// Register file and external clock provider.
pub struct QcomModel {
    host: UfsModel,
    ice: Option<ice::IceModel>,
    crypto: bool,
    cfg: ModelConfig,
    presence: Presence,
    vendor: Vec<u32>,
    phy: Vec<u32>,
    gates: Vec<Gate>,
    bandwidth: bool,
    actions: Vec<(Instant, Action)>,
    faults: Vec<Fault>,
    rates: Rates,
    locked_at: Option<Instant>,
    tx_ready: Option<Instant>,
    idle_at: Option<Instant>,
    automatic: bool,
    calibrating: bool,
    calibrated: bool,
    device_reset: bool,
    host_reset: bool,
    starts: usize,
}

impl QcomModel {
    /// Create a powered host with the PHY held off.
    pub fn new(cfg: ModelConfig) -> Self {
        let mut host = UfsModel::new(cfg.host.clone());
        host.attrs[usize::from(attr_idn::REF_CLK_GATING_WAIT_TIME)] = u32::from(cfg.gating_wait);
        let rates = cfg.rates;
        let ice = cfg.ice.clone().map(ice::IceModel::new);
        host.ice = ice.as_ref().map(|m| IceDma {
            restored: false,
            last_slot: m.config().config_count,
            requests: Vec::new(),
        });
        let mut m = Self {
            host,
            cfg,
            presence: Presence::new(ICE + ice::SIZE),
            ice,
            crypto: false,
            vendor: vec![0; 0x2900 / 4],
            phy: vec![0; 0x800],
            gates: Vec::new(),
            bandwidth: false,
            actions: Vec::new(),
            faults: Vec::new(),
            rates,
            locked_at: None,
            tx_ready: None,
            idle_at: None,
            automatic: false,
            calibrating: false,
            calibrated: false,
            device_reset: false,
            host_reset: false,
            starts: 0,
        };
        m.reset();
        m
    }

    /// Factory for the provider passed to `Controller::new_qcom`.
    pub fn provider(sim: &Sim<Self>) -> impl FnMut(Action) -> ufs::Result<()> + use<> {
        let sim = sim.clone();
        move |op| sim.with_device(|m, cx| m.apply(cx.now(), op))
    }

    /// The configuration passed to the model.
    pub const fn config(&self) -> &ModelConfig {
        &self.cfg
    }
    /// Protocol, SCSI target and DMA engine.
    pub const fn host(&self) -> &UfsModel {
        &self.host
    }
    /// Inject a UIC or SCSI failure.
    pub fn host_mut(&mut self) -> &mut UfsModel {
        &mut self.host
    }
    /// Which power and clock effects the provider received, in order.
    pub fn actions(&self) -> &[(Instant, Action)] {
        &self.actions
    }
    /// Active supplies and clocks.
    pub fn gates(&self) -> &[Gate] {
        &self.gates
    }
    /// Number of times PHY startup was triggered.
    pub const fn starts(&self) -> usize {
        self.starts
    }
    /// Committed input frequencies.
    pub const fn rates(&self) -> Rates {
        self.rates
    }
    /// Whether the idle timer has put the link into Hibern8.
    pub const fn automatic(&self) -> bool {
        self.automatic
    }
    /// Inject a device fault.
    pub fn inject(&mut self, f: Fault) {
        self.faults.push(f);
    }
    /// Drop unconsumed faults.
    pub fn clear_faults(&mut self) {
        self.faults.clear();
        self.host.clear_faults();
    }
    /// Remove both register blocks.
    pub fn vanish(&mut self) {
        self.presence.vanish();
        self.host.vanish();
    }

    /// Access ICE to inject a stream error or self-test failure.
    pub fn ice_mut(&mut self) -> Option<&mut ice::IceModel> {
        self.ice.as_mut()
    }
    /// All encrypted UTRDs accepted by this host.
    pub fn encrypted(&self) -> &[IceRequest] {
        self.host
            .ice
            .as_ref()
            .map_or(&[], |d| d.requests.as_slice())
    }

    fn take(&mut self, f: Fault) -> bool {
        if let Some(i) = self.faults.iter().position(|x| *x == f) {
            self.faults.remove(i);
            true
        } else {
            false
        }
    }

    fn apply(&mut self, now: Instant, op: Action) -> ufs::Result<()> {
        self.actions.push((now, op));
        if self.take(Fault::Resource(op)) {
            return Err(ufs::Fault::Resource.into());
        }
        match op {
            Action::Reset(Reset::Device, on) => self.device_reset = on,
            Action::Reset(Reset::Host, on) => {
                self.host_reset = on;
                if on {
                    self.reset();
                }
            }
            Action::Gate(g, true) => {
                if self.gates.contains(&g)
                    || (matches!(g, Gate::Rx(_) | Gate::Tx(_)) && !self.locked(now))
                    || (g == Gate::Pll && !self.powered())
                {
                    return Err(ufs::Fault::Resource.into());
                }
                // A host pad may have its own vote all through Hibern8.
                // Base supplies precede it, symbol clocks follow it.
                if self.gates.last() == Some(&Gate::Pad) && !matches!(g, Gate::Tx(_) | Gate::Rx(_))
                {
                    self.gates.insert(self.gates.len() - 1, g);
                } else {
                    self.gates.push(g);
                }
                if g == self.reference() {
                    self.relock(now);
                }
            }
            Action::Gate(g, false) => {
                let Some(index) = self.gates.iter().position(|&on| on == g) else {
                    return Err(ufs::Fault::Resource.into());
                };
                let rest = &self.gates[index + 1..];
                if (!rest.is_empty() && rest != [Gate::Pad])
                    || (self.host.hibern8
                        && self.host.hce & 1 != 0
                        && !matches!(g, Gate::Tx(_) | Gate::Rx(_))
                        && self.powered())
                {
                    return Err(ufs::Fault::Resource.into());
                }
                self.gates.remove(index);
            }
            Action::Rates(rates) => {
                if !self.host.hibern8
                    || (rates.unipro > self.rates.unipro && !self.timers_valid(rates))
                {
                    return Err(ufs::Fault::Resource.into());
                }
                self.rates = rates;
            }
            Action::Ice(profile) => {
                let dma = self.host.ice.as_mut().ok_or(ufs::Fault::Resource)?;
                if let Some(p) = profile
                    && (!self.crypto
                        || self.host.hce & 1 == 0
                        || p.slots() != u16::from(dma.last_slot) + 1
                        || self.ice.as_ref().is_none_or(|m| !m.ready(now)))
                {
                    return Err(ufs::Fault::Resource.into());
                }
                dma.restored = profile.is_some();
            }
            Action::Bandwidth(mode) => self.bandwidth = mode.is_some(),
        }
        Ok(())
    }

    fn reset(&mut self) {
        self.vendor.fill(0);
        self.crypto = false;
        if let Some(ice) = &mut self.ice {
            ice.reset();
        }
        if let Some(dma) = &mut self.host.ice {
            dma.restored = false;
        }
        self.vendor[r::REG_UFS_HW_VERSION.offset / 4] = self.cfg.revision;
        self.vendor[r::REG_UFS_PARAM0.offset / 4] = self.cfg.host.max_hs_gear << 4;
        self.vendor[r::REG_UFS_DEBUG_SPARE_CFG.offset / 4] = u32::from(self.cfg.device) << 4;
        self.vendor[r::REG_UFS_MEM_ICE_NUM_AES_CORES.offset / 4] = 32;
        self.vendor[r::REG_UFS_CFG0.offset / 4] = r::CFG0_LEGACY;
        self.phy.fill(0);
        let line_cfg = self.layout().line_cfg;
        self.phy[line_cfg / 4] = 2;
        self.calibrating = false;
        self.calibrated = false;
        self.locked_at = None;
        self.tx_ready = None;
        self.automatic = false;
        self.idle_at = None;
    }

    fn locked(&self, now: Instant) -> bool {
        self.locked_at.is_some_and(|at| at <= now) && !self.faults.contains(&Fault::Pcs)
    }

    const fn layout(&self) -> Layout {
        match self.cfg.phy {
            Generation::V3 => Layout {
                power: p::UFS_PHY_POWER_DOWN_CONTROL.offset,
                line_cfg: p::UFS_PHY_LINECFG_DISABLE.offset,
                start: p::UFS_PHY_PHY_START.offset,
                ready: p::UFS_PHY_PCS_READY_STATUS.offset,
            },
            Generation::V4Canoe => Layout {
                power: c::UFS_PHY_POWER_DOWN_CONTROL.offset,
                line_cfg: c::UFS_PHY_LINECFG_DISABLE.offset,
                start: c::UFS_PHY_PHY_START.offset,
                ready: c::UFS_PHY_PCS_READY_STATUS.offset,
            },
        }
    }

    fn powered(&self) -> bool {
        self.phy[self.layout().power / 4] & 1 != 0
    }

    // The clock whose return lets the PLL lock again.
    const fn reference(&self) -> Gate {
        match self.cfg.phy {
            Generation::V3 => Gate::Reference,
            Generation::V4Canoe => Gate::ReferenceSource,
        }
    }

    fn calibrated_canoe(&self) -> bool {
        let reg = |r: Reg<u32>| self.phy[r.offset / 4];
        let gear = reg(c::UFS_PHY_TX_HSGEAR_CAPABILITY);
        self.powered()
            && reg(c::UFS_PHY_SW_RESET) == 0
            && reg(c::QSERDES_COM_SYSCLK_EN_SEL) == 0xd9
            && reg(c::QSERDES_COM_DEC_START_MODE0) == 0x41
            && reg(c::QSERDES_COM_DEC_START_MODE1) == 0x4c
            && reg(c::QSERDES_COM_LOCK_CMP1_MODE0) == 0x7f
            && reg(c::QSERDES_COM_LOCK_CMP1_MODE1) == 0x99
            && reg(c::QSERDES_TX_RES_CODE_LANE_OFFSET_RX) == 0x17
            && reg(c::QSERDES_RX_RX_MODE_RATE4_SB_B6) == 0xfb
            && reg(c::UFS_PHY_PLL_CNTL) == 0x33
            && matches!(gear, 4 | 5)
            && reg(c::UFS_PHY_RX_HSGEAR_CAPABILITY) == gear
            // The clock edge override belongs to power collapse only.
            && reg(c::QSERDES_RX_RX_INTERFACE_MODE) & c::CLOCK_EDGE == 0
            && matches!(
                (self.cfg.host.lanes, reg(c::UFS_PHY_MULTI_LANE_CTRL1)),
                (1, 0xa) | (2, 2)
            )
    }

    // The fastest gear the calibration allows.
    fn gear_limit(&self) -> u32 {
        match self.cfg.phy {
            Generation::V3 => 3,
            Generation::V4Canoe => self.phy[c::UFS_PHY_TX_HSGEAR_CAPABILITY.offset / 4],
        }
    }

    fn calibrated(&self) -> bool {
        if self.cfg.phy == Generation::V4Canoe {
            return self.calibrated_canoe();
        }
        let reg = |r: Reg<u32>| self.phy[r.offset / 4];
        let common = reg(p::UFS_PHY_POWER_DOWN_CONTROL) == 1
            && reg(p::QSERDES_COM_DEC_START_MODE0) == 0x82
            && reg(p::QSERDES_COM_DEC_START_MODE1) == 0x98
            && reg(p::QSERDES_COM_LOCK_CMP1_MODE0) == 0xff
            && reg(p::QSERDES_COM_LOCK_CMP1_MODE1) == 0x32
            && matches!(reg(p::QSERDES_COM_VCO_TUNE_MAP), 4 | 0x44)
            && reg(p::UFS_PHY_RX_MIN_HIBERN8_TIME) == 0xff;
        let calibrated = |lane| {
            reg(p::QSERDES_TX_LANE_MODE_1.at(lane, 0x400)) == 6
                && reg(p::QSERDES_RX_RX_TERM_BW.at(lane, 0x400)) == 0x5b
                && reg(p::QSERDES_RX_UCDR_FO_GAIN.at(lane, 0x400)) == 0xc
                && reg(p::QSERDES_TX_RES_CODE_LANE_OFFSET_RX.at(lane, 0x400)) == 7
        };
        common
            && calibrated(0)
            && (reg(p::UFS_PHY_MULTI_LANE_CTRL1) == 0
                || (reg(p::UFS_PHY_MULTI_LANE_CTRL1) == 2 && calibrated(1)))
    }

    fn host_reg(&self, r: Reg<u32>) -> u32 {
        self.vendor[r.offset / 4]
    }

    fn timers_valid(&self, rates: Rates) -> bool {
        let core = self.host.unipro(r::DME_VS_CORE_CLK_CTRL).unwrap_or(0);
        let v4 = self.cfg.revision >> 28 >= 4;
        let count = if v4 {
            (core >> 16) & 0xfff
        } else {
            core & 0xff
        };
        self.host_reg(r::REG_UFS_SYS1CLK_1US) == (rates.core / 1_000_000).max(1)
            && core & (1 << 8) == 0
            && count == rates.unipro.div_ceil(1_000_000)
            && (!v4
                || self.host.unipro(r::PA_VS_CORE_CLK_40NS_CYCLES).unwrap_or(0) & 0x3f
                    == match rates.unipro {
                        37_500_000 => 2,
                        201_500_000 => 8,
                        hz => hz / 25_000_000,
                    })
    }

    // Analogue collapse preserves QSERDES settings and the digital
    // start latch. The last restored dependency starts the lock timer.
    fn relock(&mut self, now: Instant) {
        if self.locked_at.is_none()
            && self.host.hibern8
            && self.calibrated
            && self.phy[self.layout().start / 4] & 1 != 0
            && self.powered()
            && self.gates.contains(&self.reference())
            && self.gates.contains(&Gate::Pll)
        {
            self.locked_at = Some(now + self.cfg.lock);
        }
    }

    fn phy_write(&mut self, now: Instant, offset: usize, v: u32) {
        let layout = self.layout();
        if offset == layout.power && self.take(Fault::Power(v & 1 != 0)) {
            return;
        }
        self.phy[offset / 4] = v;
        if offset == layout.power {
            if v & 1 == 0 {
                self.locked_at = None;
            } else {
                self.relock(now);
            }
        }
        if offset == layout.start && v & 1 != 0 {
            self.starts += 1;
            if !self.calibrating && self.calibrated && self.gates.contains(&self.reference()) {
                self.locked_at = Some(now + self.cfg.lock);
            }
        }
    }

    fn vendor_write(&mut self, offset: usize, v: u32) {
        if offset == r::REG_UFS_CFG1.offset {
            let reset = v & 2 != 0;
            if reset && !self.calibrating {
                self.locked_at = None;
                self.phy.fill(0);
                let line_cfg = self.layout().line_cfg;
                self.phy[line_cfg / 4] = 2;
            }
            if !reset && self.calibrating {
                self.calibrated = self.calibrated();
            }
            self.calibrating = reset;
        }
        if offset != r::REG_UFS_HW_VERSION.offset {
            self.vendor[offset / 4] = v;
        }
    }

    fn init_unipro(&mut self, now: Instant) {
        let t = &mut self.host.local_attrs;
        for id in [
            r::PA_VS_CLK_CFG_REG,
            r::DL_VS_CLK_CFG,
            r::PA_VS_CONFIG_REG1,
            r::PA_VS_CONFIG_REG2,
            r::PA_VS_CORE_CLK_40NS_CYCLES,
        ] {
            t.insert(mib(id), 0);
        }
        t.insert(mib(r::DME_VS_CORE_CLK_CTRL), 0x8000_0100);
        t.insert(mib(attr::PA_LOCAL_TX_LCC_ENABLE), 1);
        if self.locked(now)
            && self.gates.contains(&Gate::Tx(0))
            && self.gates.contains(&Gate::Rx(0))
        {
            self.tx_ready = Some(now + self.cfg.tx_delay);
        }
    }

    fn dispatch(&mut self, now: Instant, op: u8) {
        let tx_ready =
            self.tx_ready.is_some_and(|at| at <= now) && !self.faults.contains(&Fault::TxFsm);
        self.host
            .local_attrs
            .insert(mib(r::MPHY_TX_FSM_STATE), u32::from(tx_ready));
        if op == opcode::DME_HIBER_EXIT {
            let lanes = self.host.unipro(attr::PA_ACTIVETXDATALANES).unwrap_or(1);
            let mode = self.host.unipro(attr::PA_PWRMODE).unwrap_or(0);
            let high = mode & 0x22 == 0 && mode & 0x11 == 0x11;
            let available =
                |i| self.gates.contains(&Gate::Tx(i)) && self.gates.contains(&Gate::Rx(i));
            if !self.bandwidth
                || !self.timers_valid(self.rates)
                || !self.locked(now)
                || !available(0)
                || (lanes > 1 && !available(1))
                || (high && self.host_reg(r::REG_UFS_CFG1) & r::DEV_REF_CLK_EN == 0)
            {
                self.host.inject(crate::Fault::HibernExitFail);
            }
        }
        if op == opcode::DME_LINK_STARTUP
            && (!tx_ready
                || self.host_reset
                || self.device_reset
                || !self.timers_valid(self.rates)
                || self.phy[self.layout().line_cfg / 4] & 2 != 0
                || self.host_reg(r::REG_UFS_CFG1) & 1 == 0
                || (self.cfg.revision >> 28 >= 5
                    && (self.host_reg(r::REG_UFS_CFG0) & r::CFG0_LEGACY != 0
                        || self.host_reg(r::REG_UFS_CFG1) & r::UTP_SCSI_CHECK_DIS == 0))
                || self.host_reg(r::REG_UFS_CFG2) & 0xff != 0xff
                || (self.cfg.host.version > 0x110
                    && self.host.unipro(attr::PA_LOCAL_TX_LCC_ENABLE) != Some(0)))
        {
            self.host.inject(crate::Fault::LinkStartupFail(1));
        }
        if op == opcode::DME_SET
            && self.host.uicarg[0] == mib(attr::PA_PWRMODE)
            && self.host.uicarg[2] & 0x11 == 0x11
            && self.host.uicarg[2] & 0x22 == 0
            && (self.host_reg(r::REG_UFS_CFG1) & (1 << 26) == 0
                || self.host.unipro(attr::PA_TXGEAR).unwrap_or(0) > self.gear_limit()
                || self.host.unipro(attr::PA_RXGEAR).unwrap_or(0) > self.gear_limit()
                || (self.host.unipro(attr::PA_TXGEAR).unwrap_or(0) >= 4)
                    != (self.host.unipro(attr::PA_TXHSADAPTTYPE) == Some(attr::PA_INITIAL_ADAPT)))
        {
            self.host.inject(crate::Fault::PwrModeFail);
        }
    }
}

const ESILBA: usize = ufs::regs::REG_UFS_ESILBA.offset;
const ESIUBA: usize = ufs::regs::REG_UFS_ESIUBA.offset;
const CQIS: usize = r::UFS_MEM_CQIS_VS.offset;

impl DwordRegs for QcomModel {
    fn read_dword(&mut self, cx: &mut Ctx, off: usize) -> u32 {
        if off == PHY + self.layout().ready {
            return u32::from(self.locked(cx.now()));
        }
        match off {
            ICE.. => self
                .ice
                .as_mut()
                .map_or(u32::MAX, |m| m.mmio_read(cx, off - ICE, Width::W32) as u32),
            off::CAP if self.ice.is_some() => self.host.cap() | (1 << 28),
            off::HCE if self.crypto && self.host.hce & 1 != 0 => self.host.hce | 2,
            0x100..=0x2fc if self.ice.is_some() => self.ice.as_ref().unwrap().host_word(off),
            0x300..=0x4fc if self.ice.is_some() && !self.cfg.host.mcq => {
                self.ice.as_ref().unwrap().host_word(off)
            }
            PHY.. => self.phy[(off - PHY) / 4],
            ESILBA | ESIUBA | 0xc0..=0xfc | 0x2600..0x2900 => self.vendor[off / 4],
            CQIS => self
                .host
                .queues
                .iter()
                .enumerate()
                .fold(0, |bits, (i, q)| bits | (q.cqis & 1) << i),
            SQD.. => self.host.read_dword(cx, queue_register(off)),
            _ => self.host.read_dword(cx, off),
        }
    }

    fn write_dword(&mut self, cx: &mut Ctx, off: usize, v: u32) {
        let now = cx.now();
        match off {
            ICE.. => {
                if let Some(m) = &mut self.ice {
                    m.mmio_write(cx, off - ICE, Width::W32, u64::from(v));
                }
            }
            PHY.. => self.phy_write(now, off - PHY, v),
            ESILBA | ESIUBA | 0xc0..=0xfc | 0x2600..0x2900 => self.vendor_write(off, v),
            SQD.. => self.host.write_dword(cx, queue_register(off), v),
            _ => {
                if matches!(
                    off,
                    off::HCE | off::AHIT | off::UICCMD | off::UTRLDBR | off::UTMRLDBR
                ) {
                    self.automatic = false;
                    self.idle_at = None;
                }
                if off == off::UICCMD {
                    self.dispatch(now, v as u8);
                }
                if off == off::HCE {
                    self.crypto = v & 3 == 3
                        && self.ice.as_ref().is_some_and(|m| m.ready(now))
                        && !self.faults.contains(&Fault::RejectCrypto);
                }
                self.host.write_dword(cx, off, v);
                if off == off::HCE && v & 1 != 0 {
                    self.init_unipro(now);
                }
            }
        }
    }
}

impl Device for QcomModel {
    fn mmio_read(&mut self, cx: &mut Ctx, off: usize, w: Width) -> u64 {
        self.presence
            .guard(off, w)
            .unwrap_or_else(|| self.read_dwords(cx, off, w))
    }
    fn mmio_write(&mut self, cx: &mut Ctx, off: usize, w: Width, v: u64) {
        if self.presence.accepts(off, w) {
            self.write_dwords(cx, off, w, v);
        }
    }
    fn tick(&mut self, cx: &mut Ctx) -> Option<Instant> {
        let next = self.host.tick(cx);
        if !self.presence.is_present() {
            return None;
        }
        if self.host.ahit != 0
            && self.host.link_up
            && !self.host.hibern8
            && !self.automatic
            && self.host.work.is_empty()
            && self.host.utrldbr == 0
            && self.host.utmrldbr == 0
        {
            let count = self.host.ahit & 0x3ff;
            let scale = (self.host.ahit >> 10) & 7;
            let interval = us(u64::from(count) * 10u64.pow(scale));
            let at = *self.idle_at.get_or_insert(cx.now() + interval);
            if cx.now() >= at {
                if self.take(Fault::AutoHibern8) {
                    self.host.raise(ufs::regs::UIC_HIBERNATE_ENTER);
                }
                self.automatic = true;
            } else {
                return Some(next.map_or(at, |x| x.min(at)));
            }
        }
        next
    }
    fn irq_asserted(&self) -> bool {
        self.host.irq_asserted()
            || (self.presence.is_present() && self.ice.as_ref().is_some_and(Device::irq_asserted))
    }
}
