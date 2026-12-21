//! Exynos UFS host with vendor regions and an HSI2 system controller.
//!
//! The model checks banked PCS access, PMA calibration per lane, direct
//! UniPro timers, clock stops, transfer and task nexus bits, and PRDT
//! geometry. Protected transfers expose the IVs and slots consumed by
//! the engine. The RAM disk stores plaintext. No cipher or secure-world
//! service runs here.

mod kdn;
use crate::{UfsModel, off};
use core::time::Duration;
use hw::{BusAddr, Instant, Reg, time::us};
pub use kdn::Kdn;
use sim::{Bus, Ctx, Device, Presence, Sim, Width, regfile::DwordRegs};
use std::collections::BTreeMap;
use ufs::exynos::{Action, Reference, fmp::Context, regs as r};
use ufs::wire::{
    uic::{attr, mib, opcode},
    upiu::{Header, tm_function, trans},
    utrd::{Utrd, ocs, read_prdt_entry},
};

/// Simulated origin of vendor HCI.
pub const HCI: usize = crate::BAR_SIZE;
/// Simulated origin of UniPro.
pub const UNIPRO: usize = HCI + 0x1000;
/// Simulated origin of the M-PHY analogue block.
pub const PMA: usize = UNIPRO + 0x8000;
/// Simulated system-controller aperture.
pub const HSI2: usize = PMA + 0x2000;
const END: usize = HSI2 + 0x1000;
/// Synthetic IOCC word. Bits 5 and 4 both set enable coherent DMA.
pub const IOCC: Reg<u32> = Reg::new(0x240);
const COHERENT: u32 = 3 << 4;

/// Physical host capabilities, independent of the driver's configuration.
#[derive(Debug, Clone, PartialEq, Eq)]
pub struct ModelConfig {
    /// UFSHCI, device and disk. Its lane count is the connected count.
    pub host: crate::ModelConfig,
    /// Available host lanes before link startup.
    pub available: u8,
    /// MCLK frequency, Hz.
    pub mclk: u32,
    /// PHY reference.
    pub reference: Reference,
    /// Standard length units, request clears and OCS.
    pub fixed_prdt: bool,
    /// Whether the system needs a coherent interconnect.
    pub coherent: bool,
    /// Initial synthetic IOCC word, or None for an external provider.
    pub iocc: Option<u32>,
    /// 128-byte PRDT entries with inline keyslot descriptors.
    pub kdn: bool,
    /// SW reset latency.
    pub reset: Duration,
    /// Time between calibration release and CAL_DONE.
    pub calibration: Duration,
}

impl Default for ModelConfig {
    fn default() -> Self {
        Self {
            host: crate::ModelConfig::default(),
            available: 2,
            mclk: 224_000_000,
            reference: Reference::Mhz38_4,
            fixed_prdt: true,
            coherent: true,
            iocc: None,
            kdn: false,
            reset: us(15),
            calibration: us(85),
        }
    }
}

/// Host and PHY failure injection. UIC and device faults are injected
/// independently on [`ExynosModel::host_mut`].
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum Fault {
    /// Invert one coherence bit on the next IOCC write.
    Iocc,
    /// SW reset never clears.
    Reset,
    /// Lane never reports CAL_DONE.
    Calibration(u8),
    /// Report inconsistent available lane counts.
    AvailableLanes,
    /// Report inconsistent active lane counts after a power change.
    ActiveLanes,
    /// Fail the next matching provider operation.
    Resource(Action),
}

type Transfer = (u64, usize, Vec<(u64, u32)>);

// A separate decoder for the two request-list revisions. UfsModel's
// SCSI and device-management engines still execute the decoded request.
pub(super) struct Dma {
    bytes: bool,
    kdn: bool,
    restored: bool,
    slots: u16,
    transfer: u32,
    task: u32,
    crypto: Vec<Context>,
}

impl Dma {
    pub(super) fn task_valid(&self, slot: u8, function: u8) -> bool {
        let single = matches!(function, tm_function::ABORT_TASK | tm_function::QUERY_TASK);
        (self.task & (1 << slot) != 0) == single
    }
    pub(super) fn parse(
        &mut self,
        bus: &mut Bus,
        u: &Utrd,
        h: &Header,
        slot: Option<u8>,
    ) -> Result<Transfer, u8> {
        let index = slot.ok_or(ocs::INVALID_CMD_TABLE_ATTR)?;
        if (self.transfer & (1 << index) != 0) != (h.transaction_code == trans::COMMAND)
            || h.task_tag != index
        {
            return Err(ocs::INVALID_CMD_TABLE_ATTR);
        }
        if u.header.enable_crypto || u.header.cci != 0 || u.header.dunl != 0 || u.header.dunu != 0 {
            return Err(ocs::INVALID_CRYPTO_CONFIG);
        }
        let scale = if self.bytes { 1u64 } else { 4 };
        let response = u64::from(u.response_upiu_offset) * scale;
        let length = u64::from(u.response_upiu_length) * scale;
        let offset = u64::from(u.prd_table_offset) * scale;
        let stride = if self.kdn { 128u64 } else { 16 };
        let mut count = u64::from(u.prd_table_length);
        if self.bytes {
            if !count.is_multiple_of(stride) {
                return Err(ocs::INVALID_PRDT_ATTR);
            }
            count /= stride;
        }
        if response != 512 || length != 512 || offset != 1024 {
            return Err(ocs::INVALID_CMD_TABLE_ATTR);
        }
        let mut segments = Vec::new();
        let mut next = None;
        for i in 0..count {
            let mut e = [0; 128];
            bus.read(
                BusAddr(u.ucd_base + offset + i * stride),
                &mut e[..stride as usize],
            );
            let (addr, len) = read_prdt_entry(&e[..], 0);
            if len > 4096 || !len.is_multiple_of(4) || !addr.is_aligned(4) {
                return Err(ocs::INVALID_PRDT_ATTR);
            }
            let des3 = u32::from_le_bytes(e[12..16].try_into().unwrap());
            if des3 >> 31 != 0 {
                let slot = ((des3 >> 18) & 0x1fff) as u16;
                let dun = u64::from_be_bytes(e[24..32].try_into().unwrap());
                if !self.kdn
                    || !self.restored
                    || slot >= 15
                    || self.slots & (1 << slot) == 0
                    || len != 4096
                    || e[16..24] != [0; 8]
                    || e[32..] != [0; 96]
                    || (i != 0 && next != Some((slot, dun)))
                {
                    return Err(ocs::INVALID_CRYPTO_CONFIG);
                }
                next = dun.checked_add(1).map(|n| (slot, n));
                self.crypto.push(Context {
                    slot: slot as u8,
                    dun,
                });
            } else if des3 >> 18 != 0 || next.is_some() || e[16..] != [0; 112] {
                return Err(ocs::INVALID_CRYPTO_CONFIG);
            }
            segments.push((addr.0, len));
        }
        Ok((u.ucd_base + response, length as usize, segments))
    }
}

/// Stateful host and external provider.
pub struct ExynosModel {
    host: UfsModel,
    cfg: ModelConfig,
    presence: Presence,
    hci: Vec<u32>,
    unipro: Vec<u32>,
    pma: Vec<u32>,
    pcs: BTreeMap<(u8, usize), u32>,
    reset_at: Option<Instant>,
    device_reset: Option<Instant>,
    released: bool,
    next_cal: [Option<Instant>; 2],
    count: usize,
    phy: bool,
    coherent: Option<bool>,
    iocc: Option<u32>,
    configured: bool,
    kdn_status: u32,
    kdn_override: Option<u32>,
    actions: Vec<Action>,
    faults: Vec<Fault>,
}

impl ExynosModel {
    /// Create the device with PHY isolation active.
    pub fn new(cfg: ModelConfig) -> Self {
        let mut host = UfsModel::new(cfg.host.clone());
        host.exynos = Some(Dma {
            bytes: !cfg.fixed_prdt,
            kdn: cfg.kdn,
            restored: false,
            slots: 0x7fff,
            transfer: 0,
            task: 0,
            crypto: Vec::new(),
        });
        Self {
            host,
            iocc: cfg.iocc,
            cfg,
            presence: Presence::new(END),
            hci: vec![0; 0x400],
            unipro: vec![0; 0x2000],
            pma: vec![0; 0x800],
            pcs: BTreeMap::new(),
            reset_at: None,
            device_reset: None,
            released: false,
            next_cal: [None, None],
            count: 0,
            phy: false,
            coherent: None,
            configured: false,
            kdn_status: 0,
            kdn_override: None,
            actions: Vec::new(),
            faults: Vec::new(),
        }
    }

    /// Provider for `Controller::new_exynos`.
    pub fn provider(s: &Sim<Self>) -> impl FnMut(Action) -> ufs::Result<()> + use<> {
        let s = s.clone();
        move |action| s.with_device(|m, _| m.apply(action))
    }
    /// Override the monitor to exercise mode mismatch and removal.
    pub fn set_kdn_status(&mut self, status: Option<u32>) {
        self.kdn_override = status;
    }
    /// Physical configuration.
    pub const fn config(&self) -> &ModelConfig {
        &self.cfg
    }
    /// Protocol and SCSI target.
    pub const fn host(&self) -> &UfsModel {
        &self.host
    }
    /// Injection point for generic UFS faults.
    pub fn host_mut(&mut self) -> &mut UfsModel {
        &mut self.host
    }
    /// Provider operations in order.
    pub fn actions(&self) -> &[Action] {
        &self.actions
    }
    /// One entry per protected data unit observed in the PRDT.
    pub fn crypto(&self) -> &[Context] {
        self.host
            .exynos
            .as_ref()
            .map_or(&[], |e| e.crypto.as_slice())
    }
    /// Inspect a PCS register at a physical selector (0, 1, 4 or 5).
    pub fn pcs(&self, selector: u8, reg: Reg<u32>) -> Option<u32> {
        self.pcs.get(&(selector, reg.offset)).copied()
    }
    /// Number of calibration releases.
    pub const fn calibrations(&self) -> usize {
        self.count
    }
    /// Supply and isolation state.
    pub const fn phy_powered(&self) -> bool {
        self.phy
    }
    /// Queue a failure.
    pub fn inject(&mut self, f: Fault) {
        self.faults.push(f);
    }
    /// Drop unconsumed faults.
    pub fn clear_faults(&mut self) {
        self.host.clear_faults();
        self.faults.clear();
    }
    /// Remove all register blocks.
    pub fn vanish(&mut self) {
        self.presence.vanish();
        self.host.vanish();
    }
    fn dma(&mut self) -> &mut Dma {
        self.host.exynos.as_mut().expect("Exynos DMA engine")
    }
    fn apply(&mut self, action: Action) -> ufs::Result<()> {
        self.actions.push(action);
        if let Some(i) = self
            .faults
            .iter()
            .position(|x| *x == Fault::Resource(action))
        {
            self.faults.remove(i);
            return Err(ufs::Fault::Resource.into());
        }
        match action {
            Action::PhyPower(true) => {
                self.phy = true;
                self.coherent = self.iocc.map(|v| v & COHERENT == COHERENT);
            }
            Action::PhyPower(false) => {
                self.phy = false;
                self.configured = false;
                self.coherent = None;
                self.dma().restored = false;
            }
            Action::Coherent(value) if self.phy && self.iocc.is_none() => {
                self.coherent = Some(value);
            }
            Action::ConfigureKdn if self.phy && self.cfg.kdn => self.configured = true,
            Action::RestoreSlots if self.configured => self.dma().restored = true,
            _ => return Err(ufs::Fault::Resource.into()),
        }
        Ok(())
    }

    fn hc(&self, reg: Reg<u32>) -> u32 {
        self.hci[reg.offset / 4]
    }
    fn uni(&self, reg: Reg<u32>) -> u32 {
        self.unipro[reg.offset / 4]
    }
    fn clocks(&self) -> bool {
        self.phy
            && self.hc(r::HCI_FORCE_HCS) & 0x420 == 0
            && self.hc(r::HCI_CLKSTOP_CTRL) & 0x17 == 0
    }

    fn hci_write(&mut self, now: Instant, offset: usize, value: u32) {
        match offset {
            o if o == r::HCI_SW_RST.offset && value & 3 == 3 => {
                self.reset_at = Some(now + self.cfg.reset);
                self.hci.fill(0);
                self.hci[r::HCI_IOP_ACG_DISABLE.offset / 4] = 1;
                self.hci[r::HCI_FORCE_HCS.offset / 4] = 0x10;
                self.hci[r::HCI_CLKSTOP_CTRL.offset / 4] = 0x17;
                self.unipro.fill(0);
                self.unipro[r::UNIP_PA_PEERRXHSADAPTINITIAL.offset / 4] = 0x80;
                self.unipro[r::UNIP_PA_PEERRXHSADAPTREFRESH.offset / 4] = 4;
                self.pma.fill(0);
                self.pcs.clear();
                self.next_cal = [None, None];
                self.released = false;
                self.device_reset = None;
                let d = self.dma();
                d.task = 0;
                d.transfer = 0;
                d.restored = false;
            }
            o if o == r::HCI_GPIO_OUT.offset => {
                if value & 1 == 0 {
                    self.device_reset = Some(now);
                    self.released = false;
                } else {
                    self.released = self.device_reset.is_some_and(|t| now.since(t) >= us(5));
                }
            }
            o if o == r::HCI_UTRL_NEXUS_TYPE.offset => self.dma().transfer = value,
            o if o == r::HCI_UTMRL_NEXUS_TYPE.offset => self.dma().task = value,
            _ => {}
        }
        self.hci[offset / 4] = value;
    }

    fn uni_read(&self, offset: usize) -> u32 {
        if offset == r::UNIP_PA_AVAILRXDATALENS.offset {
            return if self.faults.contains(&Fault::AvailableLanes) {
                0
            } else {
                u32::from(self.cfg.available)
            };
        }
        if offset == r::UNIP_PA_AVAILTXDATALENS.offset {
            return u32::from(self.cfg.available);
        }
        if offset == r::UNIP_PA_ACTIVERXDATALENS.offset && self.faults.contains(&Fault::ActiveLanes)
        {
            return 0;
        }
        for (reg, id) in [
            (
                r::UNIP_PA_CONNECTEDTXDATALANES,
                attr::PA_CONNECTEDTXDATALANES,
            ),
            (
                r::UNIP_PA_CONNECTEDRXDATALANES,
                attr::PA_CONNECTEDRXDATALANES,
            ),
            (r::UNIP_PA_ACTIVETXDATALENS, attr::PA_ACTIVETXDATALANES),
            (r::UNIP_PA_ACTIVERXDATALENS, attr::PA_ACTIVERXDATALANES),
            (r::UNIP_PA_MAXRXHSGEAR, attr::PA_MAXRXHSGEAR),
            (r::UNIP_PA_HIBERN8TIME, attr::PA_HIBERN8TIME),
        ] {
            if offset == reg.offset {
                return self.host.unipro(id).unwrap_or(0);
            }
        }
        self.unipro[offset / 4]
    }

    fn uni_write(&mut self, offset: usize, value: u32) {
        if (0x2000..0x2800).contains(&offset) {
            let aux = self.uni(r::UNIP_COMP_AXI_AUX_FIELD);
            if self.clocks() && aux >> 24 == 15 && self.uni(r::PCS_COMMON_200) == 0x40 {
                self.pcs.insert((aux as u8, offset), value);
            }
            return;
        }
        self.unipro[offset / 4] = value;
        for (reg, id) in [
            (r::UNIP_PA_LOCAL_TX_LCC_ENABLE, attr::PA_LOCAL_TX_LCC_ENABLE),
            (r::UNIP_PA_TXHSADAPTTYPE, attr::PA_TXHSADAPTTYPE),
            (r::UNIP_PA_HIBERN8TIME, attr::PA_HIBERN8TIME),
        ] {
            if offset == reg.offset {
                self.host.local_attrs.insert(mib(id), value);
            }
        }
    }

    fn calibrated(&self, lane: u8) -> bool {
        let bank = |reg: Reg<u32>| self.pma[(reg.offset + usize::from(lane) * 0x800) / 4];
        let hz = u64::from(self.cfg.mclk);
        let ticks = |sel, reg: Reg<u32>| {
            let mut n = 0u64;
            for i in 0..3 {
                n = (n << 8) + u64::from(self.pcs(sel, reg.at(i, 4))?);
            }
            Some(n)
        };
        let period = ((1_000_000_000 + (hz - 1) / 2) / hz) as u32;
        let reference = if self.cfg.reference == Reference::Mhz26 {
            0x12
        } else {
            0x22
        };
        self.uni(r::UNIP_COMP_CLK_PERIOD) == (16_000_000_000 / hz) as u32
            && self.uni(r::PCS_REF_CLOCK) == reference
            && self.uni(r::PCS_COMMON_200) == 0
            && self.pcs(lane, r::PCS_TX_PERIOD) == Some(period)
            && self.pcs(lane + 4, r::PCS_RX_PERIOD) == Some(period)
            && ticks(lane, r::PCS_TX_LINE_RESET) == Some(hz * 32 / 10_000)
            && ticks(lane + 4, r::PCS_RX_LINE_RESET) == Some(hz / 1000)
            && self.pcs(lane, r::PCS_TX_04) == Some(1)
            && self.pcs(lane + 4, r::PCS_RX_25) == Some(0xf6)
            && self.pma[r::PMA_COMN_034.offset / 4] == 0xc3
            && bank(r::PMA_TRSV_804) == 0x44
            && bank(r::PMA_TRSV_A20) == 0xfa
            && bank(r::PMA_TRSV_93C) == 0x5e
    }

    fn pma_write(&mut self, now: Instant, offset: usize, value: u32) {
        if !self.clocks() {
            return;
        }
        if offset == r::PMA_CAL_CTRL.offset && value == 0 && self.pma[offset / 4] == 12 {
            self.count += 1;
            for lane in 0..self.cfg.available.min(2) {
                if self.cfg.mclk != 0 && self.calibrated(lane) {
                    self.next_cal[usize::from(lane)] = Some(now + self.cfg.calibration);
                }
            }
        }
        self.pma[offset / 4] = value;
    }

    fn ready(&self, now: Instant, lane: u8) -> bool {
        self.next_cal[usize::from(lane)].is_some_and(|t| t <= now)
            && !self.faults.contains(&Fault::Calibration(lane))
    }

    fn training_valid(&self, now: Instant) -> bool {
        self.released
            && self.phy
            && self.coherent == Some(self.cfg.coherent)
            && self.hc(r::HCI_SW_RST) == 0
            && self.hc(r::HCI_DATA_REORDER) == 10
            && self.hc(r::HCI_1US_TO_CNT_VAL) == self.cfg.mclk / 1_000_000
            && self.hc(r::HCI_TXPRDT_ENTRY_SIZE) == 0x8000_000c
            && self.hc(r::HCI_RXPRDT_ENTRY_SIZE) == 12
            && self.hc(r::HCI_AXIDMA_RWDATA_BURST_LEN) == 0x9800_0003
            && self.hc(r::HCI_IOP_ACG_DISABLE) & 1 == 0
            && self.hc(r::HCI_ERROR_EN_DL_LAYER) == 0x8000_2020
            && self.hc(r::HCI_ERROR_EN_N_LAYER) == 0x8000_0007
            && self.hc(r::HCI_ERROR_EN_T_LAYER) == 0x8000_0017
            && self.hc(r::HCI_FORCE_HCS) & 0x430 == 0x400
            && self.uni(r::UNIP_PA_DBG_OPTION_SUITE_1) == 0x9091_3c1c
            && self.uni(r::UNIP_PA_DBG_OPTION_SUITE_2) == 0xe01c_115f
            && self.uni(r::UNIP_T_CONNECTIONSTATE) == 1
            && (0..self.cfg.available.min(2)).all(|i| self.ready(now, i))
    }

    fn timers_valid(&self) -> bool {
        for (reg, times) in [
            (r::UNIP_DL_TIMEOUT, [8064, 28224, 20160]),
            (r::UNIP_PA_PWRMODEUSERDATA, [12000, 32000, 16000]),
            (r::UNIP_DME_PWR_REQ_LOCALL2TIMER, [8064, 28224, 20160]),
            (r::UNIP_DME_PWR_REQ_REMOTEL2TIMER, [12000, 32000, 16000]),
        ] {
            for (i, expected) in times.into_iter().enumerate() {
                if self.uni(reg.at(i, 4)) != expected {
                    return false;
                }
            }
        }
        self.uni(r::UNIP_PA_PEERRXHSADAPTINITIAL) == 0x82
            && self.uni(r::UNIP_PA_PEERRXHSADAPTREFRESH) == 7
            && self.uni(r::UNIP_PA_SAVECONFIGTIME) == 1000
            && self.uni(r::UNIP_DL_ERROR_IRQ_MASK) & 0x8000 != 0
    }

    fn dispatch(&mut self, now: Instant, op: u8) {
        match op {
            opcode::DME_LINK_STARTUP if !self.training_valid(now) => {
                self.host.inject(crate::Fault::LinkStartupFail(1));
            }
            opcode::DME_SET
                if self.host.uicarg[0] == mib(attr::PA_PWRMODE) && !self.timers_valid() =>
            {
                self.host.inject(crate::Fault::PwrModeFail);
            }
            opcode::DME_HIBER_EXIT
                if self.hc(r::HCI_CLKSTOP_CTRL) & 0x17 != 0 || self.pma[0] != 0x11 =>
            {
                self.host.inject(crate::Fault::HibernFail);
            }
            _ => {}
        }
    }
}

impl DwordRegs for ExynosModel {
    fn read_dword(&mut self, cx: &mut Ctx, offset: usize) -> u32 {
        let now = cx.now();
        match offset {
            HSI2.. => {
                if offset == HSI2 + IOCC.offset {
                    self.iocc.unwrap_or(0)
                } else if offset == HSI2 + 0x400 {
                    self.kdn_override.unwrap_or(self.kdn_status)
                } else {
                    0
                }
            }
            PMA.. => {
                if !self.clocks() {
                    return 0;
                }
                for i in 0..2u8 {
                    if offset - PMA == r::PMA_CAL_DONE.offset + usize::from(i) * 0x800 {
                        return u32::from(self.ready(now, i));
                    }
                }
                self.pma[(offset - PMA) / 4]
            }
            UNIPRO.. => self.uni_read(offset - UNIPRO),
            HCI.. => {
                if offset - HCI == r::HCI_SW_RST.offset
                    && self.reset_at.is_some_and(|t| t <= now)
                    && !self.faults.contains(&Fault::Reset)
                {
                    self.hci[r::HCI_SW_RST.offset / 4] = 0;
                }
                self.hci[(offset - HCI) / 4]
            }
            _ => self.host.read_dword(cx, offset),
        }
    }
    fn write_dword(&mut self, cx: &mut Ctx, offset: usize, value: u32) {
        let now = cx.now();
        match offset {
            HSI2.. => {
                if offset == HSI2 + IOCC.offset && self.phy && self.iocc.is_some() {
                    let value = if let Some(i) = self.faults.iter().position(|x| *x == Fault::Iocc)
                    {
                        self.faults.remove(i);
                        value ^ (1 << 4)
                    } else {
                        value
                    };
                    self.iocc = Some(value);
                    self.coherent = Some(value & COHERENT == COHERENT);
                }
            }
            PMA.. => self.pma_write(now, offset - PMA, value),
            UNIPRO.. => self.uni_write(offset - UNIPRO, value),
            HCI.. => self.hci_write(now, offset - HCI, value),
            _ => {
                if offset == off::UICCMD {
                    self.dispatch(now, value as u8);
                }
                let invert = !self.cfg.fixed_prdt && matches!(offset, off::UTRLCLR | off::UTMRLCLR);
                self.host
                    .write_dword(cx, offset, if invert { !value } else { value });
            }
        }
    }
}

impl Device for ExynosModel {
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
        self.host.tick(cx)
    }
    fn irq_asserted(&self) -> bool {
        self.host.irq_asserted()
    }
}
