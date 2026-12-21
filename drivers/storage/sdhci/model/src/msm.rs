//! Integrated SDCC v5 with independent power, DLL and card state.
//! Standard requests use the ordinary [`SdhciModel`] command and DMA path.
//! The resource callback models the caller's external clocks and rails.

use crate::{CardConfig, SdhciModel, cqhci::QueueModel, reg};
use core::time::Duration;
use hw::{Instant, Reg, time::us};
use qcom_ice_model as ice;
use sdhci::SignalVoltage;
use sdhci::msm::{Action, regs as r};
use sim::{Ctx, Device, Presence, Sim, Width, regfile::DwordRegs};

/// Queue-controller window in this synthetic device.
pub const CQ: usize = 0x1000;
/// Inline engine window in this synthetic device.
pub const ICE: usize = CQ + 0x1000;
/// Total synthetic mapping size.
pub const SIZE: usize = ICE + ice::SIZE;

/// Electrical behaviour independent of the driver's configuration.
#[derive(Debug, Clone)]
pub struct ModelConfig {
    /// Standard host features, card and wiring.
    pub host: crate::ModelConfig,
    /// CORE_MCI_VERSION.
    pub revision: u32,
    /// Time to acquire the primary DLL lock.
    pub lock: Duration,
    /// Time for the HS400 calibration.
    pub ddr_lock: Duration,
    /// Set bits indicate valid tuning taps.
    pub good_phases: u16,
    /// If nonempty, the provider rounds down to a rate from this set.
    pub rates: Vec<u32>,
    /// Optional inline engine attached to the queue.
    pub ice: Option<ice::ModelConfig>,
}

impl Default for ModelConfig {
    fn default() -> Self {
        let mut host = crate::ModelConfig::default().with_card(CardConfig::hs400(2048, false));
        host.caps |= 0x77 << 32;
        Self {
            host,
            revision: 0x1000_006e,
            lock: us(4),
            ddr_lock: us(20),
            good_phases: 0x07f0,
            rates: Vec::new(),
            ice: None,
        }
    }
}

/// Injected vendor failures are persistent until cleared.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum Fault {
    /// Suppress the specified power interrupt bits.
    Power(u32),
    /// Hold PWRCTL_STATUS across W1C.
    Clear,
    /// The card keeps DAT low after CMD11.
    Voltage,
    /// Force the provider to reject a resource operation.
    Resource(Action),
    /// Provider reports a source faster than requested.
    Overclock,
    /// Primary lock never arrives.
    Dll,
    /// The phase selector cannot stop the DLL output.
    Output,
    /// DDR calibration never completes.
    Ddr,
}

/// State observed when the card receives a command.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct Command {
    /// MMC or SD opcode.
    pub opcode: u8,
    /// Command argument.
    pub argument: u32,
    /// Effective bus frequency in Hz after dividing the external clock.
    pub card_hz: u32,
    /// External clock in Hz.
    pub core_hz: u32,
    /// Host Control 2 selector.
    pub mode: u8,
    /// Decoded tap for CMD19 or CMD21.
    pub tap: Option<u8>,
    /// CDR_EN in DLL_CONFIG.
    pub cdr: bool,
    /// Clock, rails, recovery mode and calibration permit this command.
    pub valid: bool,
}

/// Integrated register block, standard host and resource provider.
pub struct MsmModel {
    cfg: ModelConfig,
    host: SdhciModel,
    queue: QueueModel,
    ice: Option<ice::IceModel>,
    presence: Presence,
    vendor: Vec<u32>,
    faults: Vec<Fault>,
    actions: Vec<(Instant, Action)>,
    commands: Vec<Command>,
    acks: Vec<u32>,
    good_phases: u16,
    powered: bool,
    signal: SignalVoltage,
    core_hz: u32,
    bandwidth: u32,
    lock_at: Option<Instant>,
    ddr_at: Option<Instant>,
    core_reset: bool,
    card_reset: bool,
}
impl MsmModel {
    /// A reset controller and an unpowered card.
    #[must_use]
    pub fn new(cfg: ModelConfig) -> Self {
        let host = SdhciModel::new(cfg.host.clone());
        let mut m = Self {
            queue: QueueModel::new(cfg.ice.is_some()),
            ice: cfg.ice.clone().map(ice::IceModel::new),
            good_phases: cfg.good_phases,
            cfg,
            host,
            presence: Presence::new(SIZE),
            vendor: vec![0; CQ / 4],
            faults: Vec::new(),
            actions: Vec::new(),
            commands: Vec::new(),
            acks: Vec::new(),
            powered: false,
            signal: SignalVoltage::V180,
            core_hz: 0,
            bandwidth: 0,
            lock_at: None,
            ddr_at: None,
            core_reset: false,
            card_reset: false,
        };
        m.reset();
        m
    }

    fn reset(&mut self) {
        self.vendor.fill(0);
        self.queue.reset();
        if let Some(ice) = &mut self.ice {
            ice.reset();
        }
        self.vendor[r::MCI_VERSION.offset / 4] = self.cfg.revision;
        self.vendor[r::VENDOR_SPEC3.offset / 4] = r::FIFO_ALT_EN;
        self.vendor[r::DLL_CONFIG.offset / 4] = r::DLL_RST | r::DLL_PDN;
        self.lock_at = None;
        self.ddr_at = None;
        self.core_hz = 0;
    }
    /// Use this callback with `Controller::new_msm` for a slot in this simulation.
    pub fn provider(sim: &Sim<Self>) -> impl FnMut(Action) -> sdhci::Result<u32> + use<> {
        let sim = sim.clone();
        move |op| sim.with_device(|m, cx| m.apply(cx.now(), op))
    }

    /// Controller and card model configuration.
    pub const fn config(&self) -> &ModelConfig {
        &self.cfg
    }
    /// Access the standard host including its card and DMA statistics.
    pub const fn host(&self) -> &SdhciModel {
        &self.host
    }
    /// Inject a command error, remove a card or inspect its backing store.
    pub fn host_mut(&mut self) -> &mut SdhciModel {
        &mut self.host
    }
    /// Inspect the command queue.
    pub const fn queue(&self) -> &QueueModel {
        &self.queue
    }
    /// Inject a queue failure.
    pub fn queue_mut(&mut self) -> &mut QueueModel {
        &mut self.queue
    }
    /// Inspect the optional inline engine.
    pub fn ice(&self) -> Option<&ice::IceModel> {
        self.ice.as_ref()
    }
    /// Inject an inline engine failure.
    pub fn ice_mut(&mut self) -> Option<&mut ice::IceModel> {
        self.ice.as_mut()
    }
    /// The actual resource operations in order.
    pub fn actions(&self) -> &[(Instant, Action)] {
        &self.actions
    }
    /// The command stream at the SDCC interface.
    pub fn commands(&self) -> &[Command] {
        &self.commands
    }
    /// Every acknowledgement written to PWRCTL_CTL.
    pub fn acks(&self) -> &[u32] {
        &self.acks
    }
    /// Current simulated external supply state.
    #[must_use]
    pub const fn powered(&self) -> bool {
        self.powered
    }
    /// Current simulated VQMMC.
    #[must_use]
    pub const fn signal(&self) -> SignalVoltage {
        self.signal
    }
    /// Current bandwidth request in bytes per second.
    #[must_use]
    pub const fn bandwidth(&self) -> u32 {
        self.bandwidth
    }
    /// A vendor register without side effects.
    #[must_use]
    pub fn word(&self, reg: Reg<u32>) -> u32 {
        self.vendor.get(reg.offset / 4).copied().unwrap_or(u32::MAX)
    }
    /// Move the sampling window without changing the original configuration.
    /// A one bit marks a passing tap during tuning and payload transfers.
    pub fn set_eye(&mut self, passing: u16) {
        self.good_phases = passing;
    }
    /// Inject a persistent fault.
    pub fn inject(&mut self, fault: Fault) {
        self.faults.push(fault);
    }
    /// Restore normal vendor operation.
    pub fn clear_faults(&mut self) {
        self.faults.clear();
        self.queue.clear_faults();
        if let Some(ice) = &mut self.ice {
            ice.clear_faults();
        }
    }
    /// Remove the complete controller.
    pub fn vanish(&mut self) {
        self.presence.vanish();
        self.host.vanish();
    }
    /// The extra power interrupt line is active.
    #[must_use]
    pub fn power_irq(&self) -> bool {
        self.presence.is_present() && self.word(r::PWRCTL_STATUS) & self.word(r::PWRCTL_MASK) != 0
    }
    /// Latch a supply request independently of the ordinary host interface.
    pub fn power_request(&mut self, bits: u32) {
        let mut mask = r::POWER;
        for f in &self.faults {
            if let Fault::Power(v) = f {
                mask &= !v;
            }
        }
        self.vendor[r::PWRCTL_STATUS.offset / 4] |= bits & mask;
    }

    fn apply(&mut self, now: Instant, op: Action) -> sdhci::Result<u32> {
        self.actions.push((now, op));
        if self.faults.contains(&Fault::Resource(op)) {
            return Err(sdhci::Fault::Resource.into());
        }
        match op {
            Action::Rate(rate) => {
                self.core_hz = if self.faults.contains(&Fault::Overclock) {
                    rate.saturating_add(1)
                } else if self.cfg.rates.is_empty() {
                    rate
                } else {
                    self.cfg
                        .rates
                        .iter()
                        .copied()
                        .filter(|&v| v <= rate)
                        .max()
                        .ok_or(sdhci::Invalid::Clock(rate))?
                };
                return Ok(self.core_hz);
            }
            Action::Bandwidth(b) => self.bandwidth = b,
            Action::Power { vdd, signal } => {
                self.powered = vdd.is_some();
                self.signal = signal;
            }
            Action::CoreReset(held) => {
                self.core_reset = held;
                if held {
                    self.reset();
                    self.host.software_reset(1);
                }
            }
            Action::Ice(profile) => {
                if profile.is_some() && self.ice.as_ref().is_none_or(|ice| !ice.ready(now)) {
                    return Err(sdhci::Fault::Resource.into());
                }
                self.queue.slots = profile.map_or(0, qcom_ice::Profile::slots);
            }
            Action::CardReset(held) => {
                self.card_reset = held;
                if held && let Some(c) = self.host.card_mut() {
                    c.power_off();
                }
            }
        }
        Ok(0)
    }

    // Decode reflected Gray code independently from the phase encoder.
    fn tap(&self) -> u8 {
        let mut v = ((self.word(r::DLL_CONFIG) >> 20) & 15) as u8;
        v ^= v >> 1;
        v ^ (v >> 2)
    }

    fn mode(&self) -> u8 {
        self.host.r[reg::HOST_CONTROL2] & 7
    }
    fn card_hz(&self) -> u32 {
        if self.word(r::VENDOR_SPEC) & r::MCLK_SEL == 3 << 8 || self.mode() == 4 {
            self.core_hz / 2
        } else {
            self.core_hz
        }
    }

    fn command(&mut self) {
        let opcode = self.host.r[reg::COMMAND + 1] & 0x3f;
        let data = self.host.r[reg::COMMAND] & (1 << 5) != 0;
        let read = data && self.host.r[reg::TRANSFER_MODE] & (1 << 4) != 0;
        let tuning = matches!(opcode, 19 | 21);
        let tap = self.tap();
        let dll = self.word(r::DLL_CONFIG);
        let status = self.word(r::DLL_STATUS);
        let cdr = dll & r::CDR_EN != 0;
        let mode = self.mode();
        let hs400 = self.host.card().is_some_and(|c| c.ext_csd()[185] & 15 == 3);
        let strobe = hs400
            && self
                .host
                .card()
                .is_some_and(|c| c.ext_csd()[183] & 0x80 != 0);
        let high = mode == 3 || (mode == 2 && self.cfg.host.caps & (1 << 45) != 0);
        let locked = status & r::DLL_LOCK != 0;
        let calibrated = status & r::DDR_DLL_LOCK != 0;
        let good = self.good_phases & (1 << tap) != 0;
        let pad_ok =
            (self.word(r::VENDOR_SPEC) & r::PAD_LOW != 0) == (self.signal == SignalVoltage::V180);
        let mut valid = self.powered
            && pad_ok
            && !self.core_reset
            && !self.card_reset
            && self.host.bus_on()
            && self.core_hz != 0
            && self.bandwidth != 0
            && self.host.clock_divider() == 0;
        if tuning {
            valid &= !cdr && locked && dll & r::CDR_EXT_EN != 0;
            if let Some(card) = self.host.card_mut() {
                card.bad_sample = !good;
            }
        } else if data && high {
            valid &= locked && (strobe || (good && cdr == read));
        }
        if hs400 && high {
            valid &= calibrated && (self.word(r::DDR_200_CFG) & r::CMDIN_RCLK_EN != 0) == strobe;
        }
        if !valid {
            self.host.inject(crate::FaultRule {
                fault: crate::Fault::CmdTimeout,
                opcode: Some(opcode),
                times: 1,
            });
        }
        self.commands.push(Command {
            opcode,
            argument: self.host.u32_at(reg::ARGUMENT),
            card_hz: self.card_hz(),
            core_hz: self.core_hz,
            mode,
            tap: tuning.then_some(tap),
            cdr,
            valid,
        });
    }

    fn host_write(&mut self, cx: &mut Ctx, offset: usize, width: Width, value: u64) {
        let power = self.host.r[reg::POWER_CONTROL] & 1 != 0;
        let low = self.host.r[reg::HOST_CONTROL2] & 8 != 0;
        self.host.mmio_write(cx, offset, width, value);
        let now_on = self.host.r[reg::POWER_CONTROL] & 1 != 0;
        let now_low = self.host.r[reg::HOST_CONTROL2] & 8 != 0;
        if power != now_on {
            self.power_request(if now_on { r::BUS_ON } else { r::BUS_OFF });
        } else if now_on && low != now_low {
            self.power_request(if now_low { r::IO_LOW } else { r::IO_HIGH });
        }
        if self.host.bus_on()
            && now_low
            && self.signal == SignalVoltage::V180
            && !self.faults.contains(&Fault::Voltage)
            && let Some(c) = self.host.card_mut()
        {
            c.clock_restarted();
        }
        if (offset..offset + width.bytes()).contains(&(reg::COMMAND + 1)) {
            self.command();
        }
    }

    fn dll_write(&mut self, now: Instant, offset: usize, mut v: u32) {
        if offset == r::DLL_CONFIG.offset
            && self.faults.contains(&Fault::Output)
            && self.word(r::DLL_STATUS) & r::DLL_LOCK != 0
        {
            v |= r::CK_OUT_EN;
        }
        self.vendor[offset / 4] = v;
        let dll = self.word(r::DLL_CONFIG);
        let cfg2 = self.word(r::DLL_CONFIG_2);
        let status = self.word(r::DLL_STATUS);
        if dll & (r::DLL_RST | r::DLL_PDN) != 0 || cfg2 & r::DLL_CLOCK_DISABLE != 0 {
            self.vendor[r::DLL_STATUS.offset / 4] = 0;
            self.lock_at = None;
            self.ddr_at = None;
            return;
        }
        let cycles = if cfg2 & r::FLL_CYCLE_CNT != 0 { 8 } else { 4 };
        let correct = (self.card_hz() * cycles + 9_600_000) / 19_200_000;
        if dll & (r::DLL_EN | r::CK_OUT_EN) == r::DLL_EN | r::CK_OUT_EN
            && status & r::DLL_LOCK == 0
            && !self.faults.contains(&Fault::Dll)
            && (cfg2 >> 10) & 0xff == correct
        {
            self.lock_at.get_or_insert(now + self.cfg.lock);
        }
        if cfg2 & r::DDR_CAL_EN != 0
            && status & r::DLL_LOCK != 0
            && status & r::DDR_DLL_LOCK == 0
            && !self.faults.contains(&Fault::Ddr)
        {
            self.ddr_at.get_or_insert(now + self.cfg.ddr_lock);
        }
    }
}

impl DwordRegs for MsmModel {
    fn read_dword(&mut self, cx: &mut Ctx, off: usize) -> u32 {
        if off >= ICE {
            return self.ice.as_mut().map_or(u32::MAX, |ice| {
                ice.mmio_read(cx, off - ICE, Width::W32) as u32
            });
        }
        if off >= CQ {
            if (0x100..0x500).contains(&(off - CQ)) {
                return self.ice.as_ref().map_or(0, |ice| ice.host_word(off - CQ));
            }
            return self.queue.read(off - CQ);
        }
        self.vendor[off / 4]
    }
    fn write_dword(&mut self, cx: &mut Ctx, off: usize, v: u32) {
        if off >= ICE {
            if let Some(ice) = &mut self.ice {
                ice.mmio_write(cx, off - ICE, Width::W32, u64::from(v));
            }
            return;
        }
        if off >= CQ {
            self.queue.write(off - CQ, v);
            return;
        }
        match off {
            off if off == r::PWRCTL_CLEAR.offset => {
                if !self.faults.contains(&Fault::Clear) {
                    self.vendor[r::PWRCTL_STATUS.offset / 4] &= !v;
                }
            }
            off if off == r::PWRCTL_CTL.offset => {
                self.acks.push(v);
                self.vendor[off / 4] = v;
            }
            off if off == r::MCI_VERSION.offset
                || off == r::PWRCTL_STATUS.offset
                || off == r::DLL_STATUS.offset => {}
            off if off == r::DLL_CONFIG.offset || off == r::DLL_CONFIG_2.offset => {
                self.dll_write(cx.now(), off, v);
            }
            _ => self.vendor[off / 4] = v,
        }
    }
}

impl Device for MsmModel {
    fn mmio_read(&mut self, cx: &mut Ctx, off: usize, w: Width) -> u64 {
        if let Some(v) = self.presence.guard(off, w) {
            return v;
        }
        if off < reg::SIZE {
            self.host.mmio_read(cx, off, w)
        } else {
            self.read_dwords(cx, off, w)
        }
    }
    fn mmio_write(&mut self, cx: &mut Ctx, off: usize, w: Width, v: u64) {
        if self.presence.accepts(off, w) {
            if off < reg::SIZE {
                self.host_write(cx, off, w, v);
            } else {
                self.write_dwords(cx, off, w, v);
            }
        }
    }
    fn tick(&mut self, cx: &mut Ctx) -> Option<Instant> {
        if !self.presence.is_present() {
            return None;
        }
        let mut next = self.host.tick(cx);
        self.queue.tick(cx, &mut self.host);
        for (due, bit) in [
            (&mut self.lock_at, r::DLL_LOCK),
            (&mut self.ddr_at, r::DDR_DLL_LOCK),
        ] {
            if let Some(at) = *due {
                if cx.now() >= at {
                    self.vendor[r::DLL_STATUS.offset / 4] |= bit;
                    *due = None;
                } else {
                    next = Some(next.map_or(at, |n| n.min(at)));
                }
            }
        }
        next
    }
    fn irq_asserted(&self) -> bool {
        self.presence.is_present()
            && (self.host.irq_asserted()
                || self.power_irq()
                || self.ice.as_ref().is_some_and(Device::irq_asserted))
    }
}
