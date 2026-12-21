//! Callisto register, GSA and autonomous mailbox model.
//!
//! Synthetic register windows share a simulated bus. Power state changes
//! require modeled time. The processor observes authenticated addresses,
//! the boot mode page, queue readiness, power and routing fields. Opaque
//! DSP instructions and runtime programs are never executed.
#![forbid(unsafe_code)]
#![warn(missing_docs)]
use core::{num::NonZeroU8, time::Duration};
use gcip::{kci::Opcode, uci};
use gcip_mailbox::Port;
use gcip_mailbox_model::{Model as Mailbox, ModelConfig as Queue, Operation};
use google_gsa_model::{Gsa, manager::Services};
use gs_ssmt::Mode;
use gs_ssmt_model::{Model as Router, ModelConfig as Route};
use hw::{BusAddr, Instant, Reg, time::us};
use sim::{Ctx, Device, Presence, Width, regfile::DwordRegs};
use std::collections::BTreeMap;
pub mod fixture;
mod signals;
pub use signals::Tables;

/// Synthetic addresses relative to a single test bus.
pub mod space {
    /// Processor aperture.
    pub const PROCESSOR: usize = 0;
    /// Shareability registers.
    pub const SYSREG: usize = 0x0030_0000;
    /// IDMA SSMT.
    pub const IDMA: usize = 0x0031_0000;
    /// Instruction and data SSMT.
    pub const INST: usize = 0x0032_0000;
    /// Kernel mailbox.
    pub const CONTROL: usize = 0x0033_0000;
    /// User mailbox.
    pub const USER: usize = 0x0033_1000;
    /// Inter-IP fence mailbox.
    pub const FENCES: usize = 0x0033_2000;
    /// External security processor mailbox.
    pub const GSA: usize = 0x0034_0000;
}
/// Simulated hardware revisions and delays.
#[derive(Debug, Clone, Copy)]
pub struct ModelConfig {
    /// Revision returned by the core.
    pub revision: u32,
    /// Local sequencer transition latency.
    pub latency: Duration,
    /// Expected initial state for the management PSM.
    pub initialized: Option<u8>,
    /// SSMT mode for both banks.
    pub mode: Mode,
}
impl Default for ModelConfig {
    fn default() -> Self {
        Self {
            revision: 0x101,
            latency: us(6),
            initialized: None,
            mode: Mode::Client,
        }
    }
}
/// Independently controllable failures and delays.
#[derive(Debug, Default, Clone, Copy)]
pub struct Faults {
    /// Refuse to complete this PSM index.
    pub stuck: Option<usize>,
    /// Keep the processor active after mailbox shutdown.
    pub no_shutdown: bool,
    /// Ignore reset requests.
    pub no_reset: bool,
    /// Reject this many reset requests before accepting.
    pub denials: u8,
    /// Start this many silent firmware instances.
    pub silent: u8,
    /// Reject shareability writes.
    pub share: bool,
    /// Delay device fence publication until explicit release.
    pub late: bool,
}
/// All devices in one simulated block.
pub struct Model {
    config: ModelConfig,
    presence: Presence,
    faults: Faults,
    registers: BTreeMap<usize, u32>,
    pending: [Option<(Instant, u32)>; 5],
    running: bool,
    suppressed: bool,
    watchdog: bool,
    reset_key: bool,
    auth: Vec<u64>,
    boot: Option<BusAddr>,
    boots: Vec<u32>,
    fault: Option<&'static str>,
    tables: Option<Tables>,
    cursor: usize,
    /// Attached trusted loader and manager service.
    pub gsa: Gsa,
    /// IDMA followed by instruction and data.
    pub routes: [Router; 2],
    /// Kernel mailbox model.
    pub control: Mailbox,
    /// Client mailbox model.
    pub user: Mailbox,
    /// Dedicated fence mailbox.
    pub fences: Mailbox,
}
impl Default for Model {
    fn default() -> Self {
        Self::new(ModelConfig::default())
    }
}
impl Model {
    /// Firmware starts unloaded. All stream IDs are inactive.
    pub fn new(config: ModelConfig) -> Self {
        let mut registers = BTreeMap::from([
            (0x40000, 0x10),
            (0x80000, config.revision),
            (0x446b0, 3 << 15),
            (space::SYSREG, 4),
            (space::SYSREG + 4, 5),
        ]);
        if let Some(state) = config.initialized {
            registers.insert(0x44688, 0x90 | u32::from(state & 15));
        }
        let mut gsa = Gsa::default();
        gsa.services = Services::new(NonZeroU8::new(4).unwrap());
        let profile = Route {
            mode: config.mode,
            ..Route::default()
        };
        Self {
            config,
            presence: Presence::new(space::GSA + 0x1000),
            faults: Faults::default(),
            registers,
            pending: [None; 5],
            running: false,
            suppressed: false,
            watchdog: false,
            reset_key: false,
            auth: Vec::new(),
            boot: None,
            boots: Vec::new(),
            fault: None,
            tables: None,
            cursor: 0,
            gsa,
            routes: [Router::new(profile), Router::new(profile)],
            control: Mailbox::new(Queue::new(Port::DspKci)),
            user: Mailbox::new(Queue::new(Port::Uci)),
            fences: Mailbox::new(Queue::new(Port::Iif)),
        }
    }
    /// Original virtual hardware.
    pub const fn config(&self) -> ModelConfig {
        self.config
    }
    /// Replace active fault settings.
    pub const fn inject(&mut self, faults: Faults) {
        self.faults = faults;
    }
    /// Remove all register windows.
    pub fn vanish(&mut self) {
        self.presence.vanish();
    }
    /// Register the expected physical images and MCU boot control page.
    pub fn images(&mut self, physical: [u64; 4], boot: BusAddr) {
        self.auth = physical.to_vec();
        self.boot = Some(boot);
    }
    /// First model invariant violation.
    pub fn violation(&self) -> Option<&'static str> {
        self.fault
            .or(self.control.violation())
            .or(self.user.violation())
            .or(self.fences.violation())
    }
    /// Observe boot modes across automatic retries and recovery resets.
    pub fn boots(&self) -> &[u32] {
        &self.boots
    }
    /// Inspect a processor register.
    pub fn register(&self, r: Reg<u32>) -> u32 {
        self.get(r.offset)
    }
    /// Programmed shareability words.
    pub fn ports(&self) -> [u32; 2] {
        [self.get(space::SYSREG), self.get(space::SYSREG + 4)]
    }
    /// Assert one hardware watchdog interrupt.
    pub fn watchdog(&mut self) {
        self.watchdog = true;
        self.registers.insert(0x86000, 1);
    }
    /// Whether the dedicated watchdog line is high.
    pub const fn fired(&self) -> bool {
        self.watchdog
    }
    fn get(&self, off: usize) -> u32 {
        self.registers.get(&off).copied().unwrap_or(0)
    }
    fn device(&mut self, off: usize) -> Option<(&mut dyn Device, usize)> {
        use space::{CONTROL, FENCES, GSA, IDMA, INST, USER};
        match off {
            GSA.. => Some((&mut self.gsa, off - GSA)),
            FENCES.. => Some((&mut self.fences, off - FENCES)),
            USER.. => Some((&mut self.user, off - USER)),
            CONTROL.. => Some((&mut self.control, off - CONTROL)),
            INST.. => Some((&mut self.routes[1], off - INST)),
            IDMA.. => Some((&mut self.routes[0], off - IDMA)),
            _ => None,
        }
    }
    fn activate(&mut self, cx: &Ctx) {
        if self.gsa.services.bodies(gsa::Image::Dsp) != self.auth || self.auth.len() != 4 {
            self.fault = Some("incorrect authentication order");
        }
        if !self.user.enabled()
            || !self.control.enabled()
            || self.ports() != [0x3001; 2]
            || self.get(0x45688) & 31 != 16
        {
            self.fault = Some("processor started before queues, fabric or top power");
        }
        let mode = self.boot.map_or(0, |a| cx.read_u32_le(a));
        self.boots.push(mode);
        if mode == 1 {
            self.registers.insert(0x44688, 0x93);
            self.suppressed = true;
        } else {
            self.registers.insert(0x44688, 0x90);
            self.registers.insert(0x97000, 7);
            self.registers.insert(0x86000, 1);
            self.suppressed = self.faults.silent != 0;
            self.faults.silent = self.faults.silent.saturating_sub(1);
        }
    }
    fn manager(&mut self, cx: &Ctx) {
        let running = self.gsa.services.state(gsa::Image::Dsp) == 3;
        if running != self.running {
            self.running = running;
            if running {
                self.activate(cx);
            } else if self.get(0x44688) & 31 != 19 {
                self.fault = Some("GSA shutdown before power gating");
            }
        }
    }
    fn override_output(&mut self, cx: &Ctx, value: u32) {
        if self.get(0x4468c) != 3 {
            self.fault = Some("manual outputs without override");
        }
        let prev = self.get(0x446b0);
        self.registers.insert(0x446b0, value);
        let reset = 3 << 15;
        if value & reset == 0 {
            self.registers.insert(0x446a0, 0);
            if prev & reset != 0 {
                self.control.reset();
                self.user.reset();
                self.fences.reset();
                self.cursor = self.user.commands().len();
                if let Some(t) = &mut self.tables {
                    t.delayed.clear();
                }
            }
        } else if prev & reset == 0 && value & 0xc == 8 && !self.faults.no_reset {
            if self.faults.denials > 0 {
                self.faults.denials -= 1;
                self.registers.insert(0x446a0, 8);
            } else {
                self.registers.insert(0x446a0, 4);
                self.activate(cx);
            }
        }
    }
    fn schedule(&mut self, cx: &mut Ctx, i: usize) {
        let base = 0x41680 + i * 4096;
        self.registers.insert(base + 8, 0);
        if self.faults.stuck == Some(i) {
            return;
        }
        let cfg = self.get(base);
        let state = if cfg & 1 != 0 {
            (cfg >> 2) & 3
        } else {
            u32::from(i < 4) * 3
        };
        let at = cx.now() + self.config.latency;
        self.pending[i] = Some((at, state));
        cx.wake_at(at);
    }
    fn command_effects(&mut self, cx: &mut Ctx, control: usize) {
        for i in control..self.control.commands().len() {
            let operation = self.control.commands()[i].operation;
            if operation == Operation::Control(Opcode::Shutdown) && !self.faults.no_shutdown {
                if self.get(0x44380) != 1 {
                    self.fault = Some("disabled automatic power gating");
                }
                self.registers.insert(0x44688, 0x93);
            }
        }
        while self.cursor < self.user.commands().len() {
            let command = &self.user.commands()[self.cursor];
            if command.operation != Operation::Uci(uci::Kind::Unblock) {
                if self.control.allocation(command.client).is_none() {
                    self.fault = Some("unscheduled client");
                }
                if let Some(t) = self.tables.as_mut() {
                    match t.ready(cx, &command.data, self.faults.late) {
                        Ok(true) => {
                            if !self.user.release(cx, false) {
                                self.fault = Some("missing client result");
                            }
                        }
                        Ok(false) => break,
                        Err(e) => {
                            self.fault = Some(e);
                            break;
                        }
                    }
                }
            }
            self.cursor += 1;
        }
    }
}
impl DwordRegs for Model {
    fn read_dword(&mut self, _: &mut Ctx, off: usize) -> u32 {
        self.get(off)
    }
    fn write_dword(&mut self, cx: &mut Ctx, off: usize, v: u32) {
        match off {
            space::SYSREG | 0x0030_0004 if self.faults.share => (),
            0x41684..=0x45684 if off % 4096 == 0x684 && v == 1 => {
                self.schedule(cx, (off - 0x41684) / 4096);
            }
            0x446a8 => self.override_output(cx, v),
            0x86004 => self.reset_key = v == 0xa55a_a55a,
            0x86000 => {
                if !self.reset_key {
                    self.fault = Some("watchdog update without key");
                }
                if v & 32 != 0 {
                    self.watchdog = false;
                }
                self.reset_key = false;
                self.registers.insert(off, v & !32);
            }
            0x0028_4010 if v == 1 << 11 => {
                if self.get(0x0028_0018) != 13 || self.get(0x0028_0000) != 1 {
                    self.fault = Some("incorrect instruction monitor configuration");
                }
                self.registers.insert(0x0028_0098, 0x121);
            }
            _ => {
                self.registers.insert(off, v);
            }
        }
    }
}
impl Device for Model {
    fn mmio_read(&mut self, cx: &mut Ctx, off: usize, width: Width) -> u64 {
        if let Some(value) = self.presence.guard(off, width) {
            return value;
        }
        self.manager(cx);
        if let Some((d, local)) = self.device(off) {
            d.mmio_read(cx, local, width)
        } else {
            self.read_dwords(cx, off, width)
        }
    }
    fn mmio_write(&mut self, cx: &mut Ctx, off: usize, width: Width, value: u64) {
        if !self.presence.accepts(off, width) {
            return;
        }
        self.manager(cx);
        if let Some((d, local)) = self.device(off) {
            d.mmio_write(cx, local, width, value);
        } else {
            self.write_dwords(cx, off, width, value);
        }
    }
    fn tick(&mut self, cx: &mut Ctx) -> Option<Instant> {
        if !self.presence.is_present() {
            return None;
        }
        self.manager(cx);
        for (index, slot) in self.pending.iter_mut().enumerate() {
            if let Some((_, state)) = slot.take_if(|(at, _)| *at <= cx.now()) {
                self.registers.insert(0x41688 + index * 4096, 0x90 | state);
            }
        }
        let power = self.pending.iter().flatten().map(|v| v.0).min();
        if !self.running || self.suppressed {
            return power;
        }
        let control = self.control.commands().len();
        let next = [
            power,
            self.control.tick(cx),
            self.user.tick(cx),
            self.fences.tick(cx),
        ]
        .into_iter()
        .flatten()
        .min();
        self.command_effects(cx, control);
        next
    }
    fn irq_asserted(&self) -> bool {
        self.presence.is_present()
            && (self.watchdog
                || self.gsa.irq_asserted()
                || self.control.irq_asserted()
                || self.user.irq_asserted())
    }
}
