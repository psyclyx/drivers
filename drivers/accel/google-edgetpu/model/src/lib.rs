//! Rio power, fabric, security, mailbox and client model.
//!
//! The simulated processor checks its authentication record, power
//! handshake and stream maps, then consumes real DMA queue descriptors.
//! It records opaque runtime packets and can return scripted results.
//! No firmware bytes are executed.
#![forbid(unsafe_code)]
#![warn(missing_docs)]

use core::time::Duration;
use gcip::kci::Opcode;
use gcip_mailbox::{Port, regs::rio};
use gcip_mailbox_model::{Model as Mailbox, ModelConfig as Queue, Operation};
use google_gsa_model::Gsa;
use gs_ssmt::{Field, Mode};
use gs_ssmt_model::{Model as Router, ModelConfig as Route};
use hw::{Instant, Reg, time::us};
use sim::{Ctx, Device, Presence, Width, regfile::DwordRegs};
use std::collections::BTreeMap;

pub mod fixture;

/// Synthetic MMIO placement on the shared simulation bus.
pub mod space {
    /// Processor view relative to the simulated TPU_TOP.
    pub const PROCESSOR: usize = 0x001a_0000;
    /// Kernel control mailbox.
    pub const CONTROL: usize = 0x30000;
    /// Standard VII mailbox.
    pub const USER: usize = 0x32000;
    /// First of three external windows.
    pub const EXTERNAL: usize = 0x50000;
    /// Mailbox window size.
    pub const STRIDE: usize = 0x2000;
    /// Shareability controller.
    pub const SYSREG: usize = 0x0020_0000;
    /// First SSMT.
    pub const LEFT: usize = 0x0021_0000;
    /// Second SSMT.
    pub const RIGHT: usize = 0x0022_0000;
    /// Optional clock observation.
    pub const CMU: usize = 0x0023_0000;
    /// Security processor.
    pub const GSA: usize = 0x0024_0000;
}
/// Initial state and IP capabilities.
#[derive(Debug, Clone, Copy)]
pub struct ModelConfig {
    /// Local state-machine completion delay.
    pub latency: Duration,
    /// Models an already gated controller.
    pub gated: bool,
    /// Initial ready mask across four state machines.
    pub initialized: u8,
    /// Refuse an uncorrected sequencer.
    pub needs_patch: bool,
    /// Stream router operating mode.
    pub mode: Mode,
    /// Independent clock readback multiplier.
    pub multiplier: u16,
}
impl Default for ModelConfig {
    fn default() -> Self {
        Self {
            latency: us(9),
            gated: false,
            initialized: 0,
            needs_patch: true,
            mode: Mode::Client,
            multiplier: 221,
        }
    }
}
/// Dynamic faults. Mailbox and security faults are injected separately.
#[derive(Debug, Clone, Copy, Default)]
pub struct Faults {
    /// Suppress one state machine's completion.
    pub stuck: Option<usize>,
    /// Ignore shareability writes.
    pub share: bool,
    /// Never complete a voluntary power collapse.
    pub no_shutdown: bool,
    /// Number of silent processor starts before normal operation.
    pub silent: u8,
}

/// One integrated simulated accelerator.
pub struct Model {
    config: ModelConfig,
    presence: Presence,
    faults: Faults,
    registers: BTreeMap<usize, u32>,
    pending: [Option<Instant>; 4],
    shutdown: Option<Instant>,
    auth: Option<u64>,
    running: bool,
    suppressed: bool,
    starts: u32,
    fault: Option<&'static str>,
    /// Security mailbox and manager state.
    pub gsa: Gsa,
    /// Both stream mapping banks.
    pub routes: [Router; 2],
    /// KCI queues and firmware behavior.
    pub control: Mailbox,
    /// Standard VII queues.
    pub user: Mailbox,
    /// Peer-owned external contexts.
    pub peers: [Mailbox; 3],
}
impl Default for Model {
    fn default() -> Self {
        Self::new(ModelConfig::default())
    }
}
const LPM: usize = 0x001d_0020;
const FIRST_STATUS: usize = 0x001c_1708;
const SHARE: usize = space::SYSREG + 0x700;
impl Model {
    /// Start with no code loaded and independent power and MMIO state.
    pub fn new(config: ModelConfig) -> Self {
        let mut registers = BTreeMap::from([
            (LPM, if config.gated { 0x128 } else { 0 }),
            (0x001d_0028, 0x100),
            (SHARE, 5),
            (SHARE + 4, 6),
            (space::CMU + 0x10c, u32::from(config.multiplier) << 16),
        ]);
        for index in 0..4 {
            if config.initialized & (1 << index) != 0 || config.gated {
                registers.insert(FIRST_STATUS + index * 4096, 0x90);
            }
        }
        let profile = Route {
            mode: config.mode,
            ..Route::default()
        };
        Self {
            config,
            presence: Presence::new(space::GSA + 4096),
            faults: Faults::default(),
            registers,
            pending: [None; 4],
            shutdown: None,
            auth: None,
            running: false,
            suppressed: false,
            starts: 0,
            fault: None,
            gsa: Gsa::default(),
            routes: [Router::new(profile), Router::new(profile)],
            control: Mailbox::new(Queue::new(Port::TpuKci)),
            user: Mailbox::new(Queue::new(Port::Vii)),
            peers: core::array::from_fn(|_| Mailbox::new(Queue::external())),
        }
    }
    /// Initial model characteristics.
    pub const fn config(&self) -> ModelConfig {
        self.config
    }
    /// Replace dynamic fault settings.
    pub const fn inject(&mut self, faults: Faults) {
        self.faults = faults;
    }
    /// Remove the device from the bus.
    pub fn vanish(&mut self) {
        self.presence.vanish();
    }
    /// Physical firmware allocation expected by the security processor.
    pub const fn image(&mut self, physical: u64) {
        self.auth = Some(physical);
    }
    /// Number of hardware-manager starts.
    pub const fn starts(&self) -> u32 {
        self.starts
    }
    /// First power, fabric or queue protocol violation.
    pub fn violation(&self) -> Option<&'static str> {
        self.fault
            .or(self.control.violation())
            .or(self.user.violation())
            .or_else(|| self.peers.iter().find_map(Mailbox::violation))
    }
    /// Current shareability controls.
    pub fn ports(&self) -> [u32; 2] {
        [self.get(SHARE), self.get(SHARE + 4)]
    }
    /// Read one processor CSR without recording MMIO.
    pub fn register(&self, r: Reg<u32>) -> u32 {
        self.get(space::PROCESSOR + r.offset)
    }
    fn get(&self, off: usize) -> u32 {
        self.registers.get(&off).copied().unwrap_or(0)
    }
    fn device(&mut self, off: usize) -> Option<(&mut dyn Device, usize)> {
        use space::{CMU, CONTROL, EXTERNAL, GSA, LEFT, RIGHT, STRIDE, USER};
        match off {
            GSA.. => Some((&mut self.gsa, off - GSA)),
            RIGHT..CMU => Some((&mut self.routes[1], off - RIGHT)),
            LEFT..RIGHT => Some((&mut self.routes[0], off - LEFT)),
            CONTROL..USER => Some((&mut self.control, off - CONTROL)),
            USER..0x34000 => Some((&mut self.user, off - USER)),
            EXTERNAL..0x56000 => Some((
                &mut self.peers[(off - EXTERNAL) / STRIDE],
                (off - EXTERNAL) % STRIDE,
            )),
            _ => None,
        }
    }
    fn patched(&self) -> bool {
        self.get(0x001c_080c) == 0x2126_1101
            && self.get(0x001c_0810) == 0x1111_1005
            && self.get(0x001c_0af8) == 0x1106_1104
            && self.get(0x001c_0b28) == 0x0200_1118
            && self.get(0x001c_2024) == 197
            && self.get(0x001c_2030) == 5
            && self.get(0x001c_2034) == 1
            && self.get(0x001c_012c) == 3
    }
    fn activate(&mut self) {
        if self
            .auth
            .is_none_or(|p| self.gsa.services.bodies(gsa::Image::Tpu) != [p])
        {
            self.fault = Some("unexpected secure image");
        }
        if !self.control.enabled() || !self.user.enabled() || self.ports() != [0x3001; 2] {
            self.fault = Some("start before queues or shareability");
        }
        if self.config.needs_patch && !self.patched() {
            self.fault = Some("missing sequencer corrections");
        }
        if self.get(LPM) & 0x28 != 8
            || self.get(0x001d_0028) & 0x160 != 0x160
            || self.get(0x001d_0030) != 2
            || self.get(0x001d_0038) != 2
            || (0..4).any(|i| self.get(FIRST_STATUS + i * 4096) & 0x90 != 0x90)
        {
            self.fault = Some("incorrect local power state");
        }
        self.registers.insert(LPM, 8);
        self.starts = self.starts.saturating_add(1);
        self.suppressed = self.faults.silent != 0;
        self.faults.silent = self.faults.silent.saturating_sub(1);
        self.control
            .set(rio::BOOT, if self.suppressed { 1 } else { 6 });
    }
    fn manager(&mut self) {
        let running = self.gsa.services.state(gsa::Image::Tpu) == 2;
        if self.running != running {
            self.running = running;
            if running {
                self.activate();
            } else {
                self.shutdown = None;
                self.control.reset();
                self.user.reset();
            }
        }
    }
    fn check_routes(&mut self, before: usize) {
        for seen in &self.user.commands()[before..] {
            let id = seen.client;
            if id == 0
                || id >= 16
                || self.control.allocation(id).is_none()
                || self.routes.iter().any(|r| {
                    [Field::ReadVid, Field::WriteVid]
                        .iter()
                        .any(|&field| r.word(field, id as u8).is_none_or(|v| v & 127 != id))
                })
            {
                self.fault = Some("work outside an active routed client");
            }
        }
    }
    fn update(&mut self, cx: &mut Ctx) -> Option<Instant> {
        for (i, due) in self.pending.iter_mut().enumerate() {
            if due.take_if(|at| *at <= cx.now()).is_some() {
                self.registers.insert(FIRST_STATUS + i * 4096, 0x90);
            }
        }
        if self.shutdown.take_if(|at| *at <= cx.now()).is_some() {
            self.registers.insert(LPM, 0x128);
        }
        if self.running && !self.suppressed {
            let k = self.control.commands().len();
            let u = self.user.commands().len();
            let next = [self.control.tick(cx), self.user.tick(cx)];
            self.check_routes(u);
            if self.control.commands()[k..]
                .iter()
                .any(|s| s.operation == Operation::Control(Opcode::Shutdown))
                && !self.faults.no_shutdown
                && self.control.mapping(Opcode::Log).is_none()
            {
                self.shutdown = Some(cx.now() + self.config.latency);
            }
            for (i, peer) in self.peers.iter().enumerate() {
                if self.control.opened() & (1 << (16 + i)) != 0 && !peer.enabled() {
                    self.fault = Some("opened peer without queue context");
                }
            }
            return self
                .next_power()
                .into_iter()
                .chain(next.into_iter().flatten())
                .min();
        }
        self.next_power()
    }
    fn next_power(&self) -> Option<Instant> {
        self.pending
            .iter()
            .copied()
            .flatten()
            .chain(self.shutdown)
            .min()
    }
}
impl DwordRegs for Model {
    fn read_dword(&mut self, cx: &mut Ctx, off: usize) -> u32 {
        let stamp = 0x1_0000_0000u64.saturating_add(cx.now().as_nanos());
        match off {
            0x001a_01c0 => stamp as u32,
            0x001a_01c4 => (stamp >> 32) as u32,
            _ => self.get(off),
        }
    }
    fn write_dword(&mut self, cx: &mut Ctx, off: usize, value: u32) {
        for i in 0..4 {
            let status = FIRST_STATUS + i * 4096;
            if off == status - 4 {
                if self.get(status) & 16 != 0 || value != 1 {
                    self.fault = Some("invalid state machine start");
                }
                if self.faults.stuck != Some(i) {
                    self.pending[i] = Some(cx.now() + self.config.latency);
                }
                return;
            }
        }
        if self.faults.share && (off == SHARE || off == SHARE + 4) {
            return;
        }
        self.registers.insert(off, value);
    }
}
impl Device for Model {
    fn mmio_read(&mut self, cx: &mut Ctx, off: usize, w: Width) -> u64 {
        if let Some(value) = self.presence.guard(off, w) {
            return value;
        }
        self.manager();
        if let Some((d, r)) = self.device(off) {
            d.mmio_read(cx, r, w)
        } else {
            self.read_dwords(cx, off, w)
        }
    }
    fn mmio_write(&mut self, cx: &mut Ctx, off: usize, w: Width, v: u64) {
        if !self.presence.accepts(off, w) {
            return;
        }
        self.manager();
        if let Some((d, r)) = self.device(off) {
            d.mmio_write(cx, r, w, v);
        } else {
            self.write_dwords(cx, off, w, v);
        }
    }
    fn tick(&mut self, cx: &mut Ctx) -> Option<Instant> {
        if !self.presence.is_present() {
            return None;
        }
        self.manager();
        self.update(cx)
    }
    fn irq_asserted(&self) -> bool {
        self.presence.is_present()
            && (self.control.irq_asserted() || self.user.irq_asserted() || self.gsa.irq_asserted())
    }
}
