//! Behavioral model for Callisto and Rio mailbox registers and queue DMA.
//!
//! The device reads the published descriptor or context registers, validates
//! DMA grants, walks physical ring slots and writes replies into the indicated
//! queues. Client results are synthetic. No runtime program is executed.
#![forbid(unsafe_code)]
#![warn(missing_docs)]
use core::time::Duration;
use gcip::{
    kci::{self, Opcode},
    uci,
};
use gcip_mailbox::Port;
use hw::{BusAddr, DmaBuffer, Instant, Reg, Segment, time::us};
use sim::{Ctx, Device, Presence, Width, regfile::DwordRegs};
use std::collections::{BTreeMap, VecDeque};

mod context;
mod protocol;
use context::Context;
type Check<T> = Result<T, &'static str>;

/// Protocol and device-side behavior.
#[derive(Clone, Copy, Debug)]
pub struct ModelConfig {
    /// Hardware variant and element format.
    pub port: Port,
    /// Delay from a command doorbell to queue consumption.
    pub latency: Duration,
    /// Firmware identity returned on exchange.
    pub info: kci::Info,
    /// A remote processor owns these Rio queues.
    pub external: bool,
}
impl ModelConfig {
    /// A normally responsive mailbox.
    pub const fn new(port: Port) -> Self {
        Self {
            port,
            latency: us(15),
            info: kci::Info {
                timestamp: 57,
                flavor: 3,
                change: 202,
            },
            external: false,
        }
    }
    /// A Rio context consumed directly by a peer.
    pub const fn external() -> Self {
        Self {
            external: true,
            ..Self::new(Port::Vii)
        }
    }
}
impl Default for ModelConfig {
    fn default() -> Self {
        Self::new(Port::DspKci)
    }
}
/// Fault and timing controls. A one-shot command rejection does not
/// change the modeled firmware resource table.
#[derive(Clone, Copy, Debug, Default)]
pub struct Faults {
    /// Do not consume newly published commands.
    pub stall: bool,
    /// Hold completions in firmware until [Model::release].
    pub hold: bool,
    /// Suppress interrupt assertion while still completing DMA.
    pub mute: bool,
    /// Do not reflect mailbox enable.
    pub inactive: bool,
    /// Corrupt the sequence on the next normal completion.
    pub sequence: bool,
    /// Corrupt the client field on the next client completion.
    pub client: bool,
    /// Return this status once for a matching KCI operation.
    pub reject: Option<(Opcode, u16)>,
}

/// Observed wire format.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Operation {
    /// Kernel operation.
    Control(Opcode),
    /// DSP client or fence operation.
    Uci(uci::Kind),
    /// TPU runtime command code.
    Vii(u16),
}
/// A command read from actual device-visible queue memory.
#[derive(Clone, Debug, PartialEq, Eq)]
pub struct Seen {
    /// Decoded operation.
    pub operation: Operation,
    /// Queue sequence.
    pub sequence: u64,
    /// Client identity when relevant.
    pub client: u32,
    /// Complete packet including reserved bytes.
    pub raw: Vec<u8>,
    /// Temporary KCI input or supplementary UCI object.
    pub data: Vec<u8>,
}
/// A scripted result for a UCI or VII submission.
#[derive(Clone, Copy, Debug, Default)]
pub struct Outcome {
    /// Runtime-specific completion status.
    pub status: u16,
    /// Opaque DSP result.
    pub opaque: [u8; 16],
    /// TPU cluster index.
    pub cluster: i8,
    /// TPU return value.
    pub value: u64,
}

/// One simulated mailbox, suitable for composition into a larger device.
pub struct Model {
    cfg: ModelConfig,
    presence: Presence,
    regs: BTreeMap<usize, u32>,
    context: Option<Context>,
    grants: Vec<Segment>,
    due: Option<Instant>,
    faults: Faults,
    commands: Vec<Seen>,
    results: VecDeque<Outcome>,
    held: VecDeque<Vec<u8>>,
    ready: VecDeque<Vec<u8>>,
    clients: BTreeMap<u32, u8>,
    links: BTreeMap<u32, u32>,
    open: u32,
    telemetry: BTreeMap<u16, Segment>,
    violation: Option<&'static str>,
    kicks: u32,
}
impl Default for Model {
    fn default() -> Self {
        Self::new(ModelConfig::default())
    }
}
impl Model {
    /// Construct a disabled mailbox.
    pub fn new(cfg: ModelConfig) -> Self {
        Self {
            cfg,
            presence: Presence::new(
                if matches!(cfg.port, Port::Iif | Port::Uci | Port::DspKci) {
                    0x100
                } else {
                    0x2000
                },
            ),
            regs: BTreeMap::new(),
            context: None,
            grants: Vec::new(),
            due: None,
            faults: Faults::default(),
            commands: Vec::new(),
            results: VecDeque::new(),
            held: VecDeque::new(),
            ready: VecDeque::new(),
            clients: BTreeMap::new(),
            links: BTreeMap::new(),
            open: 0,
            telemetry: BTreeMap::new(),
            violation: None,
            kicks: 0,
        }
    }
    /// Immutable device configuration.
    pub const fn config(&self) -> &ModelConfig {
        &self.cfg
    }
    /// Add a live DMA grant. Call before writing any context registers.
    pub fn map(&mut self, d: &impl DmaBuffer) {
        self.grants.push(Segment::new(
            d.bus_addr(),
            u32::try_from(d.len()).expect("modeled region length"),
        ));
    }
    /// Remove all grants after shutdown.
    pub fn unmap_all(&mut self) {
        self.grants.clear();
    }
    /// Replace timing and fault behavior.
    pub const fn inject(&mut self, faults: Faults) {
        self.faults = faults;
    }
    /// Hot removal stops all queue processing.
    pub fn vanish(&mut self) {
        self.presence.vanish();
        self.due = None;
    }
    /// Reset context registers and processor state, retaining trace and grants.
    pub fn reset(&mut self) {
        self.regs.clear();
        self.context = None;
        self.due = None;
        self.held.clear();
        self.ready.clear();
        self.clients.clear();
        self.links.clear();
        self.open = 0;
        self.telemetry.clear();
    }
    /// First protocol violation, if any.
    pub const fn violation(&self) -> Option<&'static str> {
        self.violation
    }
    /// Recorded command traffic.
    pub fn commands(&self) -> &[Seen] {
        &self.commands
    }
    /// Context activation state.
    pub const fn enabled(&self) -> bool {
        self.presence.is_present() && self.context.is_some()
    }
    /// Number of command doorbell writes, including space notifications.
    pub const fn kicks(&self) -> u32 {
        self.kicks
    }
    /// Look up the firmware allocation for a client.
    pub fn allocation(&self, client: u32) -> Option<u8> {
        self.clients.get(&client).copied()
    }
    /// Look up a linked TPU offload client.
    pub fn linked(&self, client: u32) -> Option<u32> {
        self.links.get(&client).copied()
    }
    /// Activated hardware context bits.
    pub const fn opened(&self) -> u32 {
        self.open
    }
    /// Telemetry mapping observed in a control command.
    pub fn mapping(&self, opcode: Opcode) -> Option<Segment> {
        self.telemetry.get(&(opcode as u16)).copied()
    }
    /// Inspect a CSR independently of host MMIO.
    pub fn reg(&self, reg: Reg<u32>) -> u32 {
        self.get(reg.offset)
    }
    /// Set a simulated hardware register, including malformed device cursors.
    pub fn set(&mut self, reg: Reg<u32>, value: u32) {
        self.regs.insert(reg.offset, value);
    }
    /// Script the next client result.
    pub fn result(&mut self, outcome: Outcome) {
        self.results.push_back(outcome);
    }
    /// Release the oldest or newest delayed completion.
    pub fn release(&mut self, cx: &mut Ctx, newest: bool) -> bool {
        let Some(raw) = (if newest {
            self.held.pop_back()
        } else {
            self.held.pop_front()
        }) else {
            return false;
        };
        self.ready.push_back(raw);
        self.deliver(cx);
        true
    }
    /// Resume servicing a queue after clearing a stall.
    pub fn resume(&mut self, cx: &mut Ctx) {
        self.faults.stall = false;
        self.schedule(cx);
    }
    /// Inject a firmware-originated KCI request even when normal replies are held.
    pub fn reverse(&mut self, cx: &mut Ctx, r: kci::Response) {
        assert!(self.cfg.port.control() && r.reverse());
        self.ready.push_back(protocol::response(r));
        self.deliver(cx);
    }
    /// Raise ancillary DSP interrupt sources.
    pub fn auxiliary(&mut self, bits: u32) {
        assert!(self.dsp());
        self.raise(bits & !1);
    }
    fn get(&self, off: usize) -> u32 {
        self.regs.get(&off).copied().unwrap_or(0)
    }
    fn grant(&self, addr: BusAddr, bytes: usize) -> Check<()> {
        if !self.grants.iter().any(|s| {
            addr.0 >= s.addr.0
                && addr
                    .0
                    .checked_add(bytes as u64)
                    .is_some_and(|end| end <= s.end())
        }) {
            return Err("DMA outside granted memory");
        }
        Ok(())
    }
    fn fail(&mut self, s: &'static str) {
        self.violation.get_or_insert(s);
    }
    fn deliver(&mut self, cx: &mut Ctx) {
        if let Err(e) = self.flush(cx) {
            self.fail(e);
        }
    }
    fn schedule(&mut self, cx: &mut Ctx) {
        if !self.faults.stall && self.due.is_none() {
            let at = cx.now() + self.cfg.latency;
            self.due = Some(at);
            cx.wake_at(at);
        }
    }
}

impl DwordRegs for Model {
    fn read_dword(&mut self, _: &mut Ctx, off: usize) -> u32 {
        self.get(off)
    }
    fn write_dword(&mut self, cx: &mut Ctx, off: usize, v: u32) {
        if let Err(e) = self.write(cx, off, v) {
            self.fail(e);
        }
    }
}
impl Device for Model {
    fn mmio_read(&mut self, cx: &mut Ctx, off: usize, w: Width) -> u64 {
        if let Some(value) = self.presence.guard(off, w) {
            return value;
        }
        self.read_dwords(cx, off, w)
    }
    fn mmio_write(&mut self, cx: &mut Ctx, off: usize, w: Width, v: u64) {
        if self.presence.accepts(off, w) {
            self.write_dwords(cx, off, w, v);
        }
    }
    fn tick(&mut self, cx: &mut Ctx) -> Option<Instant> {
        if !self.presence.is_present() {
            return None;
        }
        if self.due.is_some_and(|at| at <= cx.now()) {
            self.due = None;
            if !self.faults.stall
                && let Err(e) = self.dispatch(cx)
            {
                self.fail(e);
            }
        }
        self.due
    }
    fn irq_asserted(&self) -> bool {
        self.presence.is_present()
            && if self.dsp() {
                self.get(0x50) != 0
            } else {
                self.get(0x1808) & self.get(0x20) != 0
            }
    }
}
