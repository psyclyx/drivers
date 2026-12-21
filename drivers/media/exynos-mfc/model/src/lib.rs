//! Register and DMA model for one MFC core and a local on-the-fly port.
//!
//! The model runs the firmware command protocol with deterministic
//! scheduling. Tests supply encoded bytes and decoded plane data. It
//! neither executes firmware nor transcodes video.
#![forbid(unsafe_code)]
#![warn(missing_docs)]

use core::time::Duration;
use exynos_mfc::{Command, Firmware, Kind, Minimum, Reason, Sequence, Status, regs as r, wire};
use hw::{DmaBuffer, Instant, Reg, Segment, time::us};
use sim::{Ctx, Device, Presence, Width, regfile::DwordRegs};
use smccc_model::media::{Change, Service};
use std::collections::{BTreeMap, VecDeque};
use video::{Arena, Crop, Mode, Size};

mod frame;
mod performance;
pub use performance::Performance;
mod protocol;

/// Core MMIO aperture size.
pub const SIZE: usize = 0x1_0000;
/// Model-only offset of the adjacent optional HWFC/vOTF aperture.
pub const SIDE: usize = SIZE;
/// Model-only monitor conduit, independent of both hardware windows.
pub const MONITOR: usize = SIDE + 0x4000;
const END: usize = MONITOR + 8;

/// Secure-world expectations, independent of driver configuration.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct Security {
    /// Raw protection ID.
    pub engine: u32,
    /// Authorized protected firmware IOVA.
    pub firmware: u32,
    /// Require the protected metadata control bit on OPEN.
    pub metadata: bool,
}

/// Synthetic initial sequence, suitable for a small simulation.
pub fn sequence(size: Size) -> Sequence {
    Sequence {
        coded: size,
        visible: Crop::full(size),
        pictures: 2,
        vectors: 1,
        scratch: 1024,
        minimum: Minimum::default(),
        profile: 1,
        luma_bits: 8,
        chroma_bits: 8,
        chroma: 1,
        compressed: false,
    }
}

/// Firmware identity, scheduling and transfer bounds.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct ModelConfig {
    /// Version fields supplied by SYS_INIT.
    pub firmware: Firmware,
    /// One command or batch duration.
    pub latency: Duration,
    /// Maximum NAL commands completed together.
    pub batch: u8,
    /// Require RISC_NONSECURE_BASE_ADDR.
    pub split_base: bool,
    /// Protected domain, including EL3 reset and secure base ownership.
    pub security: Option<Security>,
    /// Default decoder header and firmware memory requirements.
    pub sequence: Sequence,
    /// Maximum sampled input or output bytes per plane.
    pub max_transfer: usize,
    /// Raw bytes sampled at each source luma address.
    pub sample: usize,
}

impl Default for ModelConfig {
    fn default() -> Self {
        Self {
            firmware: Firmware {
                ip: wire::IP_16_6,
                build: 0x4501_0203,
            },
            latency: us(40),
            batch: 1,
            split_base: true,
            security: None,
            sequence: sequence(Size {
                width: 64,
                height: 32,
            }),
            max_transfer: 8 * 1024 * 1024,
            sample: 16,
        }
    }
}

/// Sequence-header response for the next header transaction.
#[derive(Debug, Clone, Default)]
pub struct Header {
    /// Override the default memory requirements or decoder resolution.
    pub sequence: Option<Sequence>,
    /// Compressed bytes consumed by parsing. Defaults to all input bytes.
    pub consumed: Option<u32>,
    /// Header bytes DMA-written by an encoder.
    pub bytes: Vec<u8>,
}

/// Additional decoder sequence registers returned with SEQ_DONE.
#[derive(Debug, Clone, Copy, Default)]
pub struct HeaderStatus {
    /// Interlaced display reported before the first frame.
    pub interlaced: bool,
    /// Raw D_H264_INFO, including MBAFF.
    pub h264: u32,
    /// Raw D_VIDEO_SIGNAL_TYPE.
    pub signal: u32,
}

/// Simulated display scheduler decision.
#[derive(Debug, Clone, Copy, Default, PartialEq, Eq)]
pub enum Show {
    /// Write and display the submitted picture.
    #[default]
    Current,
    /// Hold for a future display.
    Hold,
    /// Write the submitted picture and display the oldest held one.
    Previous,
    /// Display a held picture without consuming input.
    Only,
    /// Redisplay a retained VP9 or AV1 reference by index.
    Repeat(u8),
    /// Consume without a destination.
    Skip,
    /// All display pictures are drained.
    Empty,
    /// Drain before a new header.
    Change,
    /// Replace scratch and DPB requirements within this sequence.
    Resize(Sequence),
}

/// One simulated decode result. Fields not supplied default to zero.
#[derive(Debug, Clone)]
pub struct Decode {
    /// Firmware scheduling decision.
    pub show: Show,
    /// Main plane payloads, written independently at the supplied addresses.
    pub planes: [Vec<u8>; 3],
    /// Override compressed bytes consumed.
    pub consumed: Option<u32>,
    /// Hardware reference mask after this frame.
    pub used: u64,
    /// Picture type.
    pub kind: Kind,
    /// Additional display status bits.
    pub flags: u32,
    /// HEVC information word.
    pub hevc: u32,
    /// Video signal type.
    pub signal: u32,
    /// ST 2094-40 register data.
    pub hdr: Option<[u32; 30]>,
    /// Scripted supplemental decoder results.
    pub report: Report,
    /// Raw SEI payload, written to firmware metadata DMA if present.
    pub raw: Vec<u8>,
}
impl Default for Decode {
    fn default() -> Self {
        Self {
            show: Show::Current,
            planes: Default::default(),
            consumed: None,
            used: 0,
            kind: Kind::I,
            flags: 0,
            hevc: 1 << 11,
            signal: 0,
            hdr: None,
            report: Report::default(),
            raw: Vec::new(),
        }
    }
}

/// Additional decoder reporting registers.
#[derive(Debug, Clone, Default)]
pub struct Report {
    /// Additional decoded picture status, including the direct tile count.
    pub decoded_flags: u32,
    /// AVC picture information, including MBAFF.
    pub h264: u32,
    /// Static light and mastering metadata.
    pub light: Option<[u32; 7]>,
    /// Frame packing words.
    pub packing: Option<[u32; 3]>,
    /// Displayed picture CRC words.
    pub display: [u32; 5],
    /// Decoded picture CRC words.
    pub decoded: [u32; 5],
    /// Detected content origin and extent. Direct path only.
    pub bars: Option<[u32; 2]>,
    /// AV1 grain synthesis metadata. Direct path only.
    pub grain: Option<[u32; 44]>,
    /// AV1 status. Direct path only.
    pub av1: u32,
}

/// Simulated encoding order.
#[derive(Debug, Clone, Copy, Default, PartialEq, Eq)]
pub enum Emit {
    /// Retire the submitted source.
    #[default]
    Current,
    /// Hold this input without emitting bytes.
    Hold,
    /// Consume and retain a new input, returning an older one.
    Previous,
}

/// One simulated encode result.
#[derive(Debug, Clone)]
pub struct Encode {
    /// Which source is completed.
    pub emit: Emit,
    /// Coded bytes written to DMA or forwarded to the transport mux.
    pub bytes: Vec<u8>,
    /// Slice type.
    pub kind: Kind,
    /// NAL_DONE_INFO.
    pub info: u32,
}
impl Default for Encode {
    fn default() -> Self {
        Self {
            emit: Emit::Current,
            bytes: Vec::new(),
            kind: Kind::I,
            info: 0,
        }
    }
}

/// Model faults and response mutations. One-shot overrides apply to
/// the next matching transaction. Stuck status bits persist until clear.
#[derive(Debug, Clone, Copy)]
pub enum Fault {
    /// Leave the next RISC startup or command unanswered.
    Stall,
    /// Reject the next firmware transaction.
    Error(u32),
    /// Override a response reason.
    Reason(u32),
    /// Override one direct register on the next interrupt.
    Register(Reg<u32>, u32),
    /// Corrupt one NAL completion word.
    Entry(usize, u32),
    /// Complete the next two queued commands in reverse order.
    Reverse,
    /// Hold software reset.
    ResetStuck,
    /// Never acknowledge bus quiescence.
    BusStuck,
    /// Keep a bus transaction pending after quiescence.
    Pending,
    /// Keep the direct interface not ready.
    NotReady,
    /// Keep the queue interface not ready.
    QueueNotReady,
    /// Apply one monitor refusal or lose one acknowledgement.
    Protection(smccc_model::media::Fault),
    /// Clear pending MMIO and firmware fault overrides.
    Clear,
}

#[derive(Default)]
struct Faults {
    stall: bool,
    error: Option<u32>,
    reason: Option<u32>,
    reg: Option<(Reg<u32>, u32)>,
    entry: Option<(usize, u32)>,
    reverse: bool,
    reset: bool,
    bus: bool,
    pending: bool,
    ready: bool,
    queue: bool,
}

/// Actual frame transaction observed by the model.
#[derive(Debug, Clone)]
pub struct Transfer {
    /// Firmware instance.
    pub number: u16,
    /// Stream mode.
    pub mode: Mode,
    /// NAL command ID, absent for direct commands.
    pub queued: Option<u32>,
    /// Picture tag from the command.
    pub tag: u32,
    /// Plane addresses.
    pub planes: [u32; 3],
    /// Compressed stream start address.
    pub stream: u32,
    /// Input bytes read from the CPB or sampled luma plane.
    pub input: Vec<u8>,
    /// Destination ticket index, for decode.
    pub index: Option<u8>,
    /// Dynamic encoder parameter change mask.
    pub changes: u32,
    /// Region map address, zero if absent.
    pub roi: u32,
}

#[derive(Clone, Copy)]
struct Surface {
    planes: [u32; 3],
    tag: u32,
    kind: Kind,
}
struct Context {
    mode: Mode,
    base: u32,
    streamed: bool,
    parsed: bool,
    initialized: bool,
    sequence: Sequence,
    held: VecDeque<Surface>,
    references: [Option<Surface>; 64],
    number: u16,
    count: u32,
    metadata: (u32, u32),
    dpbs: u32,
    sizes: [u32; 3],
    strides: [u32; 3],
    aux: [u32; 2],
    aux_strides: [u32; 2],
    scratch: (u32, u32),
}
impl Context {
    fn new(mode: Mode, base: u32, streamed: bool, sequence: Sequence, number: u16) -> Self {
        Self {
            mode,
            base,
            streamed,
            parsed: false,
            initialized: false,
            sequence,
            held: VecDeque::new(),
            references: [None; 64],
            number,
            count: 0,
            metadata: (0, 0),
            dpbs: 0,
            sizes: [0; 3],
            strides: [0; 3],
            aux: [0; 2],
            aux_strides: [0; 2],
            scratch: (0, 0),
        }
    }
    fn flush(&mut self) {
        self.held.clear();
        self.references.fill(None);
    }
}

#[derive(Clone, Copy)]
enum Work {
    Boot,
    Command(u32),
    Queue,
}

/// A deterministic co-processor protocol model. Register all DMA mappings
/// with [`Self::map`] before issuing commands.
pub struct MfcModel {
    cfg: ModelConfig,
    presence: Presence,
    regs: Vec<u32>,
    areas: Vec<(Arena, Segment)>,
    monitor: Service,
    booted: bool,
    initialized: bool,
    sleeping: bool,
    queued: bool,
    contexts: BTreeMap<u16, Context>,
    pending: Option<(Instant, Work)>,
    faults: Faults,
    headers: VecDeque<(Header, HeaderStatus)>,
    decodes: VecDeque<Decode>,
    encodes: VecDeque<Encode>,
    commands: Vec<Command>,
    transfers: Vec<Transfer>,
    transport: Vec<Vec<u8>>,
    image: Option<u32>,
    resets: u64,
    failure: Option<&'static str>,
}
type Checked<T> = Result<T, &'static str>;

impl MfcModel {
    /// Initially powered, uninitialized model.
    pub fn new(cfg: ModelConfig) -> Self {
        Self {
            cfg,
            presence: Presence::new(END),
            regs: vec![0; END / 4],
            areas: Vec::new(),
            monitor: Service::new(
                cfg.security.map_or(0, |s| s.engine),
                cfg.security.map(|s| s.firmware),
            ),
            booted: false,
            initialized: false,
            sleeping: false,
            queued: false,
            contexts: BTreeMap::new(),
            pending: None,
            faults: Faults::default(),
            headers: VecDeque::new(),
            decodes: VecDeque::new(),
            encodes: VecDeque::new(),
            commands: Vec::new(),
            transfers: Vec::new(),
            transport: Vec::new(),
            image: None,
            resets: 0,
            failure: None,
        }
    }
    /// Immutable identity and scheduling policy.
    pub const fn config(&self) -> &ModelConfig {
        &self.cfg
    }
    /// Observe requests and hardware-side secure-world ownership.
    pub const fn monitor(&self) -> &Service {
        &self.monitor
    }

    /// Map a secure IOVA to its contiguous simulation-bus backing.
    /// The caller keeps the mapping and DMA allocation alive.
    pub fn map_iova(&mut self, window: Arena, physical: Segment) {
        assert_eq!(window.bytes(), physical.len);
        assert!(
            physical
                .addr
                .0
                .checked_add(u64::from(physical.len))
                .is_some()
        );
        assert!(!self.areas.iter().any(|&(a, _)| a.overlaps(window)));
        self.areas.push((window, physical));
    }
    /// Register the bounds of a DMA mapping on the simulation bus.
    /// This borrows no memory from the mapping.
    pub fn map(&mut self, d: &impl DmaBuffer) {
        let window = Arena::of(d).expect("MFC model mapping");
        self.map_iova(window, window.segment());
    }
    /// Forget all mappings after quiescence.
    pub fn unmap_all(&mut self) {
        self.areas.clear();
    }
    /// Simulate removal.
    pub fn vanish(&mut self) {
        self.presence.vanish();
        self.pending = None;
    }
    /// Queue the next sequence response.
    pub fn header(&mut self, h: Header) {
        self.header_status(h, HeaderStatus::default());
    }
    /// Queue a sequence response with additional decoder registers.
    pub fn header_status(&mut self, h: Header, status: HeaderStatus) {
        self.headers.push_back((h, status));
    }
    /// Queue the next simulated decode.
    pub fn decode(&mut self, d: Decode) {
        self.decodes.push_back(d);
    }
    /// Queue the next simulated encode.
    pub fn encode(&mut self, e: Encode) {
        self.encodes.push_back(e);
    }
    /// Read back a core register without changing hardware state.
    pub fn word(&self, reg: Reg<u32>) -> u32 {
        self.regs[reg.offset / 4]
    }
    /// Read back a local link register.
    pub fn side(&self, reg: Reg<u32>) -> u32 {
        self.regs[(SIDE + reg.offset) / 4]
    }
    /// Direct command history.
    pub fn commands(&self) -> &[Command] {
        &self.commands
    }
    /// Frame transaction history.
    pub fn transfers(&self) -> &[Transfer] {
        &self.transfers
    }
    /// Bytes emitted to an external transport mux.
    pub fn transport(&self) -> &[Vec<u8>] {
        &self.transport
    }
    /// First word actually fetched from the firmware allocation.
    pub const fn image(&self) -> Option<u32> {
        self.image
    }
    /// Number of reset assertions.
    pub const fn resets(&self) -> u64 {
        self.resets
    }
    /// Most recent protocol violation, if any.
    pub const fn failure(&self) -> Option<&'static str> {
        self.failure
    }
    /// Add or clear a fault.
    pub fn inject(&mut self, fault: Fault) {
        let f = &mut self.faults;
        match fault {
            Fault::Stall => f.stall = true,
            Fault::Error(n) => f.error = Some(n),
            Fault::Reason(n) => f.reason = Some(n),
            Fault::Register(reg, v) => f.reg = Some((reg, v)),
            Fault::Entry(i, v) => f.entry = Some((i, v)),
            Fault::Reverse => f.reverse = true,
            Fault::ResetStuck => f.reset = true,
            Fault::BusStuck => f.bus = true,
            Fault::Pending => f.pending = true,
            Fault::NotReady => f.ready = true,
            Fault::QueueNotReady => f.queue = true,
            Fault::Protection(fault) => self.monitor.inject(fault),
            Fault::Clear => *f = Faults::default(),
        }
    }
    fn set(&mut self, r: Reg<u32>, v: u32) {
        self.regs[r.offset / 4] = v;
    }
    fn read<const N: usize>(&self, r: Reg<u32>) -> [u32; N] {
        core::array::from_fn(|i| self.word(r.at(i, 4)))
    }
    fn write(&mut self, r: Reg<u32>, v: &[u32]) {
        for (i, &v) in v.iter().enumerate() {
            self.set(r.at(i, 4), v);
        }
    }
    fn schedule(&mut self, cx: &Ctx, work: Work) {
        if !core::mem::take(&mut self.faults.stall) {
            self.pending = Some((cx.now().saturating_add(self.cfg.latency), work));
        }
    }
    fn reply(&mut self, reason: Reason, status: Status) {
        let code = self.faults.reason.take().unwrap_or(reason as u32);
        self.set(r::ERROR_CODE, status.0);
        self.set(r::RISC2HOST_CMD, code);
        self.set(r::RISC2HOST_INT, 1);
        self.set(r::FIRMWARE_STATUS_INFO, if self.queued { 2 } else { 1 });
        if let Some((reg, v)) = self.faults.reg.take() {
            self.set(reg, v);
        }
    }
    fn reject(&mut self, msg: &'static str) {
        self.failure = Some(msg);
        self.reply(Reason::Error, Status(145));
    }
    fn reset(&mut self) {
        self.resets += 1;
        self.pending = None;
        self.booted = false;
        self.queued = false;
        if !self.sleeping {
            self.initialized = false;
            self.contexts.clear();
        }
        self.regs[..SIZE / 4].fill(0);
    }
}

impl smccc_model::Endpoint for MfcModel {
    fn input(&mut self, input: smccc::Registers) {
        self.monitor.input(input);
    }
    fn output(&self) -> smccc::Registers {
        self.monitor.output()
    }
}

impl DwordRegs for MfcModel {
    fn read_dword(&mut self, _: &mut Ctx, off: usize) -> u32 {
        if off == MONITOR + smccc_model::COMPLETE.offset {
            return u32::from(self.monitor.complete());
        }
        let raw = self.regs[off / 4];
        if off == r::FIRMWARE_STATUS_INFO.offset {
            return raw & !u32::from(self.faults.ready) & !(u32::from(self.faults.queue) << 1);
        }
        if off == r::MFC_RESET.offset && self.faults.reset {
            return 1;
        }
        raw
    }
    fn write_dword(&mut self, cx: &mut Ctx, off: usize, value: u32) {
        if off == MONITOR {
            let idle = self.pending.is_none()
                && (!self.booted || self.sleeping || self.word(r::MFC_OFF) != 0);
            match self.monitor.enter(value, idle) {
                Some(Change::Engine(true)) => self.reset(),
                Some(Change::Engine(false)) => self.booted = false,
                Some(Change::Firmware(false)) => {
                    self.sleeping = false;
                    self.initialized = false;
                    self.contexts.clear();
                }
                _ => {}
            }
            return;
        }
        let reg = Reg::new(off);
        if self.cfg.security.is_some()
            && [
                r::MFC_RESET,
                r::RISC_BASE_ADDRESS,
                r::RISC_NONSECURE_BASE_ADDR,
            ]
            .contains(&reg)
        {
            self.reject("normal-world access to a secure boot register");
            return;
        }
        self.regs[off / 4] = value;
        if reg == r::MFC_RESET && value == 0x1fff {
            self.reset();
        } else if reg == r::MFC_BUS_RESET_CTRL {
            if value & 1 != 0 {
                self.pending = None;
                self.queued = false;
                self.sleeping = false;
                if !self.faults.bus {
                    self.set(reg, 3);
                }
                self.set(r::MFC_RPEND, u32::from(self.faults.pending));
            } else {
                self.set(reg, 0);
            }
        } else if reg == r::RISC_ON && value & 1 != 0 {
            self.schedule(cx, Work::Boot);
        } else if reg == r::HOST2RISC_INT && value & 1 != 0 {
            let code = self.word(r::HOST2RISC_CMD);
            self.set(reg, 0);
            if let Some(cmd) = Command::from_raw(code & 0xffff) {
                self.commands.push(cmd);
            }
            self.set(r::FIRMWARE_STATUS_INFO, 0);
            // Some firmware omits the readiness handshake. Its mailbox
            // still consumes START before accepting STOP.
            if code == Command::StopQueue as u32
                && let Some((_, Work::Command(previous))) = self.pending
                && previous == Command::StartQueue as u32
                && let Err(msg) = self.run(cx, Work::Command(previous))
            {
                self.reject(msg);
                return;
            }
            self.schedule(cx, Work::Command(code));
        } else if reg == r::NAL_QUEUE_INPUT_COUNT && self.queued && self.pending.is_none() {
            self.schedule(cx, Work::Queue);
        }
    }
}

impl Device for MfcModel {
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
        let (at, work) = self.pending?;
        if cx.now() < at {
            return Some(at);
        }
        self.pending = None;
        if let Err(e) = self.run(cx, work) {
            self.reject(e);
        }
        self.pending.map(|(at, _)| at)
    }
    fn irq_asserted(&self) -> bool {
        self.presence.is_present() && self.word(r::RISC2HOST_INT) != 0
    }
}
