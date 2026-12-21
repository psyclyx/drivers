//! I²C lens and optical stabilizer models. The model observes message
//! boundaries so two adjacent byte writes differ from a word transfer.
//! DSP commands are word addressed. AF latches at the second message.

use super::{CameraModel, Fault as BusFault, ModelConfig as BusConfig};
use camera_ctrl::Width;
use hw::Instant;
use i2c_model::Target;

/// Selected target behavior.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum Chip {
    /// Twelve-bit focus and diagnostic data.
    Ak737x,
    /// Focus, shared servo gates and application loader.
    Sem1215s,
    /// Optical stabilization DSP.
    Lc898128,
}

/// Lens target characteristics.
#[derive(Debug, Clone, Copy)]
pub struct ModelConfig {
    /// Target command set.
    pub chip: Chip,
    /// Status samples before an AF or DSP state change is acknowledged.
    pub busy_reads: u8,
}

impl ModelConfig {
    /// One transient status sample by default.
    #[must_use]
    pub const fn new(chip: Chip) -> Self {
        Self {
            chip,
            busy_reads: 1,
        }
    }
}

/// Faults for the next matching handshake.
#[derive(Debug, Clone, Copy)]
pub enum Fault {
    /// Forward a byte-level fault to the transport.
    Bus(BusFault),
    /// Stall the next transition until [`LensModel::complete`].
    Stuck,
    /// Read back a cleared AF enable after a successful enable transfer.
    LostEnable,
    /// Report a loader error after the last block.
    Loader(u8),
    /// Change one bit in checksum readback.
    Checksum,
    /// Ignore the requested application version at reset.
    Version,
    /// Override the DSP ROM state readback.
    Rom(u8),
}

#[derive(Default)]
struct Application {
    length: usize,
    bytes: Vec<u8>,
    verified: bool,
    status: u8,
    bad_sum: bool,
    old_version: bool,
}

#[derive(Clone, Copy)]
struct Pending {
    addr: u32,
    ready: u8,
    count: Option<u8>,
}

/// Independent target. Seed identity, active state, calibration data
/// and samples with [`Self::load`] before attaching to an adapter.
pub struct LensModel {
    cfg: ModelConfig,
    bus: CameraModel,
    first: usize,
    messages: Vec<(u32, usize)>,
    positions: Vec<u16>,
    latch: Option<u8>,
    pending: Option<Pending>,
    stuck: bool,
    lost_enable: bool,
    app: Application,
    commands: Vec<(u32, u32)>,
    selector: u32,
    rom: u8,
    violations: usize,
}

impl LensModel {
    /// Inactive AF and OIS. DSP ROM reports a booted application.
    #[must_use]
    pub fn new(cfg: ModelConfig) -> Self {
        let offset = if cfg.chip == Chip::Ak737x {
            Width::U8
        } else {
            Width::U16
        };
        let mut bus = CameraModel::new(BusConfig {
            offset,
            ..BusConfig::default()
        });
        match cfg.chip {
            Chip::Ak737x => bus.load(2, &[0x40]),
            Chip::Sem1215s => {
                bus.load(1, &[1]);
                bus.load(0x201, &[1]);
            }
            Chip::Lc898128 => bus.load(0xf100, &0x8000_0004_u32.to_be_bytes()),
        }
        Self {
            cfg,
            bus,
            first: 0,
            messages: Vec::new(),
            positions: Vec::new(),
            latch: None,
            pending: None,
            stuck: false,
            lost_enable: false,
            app: Application::default(),
            commands: Vec::new(),
            selector: 0,
            rom: 0x0a,
            violations: 0,
        }
    }
    /// Initial configuration.
    #[must_use]
    pub const fn config(&self) -> ModelConfig {
        self.cfg
    }
    /// Detach the target.
    pub fn vanish(&mut self) {
        self.bus.vanish();
    }
    /// Preload register bytes in wire order.
    pub fn load(&mut self, offset: u32, data: &[u8]) {
        self.bus.load(offset, data);
    }
    /// A byte in the lens or application register window.
    #[must_use]
    pub fn byte(&self, offset: u32) -> u8 {
        self.bus.byte(offset)
    }
    /// Actual I²C message boundaries, register and payload size.
    #[must_use]
    pub fn messages(&self) -> &[(u32, usize)] {
        &self.messages
    }
    /// Positions which reached the second latch.
    #[must_use]
    pub fn positions(&self) -> &[u16] {
        &self.positions
    }
    /// Indirect port writes and DSP commands, one word per message.
    #[must_use]
    pub fn commands(&self) -> &[(u32, u32)] {
        &self.commands
    }
    /// Complete accepted firmware payload.
    #[must_use]
    pub fn application(&self) -> &[u8] {
        &self.app.bytes
    }
    /// Malformed frame, unsupported write or missing completion poll.
    #[must_use]
    pub const fn violations(&self) -> usize {
        self.violations
    }

    /// Arm one target-side fault.
    pub fn inject(&mut self, fault: Fault) {
        match fault {
            Fault::Bus(f) => self.bus.inject(f),
            Fault::Stuck => self.stuck = true,
            Fault::LostEnable => self.lost_enable = true,
            Fault::Loader(code) => self.app.status = code,
            Fault::Checksum => self.app.bad_sum = true,
            Fault::Version => self.app.old_version = true,
            Fault::Rom(code) => self.rom = code,
        }
    }

    fn busy(&mut self, addr: u32, ready: u8) {
        let count = if core::mem::take(&mut self.stuck) {
            None
        } else {
            Some(self.cfg.busy_reads)
        };
        self.pending = Some(Pending { addr, ready, count });
        self.bus
            .load(addr, &[if addr == 0xf100 { 0x81 } else { 0 }]);
    }
    /// Release a pending or stuck status transition.
    pub fn complete(&mut self) {
        if let Some(p) = self.pending.take() {
            self.bus.load(p.addr, &[p.ready]);
        }
    }

    fn sample(&mut self) {
        let pointer = self.bus.pointer;
        if let Some(p) = &mut self.pending
            && p.addr == pointer
        {
            match p.count {
                Some(0) => self.complete(),
                Some(n) => p.count = Some(n - 1),
                None => {}
            }
        }
        if pointer == 0xd000 && self.selector == 0x00e0_50d4 {
            self.bus.load(pointer, &[0, 0, 0, self.rom]);
        }
    }

    fn focus(&mut self, addr: u32, b: u8) {
        match addr {
            0 | 0x204 => self.latch = Some(b),
            1 | 0x205 => {
                let Some(first) = self.latch.take() else {
                    self.violations += 1;
                    return;
                };
                if addr == 1 && b.trailing_zeros() >= 4 && self.bus.byte(2) == 0 {
                    self.positions.push(u16::from_be_bytes([first, b]) >> 4);
                } else if addr == 0x205 && b < 4 && self.bus.byte(0x201) == 2 {
                    self.positions.push(u16::from_le_bytes([first, b]));
                } else {
                    self.violations += 1;
                }
            }
            _ => self.violations += 1,
        }
    }

    fn program(&mut self, payload: &[u8]) {
        let a = &mut self.app;
        if payload.len() != a.length || a.bytes.len() + payload.len() > 32 * 1024 {
            self.violations += 1;
            return;
        }
        a.bytes.extend_from_slice(payload);
    }
    fn verify(&mut self, low: u8, high: u8) {
        let a = &mut self.app;
        let sum: u32 = a
            .bytes
            .as_chunks::<2>()
            .0
            .iter()
            .map(|p| u32::from(p[0]) + 256 * u32::from(p[1]))
            .sum();
        let check = sum as u16;
        a.verified =
            a.bytes.len() == 32 * 1024 && check == u16::from_le_bytes([low, high]) && a.status == 0;
        let status = if a.verified { 0 } else { a.status.max(1) };
        self.bus.load(0x1001, &[status]);
        self.bus
            .load(0x1002, &(check ^ u16::from(a.bad_sum)).to_le_bytes());
    }

    fn sem(&mut self, addr: u32, payload: &[u8]) {
        match (addr, payload) {
            (0, [0]) => self.busy(1, 1),
            (0x200, [n @ 0..=1]) => {
                self.busy(0x201, 1 + *n);
                if *n == 1 && core::mem::take(&mut self.lost_enable) {
                    self.bus.load(0x200, &[0]);
                }
            }
            (0x204 | 0x205, [b]) => self.focus(addr, *b),
            (0x1000, [mode @ (1 | 3 | 5 | 7)]) => {
                if self.bus.byte(1) != 1 || self.bus.byte(0x201) != 1 {
                    self.violations += 1;
                }
                self.app.bytes.clear();
                self.app.verified = false;
                self.app.length = 32 << (*mode / 2);
            }
            (0x1100, _) => self.program(payload),
            (0x1002, [low, high]) => self.verify(*low, *high),
            (0x1000, [0x80]) if self.app.verified => {
                if !self.app.old_version {
                    self.bus.load(0x1008, &self.app.bytes[0x7ff4..0x7ff8]);
                }
            }
            _ => self.violations += 1,
        }
    }
    fn dsp(&mut self, addr: u32, payload: &[u8]) {
        let Ok(bytes) = payload.try_into() else {
            self.violations += 1;
            return;
        };
        let word = u32::from_be_bytes(bytes);
        self.commands.push((addr, word));
        if self.pending.is_some() {
            self.violations += 1;
        }
        match (addr, word) {
            (0xc000, 0x00d0_1008 | 0x00e0_50d4) => self.selector = word,
            (0xd000, 0x90) if self.selector == 0x00d0_1008 => {}
            (0xf010, 0..=3)
            | (0xf011 | 0xf019 | 0xf01c, 0 | 1)
            | (0xf012, 0 | 1 | 3 | 5 | 7 | 8)
            | (0xf013, 0..=7) => self.busy(0xf100, 0x80),
            _ => self.violations += 1,
        }
    }

    fn commit(&mut self) {
        let data = &self.bus.writes()[self.first..];
        let Some(&(addr, _)) = data.first() else {
            return;
        };
        let payload: Vec<u8> = data.iter().map(|p| p.1).collect();
        self.messages.push((addr, payload.len()));
        match self.cfg.chip {
            Chip::Ak737x => match (addr, payload.as_slice()) {
                (0 | 1, [b]) => self.focus(addr, *b),
                (2, [0 | 0x40 | 0x20]) | (0x99, [0xc0]) => {}
                _ => self.violations += 1,
            },
            Chip::Sem1215s => self.sem(addr, &payload),
            Chip::Lc898128 => self.dsp(addr, &payload),
        }
    }
}
impl Target for LensModel {
    fn start(&mut self, read: bool) -> bool {
        if !read {
            self.first = self.bus.writes().len();
        }
        if !self.bus.start(read) {
            return false;
        }
        if read {
            self.sample();
        }
        true
    }
    fn write(&mut self, b: u8) -> bool {
        self.bus.write(b)
    }
    fn read(&mut self) -> u8 {
        self.bus.read()
    }
    fn stop(&mut self) {
        self.commit();
        self.first = self.bus.writes().len();
        self.bus.stop();
    }
    fn tick(&mut self, now: Instant) -> Option<Instant> {
        self.bus.tick(now)
    }
}
