//! Stateful image sensor on an I²C bus. The target decodes bank changes,
//! stream control, hold, native field layouts and IMX471 OTP reads.
//! Caller-triggered frames use generated samples in the requested packing.
use super::{CameraModel, Fault as BusFault, ModelConfig as CameraConfig};
use camera_ctrl::{Chip, Width};
use hw::Instant;
use i2c_model::Target;

/// Selected register family and dimensions of a fixed-mode OV02B10.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct ModelConfig {
    /// Target chip, independent of the host's selection.
    pub chip: Chip,
    /// OV02B10 output size. Other chips use register readback.
    pub fixed: (u16, u16),
}

impl ModelConfig {
    /// A full-array OV02B10 or a programmable sensor.
    pub const fn new(chip: Chip) -> Self {
        Self {
            chip,
            fixed: (1600, 1200),
        }
    }
}
/// Inject errors into one target without affecting the bus controller.
#[derive(Clone, Copy, Debug)]
pub enum Fault {
    /// Transport or byte register failure. Banked offsets carry
    /// the page number in the upper 16 bits.
    Bus(BusFault),
    /// Prevent the standby indication after stream-off.
    HoldStandby(bool),
    /// Reject early access and flag a premature stream enable.
    Reset {
        /// First permitted register transaction.
        registers: Instant,
        /// First permitted stream enable.
        stream: Instant,
    },
}
mod output;
pub use output::{Frame, Secondary, TransmitError};

/// Page-qualified byte address for preload and inspection.
pub const fn at(page: u16, address: u16) -> u32 {
    ((page as u32) << 16) | (address as u32)
}
#[derive(Clone, Copy, PartialEq, Eq)]
enum Transit {
    Idle,
    Armed,
    Observed,
}

/// Independent register and streaming model for a single image sensor.
pub struct SensorModel {
    cfg: ModelConfig,
    bus: CameraModel,
    active: Frame,
    transit: Transit,
    page: u16,
    held: bool,
    running: bool,
    busy: bool,
    refresh: bool,
    counter: u8,
    invalid: Option<&'static str>,
    now: Instant,
    registers_at: Instant,
    stream_at: Instant,
}
impl SensorModel {
    /// Create a device in standby. The ID and initial counter are
    /// populated in the normal operating bank.
    pub fn new(cfg: ModelConfig) -> Self {
        let width = match cfg.chip {
            Chip::Gc02m1b | Chip::Ov02b10 => Width::U8,
            _ => Width::U16,
        };
        let mut bus = CameraModel::new(CameraConfig {
            offset: width,
            ..CameraConfig::default()
        });
        let page = match cfg.chip {
            Chip::Imx471 => {
                bus.load(0x16, &[4, 0x71]);
                0
            }
            Chip::Imx858 | Chip::Imx858Linear => {
                bus.load(0x16, &[8, 0x58]);
                0
            }
            Chip::Ov13b10 => {
                bus.load(0x300a, &[0x56, 0x0d, 0x42]);
                bus.load(0x3811, &[15]);
                bus.load(0x3813, &[17]);
                bus.load(0x3820, &[8]);
                0
            }
            Chip::Ov02b10 => {
                bus.load(2, &[0, 0x2b]);
                0
            }
            Chip::Gc02m1b => {
                bus.load(0xf0, &[2, 0xe0]);
                0
            }
            Chip::S5kgnk => {
                bus.load(at(0x4000, 0), &[0x08, 0xef]);
                0x4000
            }
            Chip::Isocell(p) => {
                let page = p.page.unwrap_or(0);
                bus.load(at(page, 0), &p.id.to_be_bytes());
                page
            }
        };
        if matches!(cfg.chip, Chip::Imx858 | Chip::Isocell(_)) {
            bus.load(at(page, 5), &[255]);
        }
        Self {
            cfg,
            bus,
            active: Frame::default(),
            transit: Transit::Idle,
            page,
            held: false,
            running: false,
            busy: false,
            refresh: false,
            counter: 0,
            invalid: None,
            now: Instant::ZERO,
            registers_at: Instant::ZERO,
            stream_at: Instant::ZERO,
        }
    }
    /// Immutable target capabilities.
    pub const fn config(&self) -> ModelConfig {
        self.cfg
    }
    /// Fault injection, including transport faults at a page offset.
    pub fn inject(&mut self, f: Fault) {
        match f {
            Fault::Bus(f) => self.bus.inject(f),
            Fault::HoldStandby(yes) => self.busy = yes,
            Fault::Reset { registers, stream } => {
                self.registers_at = registers;
                self.stream_at = stream;
            }
        }
    }
    /// Disappear until replaced.
    pub fn vanish(&mut self) {
        self.bus.vanish();
    }
    /// Inspect the backing byte device.
    pub const fn registers(&self) -> &CameraModel {
        &self.bus
    }
    /// Set a contiguous bank range.
    pub fn load(&mut self, page: u16, start: u16, data: &[u8]) {
        self.bus.load(at(page, start), data);
    }
    /// Load IMX471 FD and single-defect banks. Pack bits individually
    /// so the model does not depend on host window or shift formulas.
    pub fn defects(&mut self, fd: &[(u16, u16)], single: &[(u16, u16)]) {
        assert!(fd.len() <= 5 && single.len() <= 299);
        self.bus.load(0x7678, &[fd.len() as u8]);
        self.bus.load(0x767a, &(single.len() as u16).to_be_bytes());
        for (base, points) in [(0x8b00, fd), (0x8b10, single)] {
            let mut data = vec![0; points.len().saturating_mul(25).div_ceil(8)];
            let mut pos = 0;
            for &(x, y) in points {
                assert!(x < 8192 && y < 4096);
                for (value, bits) in [(x, 13), (y, 12)] {
                    for i in (0..bits).rev() {
                        data[pos / 8] |= (((value >> i) & 1) as u8) << (7 - pos % 8);
                        pos += 1;
                    }
                }
            }
            self.bus.load(base, &data);
        }
    }
    /// Group update gate.
    pub const fn held(&self) -> bool {
        self.held
    }
    /// MIPI output enable.
    pub const fn streaming(&self) -> bool {
        self.running
    }
    /// Active selector.
    pub const fn page(&self) -> u16 {
        self.page
    }
    /// First observed protocol violation.
    pub const fn violation(&self) -> Option<&'static str> {
        self.invalid
    }
    /// Latch and emit one simulated frame.
    pub fn frame(&mut self) -> Option<Frame> {
        if !self.running {
            return None;
        }
        if self.transit == Transit::Armed && !self.held {
            self.transit = Transit::Observed;
        }
        self.active.counter = self.counter;
        self.frame_register(self.counter);
        self.counter = if self.counter == 254 {
            0
        } else {
            self.counter + 1
        };
        Some(self.active)
    }
    fn primary(&self) -> u16 {
        match self.cfg.chip {
            Chip::Isocell(p) => p.page.unwrap_or(0),
            Chip::S5kgnk => 0x4000,
            _ => 0,
        }
    }
    fn frame_register(&mut self, count: u8) {
        if matches!(self.cfg.chip, Chip::Imx858 | Chip::Isocell(_)) {
            self.bus.load(at(self.primary(), 5), &[count]);
        }
    }
    fn latch(&mut self) {
        let get = |p, r| self.bus.byte(at(p, r));
        let pair = |p, r| u16::from_be_bytes([get(p, r), get(p, r + 1)]);
        let mut f = Frame::default();
        match self.cfg.chip {
            Chip::Imx471 | Chip::Imx858 | Chip::Imx858Linear | Chip::Isocell(_) | Chip::S5kgnk => {
                let p = self.primary();
                f.width = pair(p, 0x34c);
                f.height = pair(p, 0x34e);
                f.lines = pair(p, 0x340);
                f.coarse = pair(p, 0x202);
                f.analog = pair(p, 0x204);
                if !matches!(self.cfg.chip, Chip::S5kgnk | Chip::Imx858Linear) {
                    f.digital = pair(p, 0x20e);
                }
                if self.cfg.chip == Chip::Imx858 {
                    f.shift = get(p, 0x3160) & 7;
                    f.auto_extend = get(p, 0x0350) & 1 != 0;
                    if get(p, 0x3190) & 1 != 0 {
                        f.secondary = Some(Secondary {
                            coarse: pair(p, 0x224),
                            analog: pair(p, 0x216),
                            digital: pair(p, 0x218),
                        });
                    }
                }
                if self.cfg.chip != Chip::S5kgnk {
                    f.orientation = get(p, 0x101) & 3;
                    let pattern = if self.cfg.chip == Chip::Imx471 {
                        0x600
                    } else {
                        0x601
                    };
                    f.pattern = get(p, pattern);
                }
            }
            Chip::Ov13b10 => {
                f.width = pair(0, 0x3808);
                f.height = pair(0, 0x380a);
                f.lines = pair(0, 0x380e);
                f.coarse = pair(0, 0x3501);
                f.analog = pair(0, 0x3508);
                f.digital = ((pair(0, 0x350a) & 0x3ff) << 2) | u16::from(get(0, 0x350c) >> 6);
                let bits = get(0, 0x3820);
                f.orientation = u8::from(bits & 8 == 0) | (u8::from(bits & 0x30 == 0x30) << 1);
                let mode = get(0, 0x5080);
                f.pattern = if mode & 128 != 0 {
                    1 + ((mode >> 2) & 3)
                } else {
                    0
                };
            }
            Chip::Ov02b10 => {
                (f.width, f.height) = self.cfg.fixed;
                f.lines = (pair(1, 0x14) & 0x7fff) + 1220;
                f.coarse = pair(1, 0x0e);
                f.analog = u16::from(get(1, 0x22));
                f.orientation = get(1, 0x12) & 3;
            }
            Chip::Gc02m1b => {
                f.width = pair(1, 0x97);
                f.height = pair(1, 0x95);
                f.lines = pair(0, 0x41) & 0x3fff;
                f.coarse = pair(0, 3) & 0x3fff;
                f.analog = u16::from(get(0, 0xb6));
                f.digital = pair(0, 0xb1) & 0x3fff;
                f.orientation = get(0, 0x17) & 3;
                f.pattern = get(1, 0x8c) & 1;
            }
        }
        // Some single-exposure profiles have no group latch. Validate
        // the margin after each bus transfer while streaming.
        let margin = match self.cfg.chip {
            Chip::Gc02m1b | Chip::S5kgnk => 16,
            Chip::Imx858Linear => 48,
            _ => 0,
        };
        if self.running
            && margin != 0
            && (f.coarse < 4 || u32::from(f.coarse) + margin > u32::from(f.lines))
        {
            self.invalid
                .get_or_insert("shutter out of range between writes");
        }
        if self.running
            && (f.width == 0
                || f.height == 0
                || f.height > f.lines
                || (!f.auto_extend && f.coarse >= f.lines))
        {
            self.invalid.get_or_insert("invalid live frame");
        }
        if self.running
            && match self.cfg.chip {
                Chip::S5kgnk => !(32..=1024).contains(&f.analog),
                Chip::Imx858Linear => f.analog > 960,
                _ => false,
            }
        {
            self.invalid.get_or_insert("analogue gain out of range");
        }
        if self.running && self.cfg.chip == Chip::Imx858 {
            if let Some(s) = f.secondary {
                if f.shift != 0
                    || s.coarse == 0
                    || s.coarse > f.coarse
                    || (s.coarse | f.coarse | f.lines) & 3 != 0
                    || u32::from(s.coarse) + u32::from(f.coarse) + 96 > u32::from(f.lines)
                {
                    self.invalid.get_or_insert("invalid staggered frame");
                }
            } else if f.shift != 0 && (!f.auto_extend || f.coarse > 0xfffc - 48) {
                self.invalid.get_or_insert("invalid long exposure");
            }
        }
        self.active = f;
    }
    fn select_register(&self, pointer: u32) -> bool {
        match self.cfg.chip {
            Chip::Gc02m1b => pointer == 0xfe,
            Chip::Ov02b10 => pointer == 0xfd,
            Chip::S5kgnk => pointer == 0xfcfc,
            Chip::Isocell(p) => p.page.is_some() && pointer == 0xfcfc,
            _ => false,
        }
    }
    fn transit(&mut self, address: u32, value: u8) {
        match (address, value) {
            (0x3010, 2) if self.running && self.held && self.transit == Transit::Idle => {
                self.transit = Transit::Armed;
            }
            (0x3010, 0)
                if !self.running
                    || (self.transit == Transit::Observed && self.bus.byte(0x3056) == 0) =>
            {
                self.transit = Transit::Idle;
            }
            (0x3010, _) => {
                self.invalid.get_or_insert("invalid fast-mode transition");
            }
            (0x3056, 1) if self.transit != Transit::Armed || !self.held => {
                self.invalid.get_or_insert("pre-shutter outside fast hold");
            }
            (0x3058, v) if v > 7 => {
                self.invalid.get_or_insert("pre-shutter overflow");
            }
            _ => {}
        }
    }
    fn written(&mut self, address: u32) {
        let value = self.bus.byte(address);
        if self.cfg.chip == Chip::Imx858 {
            self.transit(address, value);
        }
        let primary = self.primary();
        let enable = match self.cfg.chip {
            Chip::Gc02m1b if address == 0xfe => {
                self.page = u16::from(value);
                return;
            }
            Chip::Ov02b10 if address == 0xfd => {
                self.page = u16::from(value);
                return;
            }
            _ if address == 0xfcfd && self.select_register(0xfcfc) => {
                self.page = u16::from_be_bytes([self.bus.byte(0xfcfc), value]);
                return;
            }
            Chip::Ov02b10 => {
                if address == at(1, 0xfe) && value == 2 || address == at(1, 1) && value == 1 {
                    self.refresh = true;
                }
                (address == at(3, 0xc2)).then_some(value & 1 != 0)
            }
            Chip::Gc02m1b => (address == 0x3e).then_some(value == 0x90),
            Chip::S5kgnk => {
                // Decode mode select only when the low byte arrives.
                if address != at(0x4000, 0x0101) {
                    return;
                }
                let high = self.bus.byte(at(0x4000, 0x0100));
                match (high, value) {
                    (0, 0) => Some(false),
                    (1, 0) => Some(true),
                    _ => {
                        self.invalid.get_or_insert("invalid mode-select word");
                        None
                    }
                }
            }
            _ => {
                if address == at(primary, 0x0104) {
                    self.held = value & 1 != 0;
                }
                (address == at(primary, 0x0100)).then_some(value & 1 != 0)
            }
        };
        if let Some(on) = enable {
            if on && self.now < self.stream_at {
                self.invalid.get_or_insert("stream before ready");
                return;
            }
            if self.held {
                self.invalid.get_or_insert("stream changed under hold");
            }
            self.running = on;
            self.counter = 0;
            self.refresh = true;
            if on {
                self.frame_register(0);
            } else if !self.busy {
                self.frame_register(255);
            }
        }
    }
}
impl Target for SensorModel {
    fn start(&mut self, read: bool) -> bool {
        if self.now < self.registers_at {
            self.invalid.get_or_insert("register access before ready");
            return false;
        }
        self.bus.start(read)
    }
    fn write(&mut self, data: u8) -> bool {
        let remaining = self.bus.remaining;
        let addr = self.bus.pointer;
        if !self.bus.write(data) {
            return false;
        }
        if remaining == 1 && !self.select_register(self.bus.pointer) {
            self.bus.pointer |= u32::from(self.page) << 16;
        } else if remaining == 0 {
            self.written(addr);
        }
        true
    }
    fn read(&mut self) -> u8 {
        self.bus.read()
    }
    fn stop(&mut self) {
        self.bus.stop();
        if !self.held && (self.cfg.chip != Chip::Ov02b10 || self.refresh) {
            self.latch();
        }
        self.refresh = false;
    }
    fn tick(&mut self, now: Instant) -> Option<Instant> {
        self.now = now;
        self.bus.tick(now)
    }
}
