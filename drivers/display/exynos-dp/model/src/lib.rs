//! Executable Exynos SST link and DisplayPort receiver.
//!
//! The register side implements clock, reset, AUX, long-hop and FIFO
//! handshakes. Raster totals and the programmed pixel clock drive a
//! coalescing VSYNC interrupt on each leading edge. The receiver independently interprets native DPCD and
//! E-DDC traffic. [`resources`] supplies the external PHY and power side.
#![forbid(unsafe_code)]
mod pcm;
mod sink;
use core::time::Duration;
use dp::{Drive, Lanes, Link, Rate, alt::Pin};
use exynos_dp::{Events, Request, regs as r};
use hw::{Instant, Reg, time::us};
use sim::{Ctx, Device, Presence, Sim, Width, regfile::DwordRegs};
pub use sink::{Receiver, Transaction, display};

/// Size of the modeled aperture.
pub const SIZE: usize = 0x6000;

/// Synthetic clock timings and receiver parameters.
#[derive(Debug, Clone, Copy)]
pub struct ModelConfig {
    /// LINK implementation ID.
    pub version: u32,
    /// Sink limits.
    pub link: Link,
    /// Minimum voltage swing for CR.
    pub swing: u8,
    /// Minimum pre-emphasis for EQ.
    pub pre: u8,
    /// PHY lock latency.
    pub lock: Duration,
    /// AUX turnaround time.
    pub aux: Duration,
    /// Long-hop power-up latency.
    pub longhop: Duration,
}
impl Default for ModelConfig {
    fn default() -> Self {
        Self {
            version: 0x0102_0001,
            link: Link {
                rate: Rate::Hbr3,
                lanes: Lanes::Four,
                spread: true,
                enhanced: true,
                fec: true,
            },
            swing: 1,
            pre: 1,
            lock: us(12),
            aux: us(12),
            longhop: us(12),
        }
    }
}
/// Injected faults. Timing faults persist until [`LinkModel::clear`].
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum Fault {
    /// Refuse one matching provider request.
    Refuse(Request),
    /// Ignore one matching register write.
    Drop(usize),
    /// Hold reset.
    Reset,
    /// Suppress PLL lock.
    Lock,
    /// Suppress the stream power acknowledgement.
    LongHop,
    /// Suppress transaction completion.
    Stuck,
    /// Queue a status nibble for the next AUX command.
    Reply(u8),
    /// Reject all accesses starting at this DPCD offset.
    Nak(u32),
    /// Maximum bit rate for CR.
    ClockRate(Rate),
    /// Maximum bit rate for EQ.
    Equalization(Rate),
    /// Maximum lane count for CR.
    LaneLimit(u8),
    /// Lose recovered clocks at EQ.
    LoseClock,
    /// Legacy sink without a DDC segment pointer.
    NoSegment,
    /// Receiver fails to latch FEC enable.
    NoFec,
}
/// Controller register state and one attached receiver.
pub struct LinkModel {
    cfg: ModelConfig,
    presence: Presence,
    regs: Vec<u32>,
    powered: bool,
    reserved: Option<Pin>,
    phy: Option<Link>,
    levels: [Drive; 4],
    requests: Vec<Request>,
    sink: Receiver,
    lock: Option<Instant>,
    longhop: Option<Instant>,
    aux: Option<Instant>,
    origin: Option<Instant>,
    vsync: Option<Instant>,
    pcm: Option<pcm::Fifo>,
    refuse: Option<Request>,
    drop_write: Option<usize>,
    faults: Vec<Fault>,
    errors: Vec<&'static str>,
}
impl LinkModel {
    /// Create a powered-off source and pre-attached sink.
    #[must_use]
    pub fn new(cfg: ModelConfig) -> Self {
        let mut device = Self {
            cfg,
            presence: Presence::new(SIZE),
            regs: vec![0; SIZE / 4],
            powered: false,
            reserved: None,
            phy: None,
            levels: [Drive::ZERO; 4],
            requests: vec![],
            sink: Receiver::new(cfg),
            lock: None,
            longhop: None,
            aux: None,
            origin: None,
            vsync: None,
            pcm: None,
            refuse: None,
            drop_write: None,
            faults: vec![],
            errors: vec![],
        };
        device.reset();
        device
    }
    fn reset(&mut self) {
        self.regs.fill(0);
        self.set(r::VERSION, self.cfg.version);
        self.aux = None;
        self.longhop = None;
        self.lock = None;
        self.origin = None;
        self.vsync = None;
        if let Some(pcm) = self.pcm.as_mut() {
            pcm.clear();
        }
    }
    /// Current model configuration.
    #[must_use]
    pub const fn config(&self) -> ModelConfig {
        self.cfg
    }
    /// Observe the sink.
    #[must_use]
    pub const fn sink(&self) -> &Receiver {
        &self.sink
    }
    /// Change downstream state or EDID.
    pub const fn sink_mut(&mut self) -> &mut Receiver {
        &mut self.sink
    }
    /// Read a current register without triggering effects.
    #[must_use]
    pub fn get<T>(&self, reg: Reg<T>) -> u32 {
        self.regs[reg.offset / 4]
    }
    /// Override a reset value.
    pub fn set<T>(&mut self, reg: Reg<T>, v: u32) {
        self.regs[reg.offset / 4] = v;
    }
    /// Record a fault.
    pub fn inject(&mut self, f: Fault) {
        match f {
            Fault::Refuse(r) => self.refuse = Some(r),
            Fault::Drop(offset) => self.drop_write = Some(offset),
            Fault::Reset | Fault::Lock | Fault::LongHop | Fault::Stuck => self.faults.push(f),
            _ => self.sink.inject(f),
        }
    }
    /// Clear fault injection while preserving programmed state.
    pub fn clear(&mut self) {
        self.refuse = None;
        self.drop_write = None;
        self.faults.clear();
        self.sink.clear(self.cfg);
    }
    /// Permanently remove the register mapping.
    pub fn vanish(&mut self) {
        self.presence.vanish();
    }
    /// Any link or resource sequencing violations.
    #[must_use]
    pub fn violations(&self) -> &[&'static str] {
        &self.errors
    }
    /// Accepted external requests.
    #[must_use]
    pub fn requests(&self) -> &[Request] {
        &self.requests
    }
    /// Clock and PHY votes.
    #[must_use]
    pub const fn held(&self) -> (bool, Option<Pin>) {
        (self.powered, self.reserved)
    }
    /// Latch local interrupt events.
    pub fn raise(&mut self, e: Events) {
        self.set(r::IRQ_STATUS, self.get(r::IRQ_STATUS) | e.common);
        self.set(r::VIDEO_IRQ, self.get(r::VIDEO_IRQ) | e.video);
        self.set(r::AUDIO_IRQ, self.get(r::AUDIO_IRQ) | e.audio);
        if e.pcs {
            self.set(r::IRQ_REQUEST, 64);
        }
    }
    fn irq(&self) -> u32 {
        let common = self.get(r::IRQ_STATUS) & self.get(r::IRQ_MASK);
        let stream = (self.get(r::VIDEO_IRQ) & self.get(r::VIDEO_MASK))
            | (self.get(r::AUDIO_IRQ) & self.get(r::AUDIO_MASK));
        self.get(r::IRQ_REQUEST) & 64 | u32::from(common != 0) | (u32::from(stream != 0) << 1)
    }
    /// Apply a power, PHY or driver-level request. Also useful when
    /// connecting a concrete PHY model to these link registers.
    pub fn resource(&mut self, now: Instant, req: Request) -> bool {
        if self.refuse == Some(req) {
            self.refuse = None;
            return false;
        }
        let tx = self.get(r::CLOCK) & 0x30 != 0;
        let valid = match req {
            Request::Power(on) => {
                let ok = self.reserved.is_none();
                self.powered = on;
                ok
            }
            Request::Reserve(pin, on) => {
                let ok = self.powered
                    && if on {
                        self.reserved.is_none_or(|p| p == pin)
                    } else {
                        self.reserved.is_none_or(|p| p == pin)
                            && (!tx || !self.presence.is_present())
                    };
                self.reserved = on.then_some(pin);
                if !on {
                    self.phy = None;
                }
                ok
            }
            Request::Configure(link) => {
                let ok =
                    !tx && self.powered && self.reserved.is_some_and(|p| p.lanes() >= link.lanes);
                self.phy = Some(link);
                self.lock = Some(now + self.cfg.lock);
                self.set(r::PLL, 0);
                ok
            }
            Request::Activate => {
                let mask = self.reserved.map_or(0, |p| u32::from(p.lanes().mask()));
                tx && self.phy.is_some()
                    && self.powered
                    && self.get(r::PCS_DATAPATH) & 0xf_0f0f == mask * 0x101
            }
            Request::Drive(d) => {
                self.levels = d;
                tx && self.phy.is_some() && self.powered
            }
        };
        if !valid {
            self.errors.push("external ownership or clock handoff");
        }
        self.requests.push(req);
        true
    }
    fn finish(&mut self) {
        let raw = self.get(r::AUX_REQUEST);
        let command = (raw >> 28).to_le_bytes()[0];
        let address = (raw >> 8) & 0xf_ffff;
        let n = if self.get(r::AUX_ADDRESS_ONLY) & 1 == 0 {
            usize::from((raw & 63).to_le_bytes()[0]) + 1
        } else {
            0
        };
        if n > 16
            || self.get(r::AUX_COMMAND) & 256 == 0
            || self.get(r::AUX_CONTROL) & 0x3700 != 0x3000
        {
            self.errors.push("invalid AUX transaction");
        }
        let mut data = vec![0; n.min(16)];
        if command & 1 == 0 {
            for (i, b) in data.iter_mut().enumerate() {
                *b = self.get(r::AUX_TX.at(i / 4, 4)).to_le_bytes()[i % 4];
            }
        }
        let pcs = self.get(r::PCS);
        let result = self.sink.transfer(
            Transaction {
                command,
                address,
                data,
                status: 0,
            },
            self.phy,
            self.levels,
            pcs,
            &mut self.errors,
        );
        for (i, chunk) in result.data.chunks(4).enumerate() {
            let mut bytes = [0; 4];
            bytes[..chunk.len()].copy_from_slice(chunk);
            self.set(r::AUX_RX.at(i, 4), u32::from_le_bytes(bytes));
        }
        self.set(r::AUX_START, 0);
        self.set(
            r::AUX_MONITOR,
            (u32::from(result.status) << 8) | (u32::try_from(n).unwrap_or(0) << 24),
        );
        self.set(r::AUX_ERROR, 0);
        self.aux = None;
    }
    fn advance(&mut self, now: Instant) {
        self.pcm_update(now);
        if self.lock.is_some_and(|t| t <= now) && !self.faults.contains(&Fault::Lock) {
            self.set(r::PLL, 16);
            self.lock = None;
        }
        if self.longhop.is_some_and(|t| t <= now) && !self.faults.contains(&Fault::LongHop) {
            self.set(r::FUNCTION, self.get(r::FUNCTION) | 32);
            self.longhop = None;
        }
        if self.aux.is_some_and(|t| t <= now) && !self.faults.contains(&Fault::Stuck) {
            self.finish();
        }
    }
    // Keep fractional frame times over long runs. One pixel represents
    // 1,000,000 ns·kHz. A delayed W1C rearms the first future edge.
    fn next_sync(&self, now: Instant) -> Option<Instant> {
        let start = self.origin?;
        let clock = u128::from(self.get(r::MVID));
        let line = u128::from(self.get(r::HTOTAL)) * 1_000_000;
        let lines = u128::from(self.get(r::VTOTAL));
        let sync = u128::from(self.get(r::VACTIVE)) + u128::from(self.get(r::VFRONT));
        if line == 0 || clock == 0 || sync == 0 || sync >= lines {
            return None;
        }
        let elapsed = (now - start).as_nanos() * clock;
        let first = line * sync;
        let period = line * lines;
        let next = if elapsed < first {
            first
        } else {
            elapsed + period - (elapsed - first) % period
        };
        let absolute = u128::from(start.as_nanos()) + next.div_ceil(clock);
        u64::try_from(absolute).ok().map(Instant::from_nanos)
    }

    fn check(&mut self, offset: usize, v: u32) {
        if offset == r::CLOCK.offset && v & 0x30 != 0 && self.get(r::PLL) & 16 == 0 {
            self.errors.push("TX clock before PLL lock");
        }
        if offset == r::VIDEO_ENABLE.offset
            && v & 1 != 0
            && (self.get(r::FUNCTION) & 0x31 != 0x31
                || self.get(r::VIDEO_TIMING) & 1 == 0
                || self.get(r::MVID) == 0
                || self.get(r::INFO_SEND) & 4 == 0)
        {
            self.errors.push("video before timing or power");
        }
        if offset == r::AUDIO_ENABLE.offset
            && v & 1 != 0
            && (self.get(r::FUNCTION) & 6 != 6
                || self.get(r::VIDEO_ENABLE) & 1 == 0
                || self.get(r::MAUD) == 0)
        {
            self.errors.push("audio before stream");
        }
        if offset == r::AUDIO_CONTROL.offset
            && v & (1 << 30) != 0
            && (self.get(r::AUDIO_ENABLE) & 1 == 0 || self.get(r::AUDIO_TIMING) & 1 == 0)
        {
            self.errors.push("DMA before audio");
        }
    }
}

impl DwordRegs for LinkModel {
    fn read_dword(&mut self, cx: &mut Ctx, offset: usize) -> u32 {
        self.advance(cx.now());
        if ![r::RESET.offset, r::VERSION.offset].contains(&offset) && self.get(r::RESET) & 1 != 0 {
            self.errors.push("register read during reset");
        }
        if offset == r::IRQ_REQUEST.offset {
            return self.irq();
        }
        self.regs[offset / 4]
    }
    fn write_dword(&mut self, cx: &mut Ctx, offset: usize, v: u32) {
        if self.drop_write == Some(offset) {
            self.drop_write = None;
            return;
        }
        let now = cx.now();
        self.advance(now);
        self.check(offset, v);
        if offset != r::RESET.offset && self.get(r::RESET) & 1 != 0 {
            self.errors.push("register write during reset");
        }
        let old = self.regs[offset / 4];
        let mut value = v;
        if offset == r::RESET.offset {
            if v & 1 != 0 {
                self.reset();
            }
            if self.faults.contains(&Fault::Reset) {
                value = 1;
            }
        } else if offset == r::AUX_START.offset && v & 1 != 0 {
            if self.aux.is_some()
                || self.get(r::SW_ENABLE) & 1 == 0
                || self.get(r::COMMON_FUNCTION) & 3 != 3
            {
                self.errors.push("AUX unavailable");
            }
            self.aux = Some(now + self.cfg.aux);
        } else if offset == r::AUX_CLEAR.offset {
            value = 0;
            for i in 0..4 {
                self.set(r::AUX_TX.at(i, 4), 0);
                self.set(r::AUX_RX.at(i, 4), 0);
            }
        } else if offset == r::FUNCTION.offset {
            value = (v & !32) | (old & 32);
            if v & 16 == 0 {
                self.longhop = None;
                value &= !32;
            } else if old & 16 == 0 {
                self.longhop = Some(now + self.cfg.longhop);
            }
        } else if [
            r::IRQ_STATUS.offset,
            r::VIDEO_IRQ.offset,
            r::AUDIO_IRQ.offset,
        ]
        .contains(&offset)
        {
            value = old & !v;
        } else if offset == r::FIFO.offset || offset == r::INFO_UPDATE.offset {
            value = 0;
        }
        self.regs[offset / 4] = value;
        if self.pcm.is_some() {
            self.pcm_control(cx, offset, v);
        }
        if offset == r::VIDEO_ENABLE.offset && (old ^ value) & 1 != 0 {
            self.origin = (value & 1 != 0).then_some(now);
        }
        if offset == r::VIDEO_ENABLE.offset || offset == r::VIDEO_IRQ.offset {
            self.vsync = if self.get(r::VIDEO_IRQ) & 128 == 0 {
                self.next_sync(now)
            } else {
                None
            };
            if let Some(when) = self.vsync {
                cx.wake_at(when);
            }
        }
    }
}
impl Device for LinkModel {
    fn mmio_read(&mut self, cx: &mut Ctx, offset: usize, width: Width) -> u64 {
        if let Some(v) = self.presence.guard(offset, width) {
            return v;
        }
        if !self.powered {
            return width.mask();
        }
        self.read_dwords(cx, offset, width)
    }
    fn mmio_write(&mut self, cx: &mut Ctx, offset: usize, width: Width, value: u64) {
        if self.powered && self.presence.accepts(offset, width) {
            self.write_dwords(cx, offset, width, value);
        }
    }
    fn tick(&mut self, cx: &mut Ctx) -> Option<Instant> {
        if !self.powered || !self.presence.is_present() {
            return None;
        }
        if self.vsync.is_some_and(|t| t <= cx.now()) {
            self.vsync = None;
            self.set(r::VIDEO_IRQ, self.get(r::VIDEO_IRQ) | 128);
        }
        self.pcm_update(cx.now());
        self.vsync.into_iter().chain(self.pcm_deadline()).min()
    }
    fn irq_asserted(&self) -> bool {
        self.powered && self.presence.is_present() && self.irq() != 0
    }
}
/// Provider callback connected to the simulated clock.
pub fn resources(s: &Sim<LinkModel>) -> impl AsyncFnMut(Request) -> bool {
    async move |req| s.with_device(|m, c| m.resource(c.now(), req))
}
