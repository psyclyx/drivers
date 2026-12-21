//! Independent BCM service behind the modeled DBGC mailbox.
#![forbid(unsafe_code)]
use exynos_bcm::{
    Mode, NAME, WORDS,
    dump::{ACCUMULATOR, HEADER, INTERVAL},
};
use exynos_dbgc::Plugin;
use exynos_dbgc_model::{Firmware, ModelConfig as MailConfig, Service};
use hw::BusAddr;
use sim::Ctx;
/// BCM channel request.
pub const BCM: Plugin = Plugin {
    name: NAME,
    words: WORDS as u8,
};
/// Firmware topology.
#[derive(Clone, Copy, Debug)]
pub struct ModelConfig {
    /// Population of IP counters.
    pub monitors: u8,
    /// PPMU version field.
    pub version: u32,
}
impl Default for ModelConfig {
    fn default() -> Self {
        Self {
            monitors: 4,
            version: 0x0003_1200,
        }
    }
}
/// Service-side fault.
#[derive(Clone, Copy, Debug)]
pub enum Injection {
    /// Reject the next request without applying it.
    Status(u8),
    /// Reject the next control for a given event.
    Control(u8),
    /// Mismatched IP ID in an accumulator row.
    Row(u8),
    /// Corrupt the echoed selector.
    Selector,
}
#[derive(Default)]
struct Monitor {
    fields: [[u32; 4]; 13],
    active: bool,
    data: [u64; 10],
}
/// Counter service. Measurements are supplied as deltas by the test.
pub struct Model {
    cfg: ModelConfig,
    ip: Vec<Monitor>,
    inject: Option<Injection>,
    area: Option<(BusAddr, usize)>,
    cycle: u32,
    cursor: usize,
    /// Firmware operating mode.
    pub mode: Mode,
    /// Programmed period.
    pub period: u32,
    /// Currently running.
    pub running: bool,
    /// Paused by system power management.
    pub suspended: bool,
    /// Domain synchronization bitmap.
    pub domains: u32,
}
/// Build a complete monitor transport.
#[must_use]
pub fn firmware(cfg: ModelConfig) -> Firmware<Model> {
    Firmware::new(
        MailConfig {
            plugins: vec![BCM],
            ..MailConfig::default()
        },
        Model::new(cfg),
    )
}
impl Model {
    /// All monitors initially disabled.
    #[must_use]
    pub fn new(cfg: ModelConfig) -> Self {
        assert!((1..=128).contains(&cfg.monitors));
        Self {
            cfg,
            ip: (0..cfg.monitors).map(|_| Monitor::default()).collect(),
            inject: None,
            area: None,
            cycle: 0,
            cursor: 0,
            mode: Mode::Interval,
            period: 1000,
            running: false,
            suspended: false,
            domains: 0,
        }
    }
    /// Firmware geometry.
    #[must_use]
    pub const fn config(&self) -> ModelConfig {
        self.cfg
    }
    /// Inject one fault.
    pub fn inject(&mut self, fault: Injection) {
        self.inject = Some(fault);
    }
    /// Observe clock and event inputs for one active IP.
    pub fn add(&mut self, ip: u8, time: u64, cycles: u64, events: [u64; 8]) {
        let slot = &mut self.ip[usize::from(ip)];
        if !self.running || self.suspended || !slot.active {
            return;
        }
        slot.data[0] = slot.data[0].wrapping_add(time);
        slot.data[1] = slot.data[1].wrapping_add(cycles);
        for (i, n) in events.into_iter().enumerate() {
            let event = (slot.fields[1][1 + i / 4] >> ((i % 4) * 8)) & 255;
            if event == 255 {
                continue;
            }
            let count = &mut slot.data[i + 2];
            *count = if slot.fields[8][3] & (1 << i) == 0 {
                count.wrapping_add(n)
            } else {
                n.max(*count)
            };
        }
    }
    /// Capture a programmed interval into the circular memory region.
    pub fn sample(&mut self, cx: &mut Ctx) {
        if self.running && !self.suspended && self.mode != Mode::Accumulator {
            self.dump(cx);
            if self.mode == Mode::Once {
                self.running = false;
            }
        }
    }
    fn dump(&mut self, cx: &mut Ctx) {
        let (base, bytes) = self.area.unwrap();
        let wide = self.mode == Mode::Accumulator;
        let width = if wide { ACCUMULATOR } else { INTERVAL };
        self.cycle = self.cycle.wrapping_add(1);
        for (index, ip) in self.ip.iter_mut().enumerate() {
            if !wide && !ip.active {
                continue;
            }
            let row = if wide { index } else { self.cursor };
            let addr = base.offset((HEADER + row * width) as u64);
            let mut id = index as u32;
            if let Some(Injection::Row(n)) = self.inject
                && index == usize::from(n)
            {
                id ^= 1;
                self.inject = None;
            }
            let preset = (ip.fields[1][0] >> 6) & 7;
            cx.write_u32_le(addr, (u32::from(ip.active) << 31) | (preset << 16) | id);
            cx.write_u32_le(addr.offset(4), self.cycle);
            for (i, &v) in ip.data.iter().enumerate() {
                if wide {
                    cx.write_u64_le(addr.offset(8 + i as u64 * 8), v);
                } else {
                    cx.write_u32_le(addr.offset(8 + i as u64 * 4), v as u32);
                }
            }
            if !wide {
                ip.data.fill(0);
                self.cursor = (row + 1) % ((bytes - HEADER) / width);
            }
        }
    }
    fn per_ip(&mut self, frame: &mut [u32], field: usize, set: bool) -> bool {
        let index = ((frame[1] >> 10) & 0x7f) as usize;
        let all = frame[1] & (1 << 9) != 0;
        if index >= self.ip.len() || all && !set {
            return false;
        }
        let canonical = field.max(1);
        if set {
            if self.running && matches!(field, 6 | 7) {
                return false;
            }
            let values = [frame[1] & 0x1c0, frame[2], frame[3], frame[4]];
            for (i, slot) in self.ip.iter_mut().enumerate() {
                if all || i == index {
                    slot.fields[canonical] = values;
                    if field == 3 {
                        slot.active = values[0] & 128 != 0;
                    }
                }
            }
        } else {
            let values = self.ip[index].fields[canonical];
            frame[1] |= values[0];
            frame[2..].copy_from_slice(&values[1..]);
        }
        true
    }
    fn event(&mut self, cx: &mut Ctx, frame: &mut [u32]) -> bool {
        let field = (frame[1] & 31) as usize;
        let set = frame[1] & 32 != 0;
        let flag = frame[1] & 128 != 0;
        match (field, set) {
            (0 | 1 | 3 | 6 | 7 | 8 | 12, _) => return self.per_ip(frame, field, set),
            (2, true) => {
                if flag {
                    let Some((_, bytes)) = self.area else {
                        return false;
                    };
                    if bytes < HEADER + exynos_bcm::dump::stride(self.mode) * self.ip.len() {
                        return false;
                    }
                    self.cycle = 0;
                    self.cursor = 0;
                    for ip in &mut self.ip {
                        ip.data.fill(0);
                    }
                } else if let Some((addr, _)) = self.area {
                    cx.write_u64_le(addr, u64::from(frame[2]) | (u64::from(frame[3]) << 32));
                }
                self.running = flag;
            }
            (2, false) => frame[1] |= u32::from(self.running) << 7,
            (4, true) if !self.running && (100..=1_000_000).contains(&frame[2]) => {
                self.period = frame[2];
            }
            (4, false) => frame[2] = self.period,
            (5, true) if !self.running => {
                let Some(mode) = Mode::parse((frame[1] >> 7) & 7) else {
                    return false;
                };
                self.mode = mode;
            }
            (5, false) => frame[1] |= (self.mode as u32) << 7,
            (9, true) => self.suspended = flag,
            (9, false) => frame[1] |= u32::from(self.suspended) << 7,
            (10, true) if !self.running && frame[2] != 0 => {
                self.area = Some((BusAddr(u64::from(frame[2])), frame[3] as usize));
            }
            (11, true) if self.mode == Mode::Accumulator && self.area.is_some() => self.dump(cx),
            _ => return false,
        }
        true
    }
}
impl Service for Model {
    fn execute(&mut self, cx: &mut Ctx, plugin: Plugin, frame: &mut [u32]) -> bool {
        if plugin != BCM || frame.len() != WORDS {
            return false;
        }
        if let Some(Injection::Status(s)) = self.inject {
            frame[0] |= u32::from(s & 7) << 13;
            self.inject = None;
            return true;
        }
        if let Some(Injection::Control(id)) = self.inject
            && frame[0] == 0
            && frame[1] & 31 == u32::from(id)
        {
            frame[0] |= 2 << 13;
            self.inject = None;
            return true;
        }
        let ok = match frame[0] {
            0 => self.event(cx, frame),
            1 => {
                let bit = 1 << (frame[1] & 31);
                self.domains = (self.domains & !bit) | if frame[1] & 64 != 0 { bit } else { 0 };
                true
            }
            3 if frame[1] < u32::from(self.cfg.monitors) => {
                frame[1] = self.cfg.version;
                true
            }
            _ => false,
        };
        if !ok {
            frame[0] |= 1 << 13;
        }
        if matches!(self.inject, Some(Injection::Selector)) {
            frame[1] ^= 1;
            self.inject = None;
        }
        true
    }
}
