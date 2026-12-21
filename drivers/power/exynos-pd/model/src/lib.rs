//! Multiple PMUCAL banks on a single simulated time base.
//! Domain acknowledgement destroys the volatile clock and SYSREG
//! state on power down. PLL stable bits come from a separate timer.
#![forbid(unsafe_code)]
use core::time::Duration;
use exynos_pd::{
    Bank, Domain, Unit,
    regs::{PLL_ENABLE, PLL_STABLE},
};
use hw::{Field, Instant, Kind, Reg, Window, time::us};
use sim::{Ctx, Device, Presence, Sim, SimMmio, Width, regfile::DwordRegs};
use smccc::{Monitor, Registers};
use std::collections::BTreeMap;
/// The model places PMU_ALIVE in the first aperture.
pub const STRIDE: usize = 0x1_0000;
/// Separate read-only CPU return state.
pub const NSCODE_BASE: usize = (Unit::ALL.len() + 1) * STRIDE;
/// Synthetic offset of an auxiliary aperture.
pub const fn base(unit: Unit) -> usize {
    (unit as usize + 1) * STRIDE
}
/// Construct a set of typed views.
pub fn banks(s: &Sim<Model>, include: impl Fn(Unit) -> bool) -> Vec<Bank<Window<SimMmio<Model>>>> {
    Unit::ALL
        .iter()
        .copied()
        .filter(|&u| include(u))
        .map(|u| Bank::new(u, Window::new(s.mmio(), base(u)), u.bytes()).unwrap())
        .collect()
}
/// Model parameters.
#[derive(Clone, Copy, Debug)]
pub struct ModelConfig {
    /// Bitmap of powered domains at attachment.
    pub on: u32,
    /// Power acknowledgement latency.
    pub power: Duration,
    /// PLL relock latency.
    pub lock: Duration,
}
impl Default for ModelConfig {
    fn default() -> Self {
        Self {
            on: 0,
            power: us(3),
            lock: us(4),
        }
    }
}
/// Fault injection controls.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Injection {
    /// Hold a domain acknowledgement indefinitely.
    Power(Domain),
    /// Hold the lock signal low in the given CMU.
    Lock(Unit),
    /// Fail the next privileged access to the selected PMU offset.
    Pmu(usize),
    /// Acknowledge the next protected write without updating its latch.
    Unlatched(usize),
    /// A protected write reaches the PMU but loses its monitor reply.
    ReplyLost(usize),
    /// The next NSCODE status sample for this CPU is unavailable.
    Status(usize),
    /// Reject the next TZPC operation with this firmware status.
    Secure(i32),
}
/// Simulated PMU, bidirectional interrupt controller and clock regions.
pub struct Model {
    cfg: ModelConfig,
    presence: Presence,
    words: BTreeMap<usize, u32>,
    deadlines: BTreeMap<usize, Instant>,
    fault: Option<Injection>,
    /// Ordered register writes for sequencing checks.
    pub writes: Vec<(usize, u32)>,
    /// Trusted context exchanges.
    pub calls: Vec<Registers>,
}
impl Default for Model {
    fn default() -> Self {
        Self::new(ModelConfig::default())
    }
}
impl Model {
    /// Configure handoff state.
    pub fn new(cfg: ModelConfig) -> Self {
        let mut m = Self {
            cfg,
            presence: Presence::new(NSCODE_BASE + 4096),
            words: BTreeMap::new(),
            deadlines: BTreeMap::new(),
            fault: None,
            writes: Vec::new(),
            calls: Vec::new(),
        };
        for &id in Domain::ALL {
            if cfg.on & (1 << id as u8) != 0 {
                m.set_pmu(id.config(), 1);
                m.set_pmu(id.status(), 1);
            }
        }
        m
    }
    /// Initial state.
    pub const fn config(&self) -> ModelConfig {
        self.cfg
    }
    /// Remove all windows and services.
    pub fn vanish(&mut self) {
        self.presence.vanish();
    }
    /// Inject one fault.
    pub const fn inject(&mut self, fault: Injection) {
        self.fault = Some(fault);
    }
    /// Let outstanding requests finish.
    pub const fn release(&mut self) {
        self.fault = None;
    }
    /// Seed an auxiliary register.
    pub fn set(&mut self, u: Unit, r: Reg<u32>, v: u32) {
        assert!(syscon::contains(u.bytes(), r));
        self.words.insert(base(u) + r.offset, v);
    }
    /// Update a PMU register from firmware.
    pub fn set_pmu(&mut self, r: Reg<u32>, v: u32) {
        assert!(syscon::contains(0x4000, r));
        self.words.insert(r.offset, v);
    }
    /// Inspect a clock or system register.
    pub fn word(&self, u: Unit, r: Reg<u32>) -> u32 {
        self.peek(base(u) + r.offset)
    }
    /// Publish the cancellation flag in firmware's NSCODE page.
    pub fn cancel(&mut self, cpu: usize, cancelled: bool) {
        assert!(cpu < 9);
        self.words
            .insert(NSCODE_BASE + 0x2c + cpu * 4, u32::from(cancelled) << 5);
    }
    /// Set an external idle indicator.
    pub fn external(&mut self, ip: usize, idle: bool) {
        assert!(ip < 8);
        self.words.insert(0x3e0 + ip * 4, u32::from(idle));
    }
    /// Latch a wake source in the two banks, filtering disabled events.
    pub fn wake(&mut self, sources: [u32; 2]) {
        for (i, bits) in sources.into_iter().enumerate() {
            let status = 0x3950 + i * 32;
            let enabled = self.peek(0x3944 + i * 32);
            self.words
                .insert(status, self.peek(status) | (bits & enabled));
        }
    }
    /// Inspect a PMU word.
    pub fn pmu(&self, r: Reg<u32>) -> u32 {
        self.peek(r.offset)
    }
    /// Model clock state loss on system sleep or a local reset.
    pub fn reset(&mut self, u: Unit) {
        self.words.retain(|&o, _| o / STRIDE != base(u) / STRIDE);
        self.deadlines
            .retain(|&o, _| o / STRIDE != base(u) / STRIDE);
    }
    fn peek(&self, o: usize) -> u32 {
        self.words.get(&o).copied().unwrap_or_default()
    }
    fn acknowledge(&mut self, o: usize) {
        if o < STRIDE {
            let id = Domain::ALL
                .iter()
                .copied()
                .find(|d| d.status().offset == o)
                .unwrap();
            if self.fault == Some(Injection::Power(id)) {
                return;
            }
            let next = self.peek(o - 4) & 1;
            self.words.insert(o, next);
            if next == 0 && id != Domain::EmbeddedG3d {
                for &u in Unit::ALL {
                    if id.uses(u) {
                        self.reset(u);
                    }
                }
            }
        } else {
            let unit = Unit::ALL[o / STRIDE - 1];
            if self.fault == Some(Injection::Lock(unit)) {
                return;
            }
            self.words.insert(o, self.peek(o) | PLL_STABLE.mask());
        }
        self.deadlines.remove(&o);
    }
    fn write(&mut self, cx: &Ctx, o: usize, mut v: u32) {
        self.writes.push((o, v));
        if o < STRIDE {
            if Domain::ALL.iter().any(|d| d.config().offset == o) {
                self.deadlines.insert(o + 4, cx.now() + self.cfg.power);
            }
        } else {
            let u = Unit::ALL[o / STRIDE - 1];
            let local = o % STRIDE;
            if u == Unit::Interrupt && local % 256 == 12 {
                self.words.insert(o - 4, self.peek(o - 4) & !v);
                return;
            }
            if matches!(
                u,
                Unit::CmuG3d | Unit::CmuTpu | Unit::CmuAur | Unit::CmuNocl0 | Unit::CmuHsi0
            ) && matches!(local, 0x10c | 0x118 | 0x18c | 0x198)
            {
                v &= !PLL_STABLE.mask();
                self.deadlines.remove(&o);
                if v & PLL_ENABLE != 0 {
                    self.deadlines.insert(o, cx.now() + self.cfg.lock);
                }
            }
        }
        self.words.insert(o, v);
    }
}
impl DwordRegs for Model {
    fn read_dword(&mut self, cx: &mut Ctx, o: usize) -> u32 {
        if let Some(Injection::Status(cpu)) = self.fault
            && cpu < 9
            && o == NSCODE_BASE + 0x2c + cpu * 4
        {
            self.release();
            return u32::MAX;
        }
        if self.deadlines.get(&o).is_some_and(|&t| t <= cx.now()) {
            self.acknowledge(o);
        }
        self.peek(o)
    }
    fn write_dword(&mut self, cx: &mut Ctx, o: usize, v: u32) {
        if o < NSCODE_BASE {
            self.write(cx, o, v);
        }
    }
}
impl Device for Model {
    fn mmio_read(&mut self, cx: &mut Ctx, o: usize, w: Width) -> u64 {
        self.presence
            .guard(o, w)
            .unwrap_or_else(|| self.read_dwords(cx, o, w))
    }
    fn mmio_write(&mut self, cx: &mut Ctx, o: usize, w: Width, v: u64) {
        if self.presence.accepts(o, w) {
            self.write_dwords(cx, o, w, v);
        }
    }
    fn irq_asserted(&self) -> bool {
        false
    }
}
/// Shared firmware monitor for the PMU and the trusted domain service.
pub struct Firmware<'a>(pub &'a Sim<Model>);
impl Monitor for Firmware<'_> {
    type Error = Kind;
    fn invoke(&mut self, registers: Registers) -> Result<Registers, Kind> {
        self.0.with_device(|model, cx| {
            if !model.presence.is_present() {
                return Err(Kind::Gone);
            }
            let mut reply = [0; 8];
            match registers {
                [0x8200_0410, 0 | 1, id, 2, 0, 0, 0, 0]
                    if (1..=u64::from(u32::MAX)).contains(&id) =>
                {
                    model.calls.push(registers);
                    if let Some(Injection::Secure(code)) = model.fault {
                        model.release();
                        reply[0] = u64::from(code.cast_unsigned());
                    }
                }
                [0x8200_0504, addr, action, a, b, 0, 0, 0] if addr & !0xfffc == 0x1546_0000 => {
                    let offset = addr as usize & 0x3fff;
                    if model.fault == Some(Injection::Pmu(offset)) {
                        model.release();
                        return Err(Kind::Device);
                    }
                    let old = model.peek(offset);
                    let v = match (action, addr & 0xc000) {
                        (1, 0) => a as u32,
                        (2, 0) => syscon::merge(old, a as u32, b as u32),
                        (1, 0x8000) if a < 32 => old & !Field::<u32>::bit(a as u32).mask(),
                        (1, 0xc000) if a < 32 => old | Field::<u32>::bit(a as u32).mask(),
                        _ => return Err(Kind::Invalid),
                    };
                    if model.fault == Some(Injection::Unlatched(offset)) {
                        model.release();
                    } else {
                        model.write(cx, offset, v);
                        if model.fault == Some(Injection::ReplyLost(offset)) {
                            model.release();
                            return Err(Kind::Device);
                        }
                    }
                }
                _ => return Err(Kind::Unsupported),
            }
            Ok(reply)
        })
    }
}
