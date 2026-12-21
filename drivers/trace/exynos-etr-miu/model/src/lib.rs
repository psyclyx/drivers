//! MIU register model with a latched descriptor ROM, a trace peer
//! and a bulk endpoint provider. Device addresses stay in separate buses.
#![forbid(unsafe_code)]
use exynos_etr_miu::{
    Link, Request, Resource,
    regs::{DRAIN, ETR_DESC_ROM_RD, ETR_MEM_CTRL_RD, ETR_MIU_ON, IDLE},
    wire::{DATA_TRB_CTRL, LINK_TRB_CTRL, TRANSFER},
};
use hw::{BusAddr, Segment};
use sim::{Ctx, Device, Presence, Sim, Width, regfile::DwordRegs};

/// Hardware behavior.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct ModelConfig {
    /// Pulses needed to empty the initial trace FIFO.
    pub drain_pulses: u32,
}

impl Default for ModelConfig {
    fn default() -> Self {
        Self { drain_pulses: 2 }
    }
}
/// Model fault and occupancy controls.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Injection {
    /// Set remaining drain requests.
    Busy(u32),
    /// Ignore drain pulses.
    Stuck(bool),
    /// Reject the next matching resource operation without effect.
    Refuse(Request),
}

/// Stateful peripheral, retaining requests to check shutdown order.
pub struct Model {
    presence: Presence,
    cfg: ModelConfig,
    rom: [u32; 8],
    access: bool,
    trace: Option<Segment>,
    endpoint: Option<Link>,
    stuck: bool,
    remaining: u32,
    pulses: u64,
    refusal: Option<Request>,
    requests: Vec<Request>,
    valid: bool,
}
impl Default for Model {
    fn default() -> Self {
        Self::new(ModelConfig::default())
    }
}
impl Model {
    /// Power off with idle hardware and no descriptors.
    pub fn new(cfg: ModelConfig) -> Self {
        Self {
            presence: Presence::new(0x100),
            cfg,
            rom: [0; 8],
            access: false,
            trace: None,
            endpoint: None,
            stuck: false,
            remaining: 0,
            pulses: 0,
            refusal: None,
            requests: Vec::new(),
            valid: true,
        }
    }
    /// Original model settings.
    pub const fn config(&self) -> ModelConfig {
        self.cfg
    }
    /// Inject an occupancy change, drain fault or provider refusal.
    pub fn inject(&mut self, x: Injection) {
        match x {
            Injection::Busy(n) => self.remaining = n,
            Injection::Stuck(on) => self.stuck = on,
            Injection::Refuse(r) => self.refusal = Some(r),
        }
    }
    /// Lose access to the register aperture.
    pub fn vanish(&mut self) {
        self.presence.vanish();
    }
    /// Model a platform isolation and reset that retires pending data.
    pub fn isolate(&mut self) {
        self.remaining = 0;
        self.stuck = false;
    }
    /// Observed drain writes.
    pub const fn pulses(&self) -> u64 {
        self.pulses
    }
    /// Device-owned descriptor image in bus word order.
    pub const fn rom(&self) -> [u32; 8] {
        self.rom
    }
    /// Currently active link.
    pub const fn endpoint(&self) -> Option<Link> {
        self.endpoint
    }
    /// Provider call history.
    pub fn requests(&self) -> &[Request] {
        &self.requests
    }
    /// All observed traffic respected the bridge protocol.
    pub const fn valid(&self) -> bool {
        self.valid
    }
    /// The platform has released every resource.
    pub const fn released(&self) -> bool {
        !self.access && self.trace.is_none() && self.endpoint.is_none()
    }
    /// Data port exposed by the current normal TRB.
    pub const fn data(&self) -> BusAddr {
        BusAddr(self.rom[0] as u64 | ((self.rom[1] as u64) << 32))
    }
    fn programmed(&self) -> bool {
        self.rom[2] == TRANSFER
            && self.rom[3] == DATA_TRB_CTRL
            && self.rom[6] == 0
            && self.rom[7] == LINK_TRB_CTRL
            && self.rom[4].is_multiple_of(16)
            && self.rom[0].is_multiple_of(4)
    }
    /// Apply one idempotent resource request.
    pub fn apply(&mut self, r: Request) -> bool {
        self.requests.push(r);
        if self.refusal == Some(r) {
            self.refusal = None;
            return false;
        }
        match (r.target, r.enable) {
            (Resource::Access, true) => self.access = true,
            (Resource::Access, false) => {
                self.valid &=
                    self.trace.is_none() && self.endpoint.is_none() && self.remaining == 0;
                self.access = false;
            }
            (Resource::Trace(s), true) => {
                self.valid &=
                    self.access && self.programmed() && self.trace.is_none_or(|old| old == s);
                if self.trace.is_none() {
                    self.remaining = self.cfg.drain_pulses;
                }
                self.trace = Some(s);
            }
            (Resource::Trace(s), false) => {
                self.valid &=
                    self.access && self.trace.is_none_or(|old| old == s) && self.endpoint.is_none();
                self.trace = None;
            }
            (Resource::Endpoint(link), true) => {
                self.valid &= self.access
                    && self.trace.is_some()
                    && self.programmed()
                    && self.rom[4] == link.descriptors.0 as u32
                    && self.rom[5] == (link.descriptors.0 >> 32) as u32
                    && link.physical > 1
                    && link.physical < 32
                    && link.physical & 1 != 0
                    && matches!(link.max_packet, 64 | 512 | 1024);
                self.endpoint = Some(link);
            }
            (Resource::Endpoint(link), false) => {
                self.valid &= self.access && self.endpoint.is_none_or(|old| old == link);
                self.endpoint = None;
                self.rom[3] &= !1;
            }
        }
        true
    }
}
/// Resource provider operating on the same device as the register window.
pub fn resources(s: &Sim<Model>) -> impl AsyncFnMut(Request) -> bool + '_ {
    async move |r| s.with_device(|d, _| d.apply(r))
}
fn index(offset: usize) -> Option<usize> {
    let i = offset.checked_sub(ETR_DESC_ROM_RD.offset)? / 4;
    (i < 8).then_some(i)
}
impl DwordRegs for Model {
    fn read_dword(&mut self, _: &mut Ctx, o: usize) -> u32 {
        if !self.access {
            self.valid = false;
            return u32::MAX;
        }
        if o == ETR_MIU_ON.offset {
            if self.remaining == 0 { IDLE } else { 0 }
        } else {
            index(o).map_or(0, |i| self.rom[i])
        }
    }
    fn write_dword(&mut self, _: &mut Ctx, o: usize, v: u32) {
        if !self.access || self.endpoint.is_some() {
            self.valid = false;
            return;
        }
        if let Some(i) = index(o) {
            self.rom[i] = v;
        } else if o == ETR_MEM_CTRL_RD.offset && v == DRAIN {
            self.pulses += 1;
            if !self.stuck {
                self.remaining = self.remaining.saturating_sub(1);
            }
        } else {
            self.valid = false;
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
