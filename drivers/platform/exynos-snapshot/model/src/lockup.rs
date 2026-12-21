//! EL3 watchdog registration and asynchronous status publication.
//! No instruction fetches or real interrupt generation.
use exynos_snapshot::{
    lockup::{MARKERS, PANIC_NOTICE, PENDING, REGISTER, RESUME},
    wire as w,
};
use hw::BusAddr;
use sim::{Ctx, Device, Presence, Width, regfile::DwordRegs};
use smccc::Registers;
pub use smccc_model::{COMPLETE, CONDUIT, ENTER};
/// Simulated monitor transition.
pub type Conduit<'a, M> = smccc_model::Conduit<'a, M, Model>;

/// Expected reservations and handler route.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct ModelConfig {
    /// Start of DSS.
    pub header: BusAddr,
    /// Start of coherent parameter page.
    pub parameters: BusAddr,
    /// Kernel entry.
    pub handler: u64,
    /// Warning SPI.
    pub irq: u32,
}

/// Simulated firmware activity.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Injection {
    /// Fail the next invocation.
    Refuse(u64),
    /// Supply the pending IRQ CPU stamp.
    Pending(u32),
    /// Publish a PC and then its status for one CPU.
    Report(u8, u64, u32),
    /// Revoke the monitor.
    Gone,
}
/// Firmware state and frame history.
pub struct Model {
    cfg: ModelConfig,
    presence: Presence,
    decline: Option<u64>,
    active: bool,
    /// Requested peer mask in a panic.
    pub peers: Option<u16>,
    /// Secure monitor debug flag.
    pub sjtag: bool,
    /// All received register frames.
    pub frames: Vec<Registers>,
    input: Registers,
    output: Registers,
}
impl Model {
    /// Construct before allocating the two reservations on this bus.
    #[must_use]
    pub fn new(cfg: ModelConfig) -> Self {
        Self {
            cfg,
            presence: Presence::new(8),
            decline: None,
            active: false,
            peers: None,
            sjtag: false,
            frames: Vec::new(),
            input: [0; 8],
            output: [0; 8],
        }
    }
    /// The two configured addresses and route.
    pub const fn config(&self) -> ModelConfig {
        self.cfg
    }
    /// Active registration in the monitor, independent of reply delivery.
    pub const fn active(&self) -> bool {
        self.active
    }
    /// Isolate the conduit.
    pub fn vanish(&mut self) {
        self.presence.vanish();
    }
    /// Simulate a monitor reset releasing the retained pointers.
    pub fn reset(&mut self) {
        self.active = false;
        self.peers = None;
    }
    /// Inject an interrupt record or protocol fault.
    pub fn inject(&mut self, cx: &mut Ctx, event: Injection) {
        match event {
            Injection::Refuse(code) => self.decline = Some(code),
            Injection::Gone => self.vanish(),
            Injection::Pending(word) if self.active => {
                cx.write_u32_le(self.cfg.parameters.offset(PENDING as u64), word);
            }
            Injection::Report(cpu, pc, tag) if self.active && usize::from(cpu) < w::CPUS => {
                let step = 8 * u64::from(cpu);
                cx.write_u64_le(self.cfg.header.offset(w::LAST_PC as u64 + step), pc);
                cx.write_u32_le(self.cfg.header.offset(MARKERS as u64 + step), tag);
            }
            _ => {}
        }
    }
    fn process(&mut self, cx: &Ctx, id: u32) -> u64 {
        let frame = self.input;
        self.frames.push(frame);
        if let Some(code) = self.decline.take() {
            return code;
        }
        if id == 0x8200_012e {
            return if frame == [0x8200_012e, 3, 0, 0, 0, 0, 0, 0] {
                u64::from(self.sjtag)
            } else {
                u64::MAX
            };
        }
        let header = self.cfg.header;
        let params = self.cfg.parameters;
        if frame[0] != u64::from(id)
            || frame[4..] != [0; 4]
            || cx.read_u32_le(header.offset(w::ENABLED as u64)) != 1
        {
            return 1;
        }
        let pc = header.0 + w::LAST_PC as u64;
        if id == REGISTER.raw() {
            if self.active
                || frame[1] != self.cfg.handler
                || frame[2] != u64::from(self.cfg.irq)
                || frame[3] != params.0
                || cx.read_u64_le(params) != pc
                || cx.read_u64_le(params.offset(8)) != params.0 + RESUME as u64
                || cx.read_u32_le(params.offset(PENDING as u64)) != 0
                || cx.read_u64_le(header.offset(w::QD_ENTRY as u64)) != 0
            {
                return 2;
            }
            self.active = true;
        } else if id == PANIC_NOTICE.raw() {
            if !self.active
                || self.peers.is_some()
                || frame[1] == 0
                || frame[1] >> w::CPUS != 0
                || frame[2] != self.cfg.handler
                || frame[3] != pc
            {
                return 3;
            }
            self.peers = Some(frame[1] as u16);
        } else {
            return u64::MAX;
        }
        0
    }
}
impl smccc_model::Endpoint for Model {
    fn input(&mut self, frame: Registers) {
        self.input = frame;
    }
    fn output(&self) -> Registers {
        self.output
    }
}
impl DwordRegs for Model {
    fn read_dword(&mut self, _: &mut Ctx, o: usize) -> u32 {
        u32::from(o == COMPLETE.offset)
    }
    fn write_dword(&mut self, cx: &mut Ctx, o: usize, v: u32) {
        if o == ENTER.offset {
            self.output = [0; 8];
            self.output[0] = self.process(cx, v);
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
