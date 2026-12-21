//! Offline image processor model. Real strided DMA, independent read
//! and write packing, TOP and read resets, interrupt commands and
//! CDM composite event generation. The default processor samples the
//! source nearest each destination position.
#![forbid(unsafe_code)]
#![warn(missing_docs)]

mod pixels;
mod transfer;
pub use transfer::Sample;
use transfer::{Failure, Mapping, Transfer};

use core::time::Duration;
use hw::{DmaBuffer, Instant, Reg, time::us};
use qcom_ope::{Pp, regs as r};
use sim::{Ctx, Device, Presence, Width, regfile::DwordRegs};

/// Modeled aperture.
pub const SIZE: usize = 0x6000;

/// Hardware identity and simulated timing.
#[derive(Debug, Clone, Copy)]
pub struct ModelConfig {
    /// TOP version.
    pub version: u32,
    /// TOP software reset delay.
    pub top: Duration,
    /// Fetch engine reset delay.
    pub read: Duration,
    /// GO to completion delay.
    pub stripe: Duration,
    /// Per-plane work bound in samples.
    pub max_samples: usize,
    /// Optional output sample transformation for synthetic tuning tests.
    pub process: Option<fn(Sample) -> u128>,
}
impl Default for ModelConfig {
    fn default() -> Self {
        Self {
            version: r::V100,
            top: us(300),
            read: us(100),
            stripe: us(500),
            max_samples: 4_194_304,
            process: None,
        }
    }
}

/// Injected faults. Reset stalls and mask faults persist until recovery.
#[derive(Debug, Clone, Copy)]
pub enum Fault {
    /// Block TOP reset.
    TopStuck,
    /// Block bus reset.
    ReadStuck,
    /// Never complete the next GO.
    Stall,
    /// Ignore write bus mask writes.
    Discard,
    /// Latch raw TOP, read and both write status words.
    Status([u32; 4]),
    /// Capture a processor violation in one block.
    Processor(u8, u32),
    /// Image size violation for the specified output clients.
    Size(u32),
    /// Clear persistent conditions.
    Recover,
}

#[derive(Debug, Clone, Copy)]
enum Event {
    Top,
    Read,
    Done,
}

/// One engine, including direct registers and the CDM write target.
pub struct OpeModel {
    cfg: ModelConfig,
    regs: Vec<u32>,
    presence: Presence,
    mapped: Option<[Mapping; 2]>,
    secure: bool,
    pending: Option<(Instant, Event)>,
    active: Option<Transfer>,
    phase: [u32; 8],
    composite: u64,
    stripes: u64,
    resets: u64,
    top_stuck: bool,
    read_stuck: bool,
    stall: bool,
    discard: bool,
}
impl OpeModel {
    /// Create a powered, idle engine with no DMA mappings.
    #[must_use]
    pub fn new(cfg: ModelConfig) -> Self {
        let mut m = Self {
            cfg,
            regs: vec![0; SIZE / 4],
            presence: Presence::new(SIZE),
            mapped: None,
            secure: false,
            pending: None,
            active: None,
            phase: [0; 8],
            composite: 0,
            stripes: 0,
            resets: 0,
            top_stuck: false,
            read_stuck: false,
            stall: false,
            discard: false,
        };
        m.restore();
        m
    }
    fn restore(&mut self) {
        self.regs.fill(0);
        self.set(r::TOP_VERSION, self.cfg.version);
        self.set(r::RD_VERSION, r::READ_VERSION);
        self.set(r::WR_VERSION, r::WRITE_VERSION);
        self.phase = [0; 8];
        self.composite = 0;
        self.active = None;
    }
    /// Model parameters.
    #[must_use]
    pub const fn config(&self) -> &ModelConfig {
        &self.cfg
    }
    /// Make two buffers allocated on this model's [`sim::Sim`] visible.
    pub fn map<D: DmaBuffer, O: DmaBuffer>(&mut self, input: &D, output: &O) {
        self.mapped = Some([Mapping::new(input), Mapping::new(output)]);
        self.secure = false;
    }
    /// Model two independently authorized physical camera windows.
    /// An ordinary launch cannot access them.
    pub fn map_protected(&mut self, input: hw::Segment, output: hw::Segment) {
        self.mapped = Some([input, output].map(Mapping::physical));
        self.secure = true;
    }
    /// Revoke all DMA access.
    pub fn unmap_all(&mut self) {
        self.mapped = None;
    }
    /// Disconnect the device.
    pub fn vanish(&mut self) {
        self.presence.vanish();
    }
    /// Inspect a stored register.
    #[must_use]
    pub fn word(&self, r: Reg<u32>) -> u32 {
        self.regs[r.offset / 4]
    }
    fn set(&mut self, r: Reg<u32>, v: u32) {
        self.regs[r.offset / 4] = v;
    }
    fn raise(&mut self, r: Reg<u32>, v: u32) {
        self.regs[r.offset / 4] |= v;
    }
    /// Completed stripe count.
    #[must_use]
    pub const fn stripes(&self) -> u64 {
        self.stripes
    }
    /// Completed TOP resets.
    #[must_use]
    pub const fn resets(&self) -> u64 {
        self.resets
    }
    /// Deliver the most recent composite events to the CDM model.
    #[must_use]
    pub fn take_composite(&mut self) -> u64 {
        core::mem::take(&mut self.composite)
    }
    /// Inject a hardware failure or one-shot interrupt.
    pub fn inject(&mut self, f: Fault) {
        match f {
            Fault::TopStuck => self.top_stuck = true,
            Fault::ReadStuck => self.read_stuck = true,
            Fault::Stall => self.stall = true,
            Fault::Discard => self.discard = true,
            Fault::Recover => {
                self.top_stuck = false;
                self.read_stuck = false;
                self.stall = false;
                self.discard = false;
            }
            Fault::Status([top, read, write, high]) => {
                self.raise(r::TOP_STATUS, top);
                self.raise(r::RD_STATUS, read);
                self.raise(r::WR_STATUS, write);
                self.raise(r::WR_STATUS.at(1, 4), high);
            }
            Fault::Processor(i, bits) => {
                if let Some(off) = Pp::status(i) {
                    self.raise(r::PP_BANK.at(off as usize / 4, 4), bits);
                    self.raise(r::TOP_VIOLATION, 1 << i);
                    self.raise(r::TOP_STATUS, 8);
                }
            }
            Fault::Size(mask) => {
                self.raise(r::WR_SIZE_VIOLATION, mask);
                self.raise(r::WR_STATUS, 1 << 31);
            }
        }
    }

    fn schedule(&mut self, cx: &mut Ctx, delay: Duration, event: Event) {
        let at = cx.now() + delay;
        self.pending = Some((at, event));
        cx.wake_at(at);
    }
    fn go(&mut self, cx: &mut Ctx) {
        if self.pending.is_some() || self.active.is_some() {
            self.raise(r::WR_STATUS, 1 << 28);
            return;
        }
        self.active = Some(Transfer::snapshot(self));
        if !self.stall {
            self.schedule(cx, self.cfg.stripe, Event::Done);
        }
    }
    fn finish(&mut self, cx: &mut Ctx) {
        let Some(transfer) = self.active.take() else {
            return;
        };
        match transfer.run(self, cx) {
            Ok((inputs, outputs)) => {
                self.stripes = self.stripes.saturating_add(1);
                let mut complete = false;
                for i in 0..8 {
                    let period = self.word(r::WM_PERIOD.at(i, 0x100)).clamp(1, 32);
                    let pattern = self.word(r::WM_PATTERN.at(i, 0x100));
                    if outputs & (1 << i) != 0 && pattern & (1 << self.phase[i]) != 0 {
                        complete = true;
                    }
                    self.phase[i] = (self.phase[i] + 1) % period;
                }
                self.raise(r::RD_STATUS, 2 | (inputs << 2));
                self.raise(r::WR_STATUS, if complete { 0x101 } else { 1 });
                self.raise(r::TOP_STATUS, if complete { 0x16 } else { 0x14 });
                self.composite |= if complete { 7 } else { 1 };
            }
            Err(Failure::Input(mask)) => self.raise(r::RD_STATUS, mask << 16),
            Err(Failure::Output(mask)) => {
                self.raise(r::WR_VIOLATION, mask);
                self.raise(r::WR_STATUS, 1 << 30);
            }
            Err(Failure::Size(mask)) => self.inject(Fault::Size(mask)),
        }
    }
    fn ack(&mut self, status: Reg<u32>, clear: Reg<u32>) {
        let v = core::mem::take(&mut self.regs[clear.offset / 4]);
        self.regs[status.offset / 4] &= !v;
    }
}
impl DwordRegs for OpeModel {
    fn read_dword(&mut self, _: &mut Ctx, off: usize) -> u32 {
        self.regs[off / 4]
    }
    fn write_dword(&mut self, cx: &mut Ctx, off: usize, v: u32) {
        if off == r::TOP_RESET.offset && v & 2 != 0 {
            self.pending = None;
            if !self.top_stuck {
                self.schedule(cx, self.cfg.top, Event::Top);
            }
        } else if off == r::RD_RESET.offset && v & 1 != 0 {
            self.pending = None;
            if !self.read_stuck {
                self.schedule(cx, self.cfg.read, Event::Read);
            }
        } else if off == r::TOP_CMD.offset && v & 1 != 0 {
            self.ack(r::TOP_STATUS, r::TOP_CLEAR);
        } else if off == r::RD_CMD.offset && v & 1 != 0 {
            self.ack(r::RD_STATUS, r::RD_CLEAR);
        } else if off == r::WR_CMD.offset && v & 1 != 0 {
            for i in 0..2 {
                self.ack(r::WR_STATUS.at(i, 4), r::WR_CLEAR.at(i, 4));
            }
        } else if off == r::RD_GO.offset && v & 1 != 0 {
            self.go(cx);
        } else if !(off == r::WR_MASK.offset && self.discard) {
            for (i, phase) in self.phase.iter_mut().enumerate() {
                if off == r::WM_PERIOD.at(i, 0x100).offset {
                    *phase = 0;
                }
            }
            self.regs[off / 4] = v;
        }
    }
}
impl Device for OpeModel {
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
        let (at, event) = self.pending?;
        if at > cx.now() {
            return Some(at);
        }
        self.pending = None;
        match event {
            Event::Top => {
                self.restore();
                self.resets = self.resets.saturating_add(1);
                self.raise(r::TOP_STATUS, 1);
            }
            Event::Read => {
                self.regs[r::RD_RESET.offset / 4..r::WR_VERSION.offset / 4].fill(0);
                self.raise(r::RD_STATUS, 1);
            }
            Event::Done => self.finish(cx),
        }
        None
    }
    fn irq_asserted(&self) -> bool {
        self.presence.is_present()
            && [
                (r::TOP_STATUS, r::TOP_MASK),
                (r::RD_STATUS, r::RD_MASK),
                (r::WR_STATUS, r::WR_MASK),
                (r::WR_STATUS.at(1, 4), r::WR_MASK.at(1, 4)),
            ]
            .iter()
            .any(|&(s, m)| self.word(s) & self.word(m) != 0)
    }
}
