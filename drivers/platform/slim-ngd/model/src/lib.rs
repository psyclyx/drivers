//! Simulated NGD satellite, remote SLIMbus manager and QMI service.
//!
//! [`Model`] can be driven directly for PIO, or attached to a real
//! simulated BAM with [`Stack`]. Both paths consume the exact same
//! message bytes and update the same peripheral and channel state.
#![forbid(unsafe_code)]

mod manager;
mod service;

use dma::bam::Flags;
use qcom_bam_model::{BamModel, Produced, Target};
use sim::{Ctx, Device, Presence, Width, regfile::DwordRegs};
use slim_ngd::{Dialect, Frame, Pipes, regs};
use slimbus::{Framer, Logical};
use slimbus_model::{Model as Bus, ModelConfig as BusConfig};
use std::collections::VecDeque;

pub use service::{Call, Service, ServiceFault};

/// Synthetic model offset separating the two register banks.
pub const BAM: usize = 0x1_0000;
/// Simulated controller configuration.
#[derive(Debug, Clone, Copy)]
pub struct ModelConfig {
    /// Hardware version upper word.
    pub revision: u16,
    /// Numbered satellite.
    pub id: u8,
    /// Satellite's own logical address.
    pub local: u8,
    /// Initial logical address status.
    pub assigned: bool,
    /// Optional BAM message pair.
    pub pipes: Option<Pipes>,
    /// Clock used by the manager.
    pub framer: Framer,
    /// Accepted manager protocol.
    pub dialect: Dialect,
}
impl Default for ModelConfig {
    fn default() -> Self {
        Self {
            revision: 0x105,
            id: 3,
            local: 0x1e,
            assigned: false,
            pipes: Some(Pipes { rx: 2, tx: 3 }),
            framer: BusConfig::default().framer,
            dialect: Dialect::Sps,
        }
    }
}
/// Hardware and packet faults.
#[derive(Debug, Clone, Copy)]
pub enum Fault {
    /// Ignore enable writes.
    Enable,
    /// Do not issue the initial capability notification.
    Capability,
    /// Do not acquire a logical address after a report.
    Address,
    /// NACK the next frame at the hardware layer.
    Nack,
    /// Reject one channel management packet.
    Manager(u8),
    /// Suppress the next transmit interrupt.
    Sent,
    /// Silently lose one reply.
    Reply,
    /// Return a stale transaction ID before the expected reply.
    Stale,
    /// Return an extra byte in the next reply.
    Long,
    /// Echo a different address in the next query response.
    WrongAddress,
    /// Truncate an upcoming message DMA descriptor.
    Truncate,
    /// Force interrupt status bits.
    Interrupt(u32),
}
/// PIO satellite or streaming peripheral of a BAM controller.
pub struct Model {
    config: ModelConfig,
    presence: Presence,
    cfg: u32,
    timeout: u32,
    mask: u32,
    irq: u32,
    assigned: bool,
    outgoing: [u8; 32],
    next: usize,
    rx: VecDeque<VecDeque<u8>>,
    fault: Option<Fault>,
    /// Outgoing frame history.
    pub sent: Vec<Frame>,
    /// FIFO register writes.
    pub repeated: Vec<(Logical, u16, Vec<u8>)>,
    /// Attached manager and peripherals.
    pub bus: Bus,
}
impl Model {
    /// An empty bus with the specified satellite.
    #[must_use]
    pub fn new(config: ModelConfig) -> Self {
        Self {
            config,
            presence: Presence::new(BAM),
            cfg: 0,
            timeout: 0,
            mask: 0,
            irq: 0,
            assigned: config.assigned,
            outgoing: [0; 32],
            next: 0,
            rx: VecDeque::new(),
            fault: None,
            sent: Vec::new(),
            repeated: Vec::new(),
            bus: Bus::new(BusConfig {
                framer: config.framer,
                ..BusConfig::default()
            }),
        }
    }
    /// Immutable fixture parameters.
    #[must_use]
    pub const fn config(&self) -> &ModelConfig {
        &self.config
    }
    /// Configured and logically addressed.
    #[must_use]
    pub const fn running(&self) -> bool {
        self.cfg & 1 != 0 && self.assigned
    }
    /// Clear local and remote active state, retaining the bus inventory.
    pub fn reset(&mut self) {
        self.cfg = 0;
        self.mask = 0;
        self.irq = 0;
        self.timeout = 0;
        self.assigned = false;
        self.next = 0;
        self.rx.clear();
        self.bus.reset();
    }
    /// Permanently remove the component.
    pub fn vanish(&mut self) {
        self.presence.vanish();
    }
    /// Configure the next fault.
    pub fn inject(&mut self, fault: Fault) {
        if let Fault::Interrupt(bits) = fault {
            self.irq |= bits;
        } else {
            self.fault = Some(fault);
        }
    }
    /// Inject a valid unsolicited packet.
    pub fn post(&mut self, frame: Frame) {
        self.raw(frame.padded());
    }
    /// Inject a raw, possibly malformed message, padded to a whole word.
    pub fn raw(&mut self, data: &[u8]) {
        let mut bytes = VecDeque::from(data.to_vec());
        bytes.resize(data.len().max(1).next_multiple_of(4), 0);
        self.rx.push_back(bytes);
        self.refresh();
    }
    fn refresh(&mut self) {
        if self.cfg & 3 == 1 && !self.rx.is_empty() {
            self.irq |= 1 << 30;
        }
    }
    fn status(&self) -> u32 {
        let pipes = self
            .config
            .pipes
            .map_or(0, |p| 0x400 | u32::from(p.rx) << 2);
        pipes | if self.assigned { 3 } else { 0 }
    }
    fn enable(&mut self, v: u32) {
        if matches!(self.fault, Some(Fault::Enable)) && v & 1 != 0 {
            return;
        }
        let was = self.cfg;
        self.cfg = v & 7;
        if v & 1 == 0 {
            self.rx.clear();
            self.next = 0;
            self.irq = 0;
        } else if was & 1 == 0 && !self.assigned && !matches!(self.fault, Some(Fault::Capability)) {
            self.post(Frame::new(6, 0, Some(self.config.local), &[0xd9, 0xc5, 1, 1]).unwrap());
        }
    }
    fn input(&mut self, i: usize, v: u32) {
        if self.cfg & 5 != 1 || i * 4 != self.next {
            self.irq |= 1 << 26;
            return;
        }
        self.outgoing[self.next..self.next + 4].copy_from_slice(&v.to_le_bytes());
        self.next += 4;
        if self.next >= usize::from(self.outgoing[0] & 31) {
            let f = Frame::parse(&self.outgoing[..self.next]);
            self.next = 0;
            if let Ok(f) = f {
                self.accept(f);
            } else {
                self.irq |= 1 << 27;
            }
        }
    }
    fn accept(&mut self, f: Frame) {
        self.sent.push(f);
        if matches!(self.fault, Some(Fault::Nack)) {
            self.fault = None;
            self.irq |= 1 << 25;
            return;
        }
        let suppress = matches!(self.fault, Some(Fault::Sent));
        if suppress {
            self.fault = None;
        }
        let Some(response) = self.respond(f) else {
            self.irq |= 1 << 27;
            return;
        };
        if matches!(self.fault, Some(Fault::Address)) {
            self.assigned = false;
        }
        if !suppress {
            self.irq |= 1 << 31;
        }
        if let manager::Response::Packet(reply) = response {
            self.deliver(reply);
        }
    }
    fn deliver(&mut self, reply: Frame) {
        let mut data = reply.payload().to_vec();
        let rebuild = |data: &[u8]| {
            Frame::new(reply.kind(), reply.code(), reply.destination(), data).unwrap()
        };
        match self.fault {
            Some(Fault::Reply) => {
                self.fault = None;
                return;
            }
            Some(Fault::Stale) => {
                data[0] = data[0].wrapping_sub(1);
                self.post(rebuild(&data));
                self.fault = None;
            }
            Some(Fault::Long) => {
                data.push(0xbb);
                self.post(rebuild(&data));
                self.fault = None;
                return;
            }
            Some(Fault::WrongAddress) if reply.code() == 0x0e => {
                data[2] ^= 1;
                self.post(rebuild(&data));
                self.fault = None;
                return;
            }
            _ => {}
        }
        self.post(reply);
    }
    fn word(&self, i: usize) -> u32 {
        let mut bytes = [0; 4];
        if let Some(frame) = self.rx.front() {
            for (j, b) in bytes.iter_mut().enumerate() {
                *b = frame.get(i * 4 + j).copied().unwrap_or(0);
            }
        }
        u32::from_le_bytes(bytes)
    }
}
impl Default for Model {
    fn default() -> Self {
        Self::new(ModelConfig::default())
    }
}
impl DwordRegs for Model {
    fn read_dword(&mut self, _: &mut Ctx, off: usize) -> u32 {
        if off == 0 {
            return u32::from(self.config.revision) << 16;
        }
        let start = regs::base(self.config.revision, self.config.id);
        let Some(index) = off.checked_sub(start) else {
            return 0;
        };
        match index {
            0 => self.cfg,
            4 => self.status(),
            8 => self.timeout,
            0x10 => self.mask,
            0x14 => self.irq,
            0x70..=0x8c => self.word((index - 0x70) / 4),
            _ => 0,
        }
    }
    fn write_dword(&mut self, _: &mut Ctx, off: usize, v: u32) {
        let start = regs::base(self.config.revision, self.config.id);
        let Some(index) = off.checked_sub(start) else {
            return;
        };
        match index {
            0 => self.enable(v),
            8 => self.timeout = v,
            0x10 => self.mask = v,
            0x18 => {
                if self.irq & v & (1 << 30) != 0 {
                    self.rx.pop_front();
                }
                self.irq &= !v;
                self.refresh();
            }
            0x30..=0x4c => self.input((index - 0x30) / 4, v),
            _ => {}
        }
    }
}
impl Device for Model {
    fn mmio_read(&mut self, cx: &mut Ctx, off: usize, w: Width) -> u64 {
        if let Some(v) = self.presence.guard(off, w) {
            return v;
        }
        self.read_dwords(cx, off, w)
    }
    fn mmio_write(&mut self, cx: &mut Ctx, off: usize, w: Width, v: u64) {
        if self.presence.accepts(off, w) {
            self.write_dwords(cx, off, w, v);
        }
    }
    fn irq_asserted(&self) -> bool {
        self.presence.is_present() && self.mask & self.irq != 0
    }
}
impl Target for Model {
    // SLIMbus binds only the streaming endpoints.
    fn read(&mut self, _: &mut Ctx, _: u32) -> Option<u32> {
        None
    }
    fn write(&mut self, _: &mut Ctx, _: u32, _: u32, _: u32) -> bool {
        false
    }
    fn consume(&mut self, _: &mut Ctx, pipe: u8, mut data: &[u8], flags: Flags) -> bool {
        if !self.presence.is_present()
            || self.cfg & 5 != 5
            || self.config.pipes.is_none_or(|p| p.tx != pipe)
        {
            return false;
        }
        if !flags.contains(Flags::EOT) {
            self.irq |= 1 << 27;
            return true;
        }
        while !data.is_empty() {
            let Ok(frame) = Frame::parse(data) else {
                self.irq |= 1 << 27;
                break;
            };
            let Some(tail) = data.get(frame.padded().len()..) else {
                self.irq |= 1 << 27;
                break;
            };
            self.accept(frame);
            data = tail;
        }
        true
    }
    fn produce(&mut self, _: &mut Ctx, pipe: u8, dst: &mut [u8]) -> Option<Produced> {
        if !self.presence.is_present() || self.cfg & 3 != 3 || self.config.pipes?.rx != pipe {
            return None;
        }
        let frame = self.rx.front_mut()?;
        let bytes = dst.len().min(frame.len());
        for (out, byte) in dst.iter_mut().zip(frame.drain(..bytes)) {
            *out = byte;
        }
        let eot = frame.is_empty();
        if eot {
            self.rx.pop_front();
        }
        let bytes = if matches!(self.fault, Some(Fault::Truncate)) {
            self.fault = None;
            bytes.saturating_sub(1)
        } else {
            bytes
        };
        Some(Produced { bytes, eot })
    }
}

/// Combined register banks. Use a window at [`BAM`] for the BAM driver.
pub struct Stack {
    /// Simulated DMA controller. Its target is the NGD component.
    pub bam: BamModel<Model>,
}
impl Stack {
    /// Attach a satellite to its message DMA controller.
    #[must_use]
    pub fn new(model: Model, bam: qcom_bam_model::ModelConfig) -> Self {
        Self {
            bam: BamModel::new(bam, model),
        }
    }
    /// Remove both endpoints.
    pub fn vanish(&mut self) {
        self.bam.target.vanish();
        self.bam.vanish();
    }
}
impl Device for Stack {
    fn mmio_read(&mut self, cx: &mut Ctx, off: usize, w: Width) -> u64 {
        if off < BAM {
            self.bam.target.mmio_read(cx, off, w)
        } else {
            self.bam.mmio_read(cx, off - BAM, w)
        }
    }
    fn mmio_write(&mut self, cx: &mut Ctx, off: usize, w: Width, v: u64) {
        if off < BAM {
            self.bam.target.mmio_write(cx, off, w, v);
        } else {
            self.bam.mmio_write(cx, off - BAM, w, v);
        }
    }
    fn tick(&mut self, cx: &mut Ctx) -> Option<hw::Instant> {
        self.bam.tick(cx)
    }
    fn irq_asserted(&self) -> bool {
        self.bam.target.irq_asserted() || self.bam.irq_asserted()
    }
}
