//! GSA command processor with asynchronous response and DMA behavior.
#![forbid(unsafe_code)]
pub mod kdn;
pub mod manager;
use core::num::NonZeroU8;
use gs_mailbox::Config;
use gs_mailbox_model::Model;
use hw::BusAddr;
use sim::{Ctx, Device, Presence, Width, regfile::DwordRegs};

/// Hardware manager firmware policy at startup.
#[derive(Clone, Copy, Debug, Eq, PartialEq)]
pub struct ModelConfig {
    /// DSP images that must be loaded before boot.
    pub dsp_images: NonZeroU8,
}
impl Default for ModelConfig {
    fn default() -> Self {
        Self {
            dsp_images: NonZeroU8::MIN,
        }
    }
}
/// Injected response fault.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum Fault {
    /// Hold the next response until `complete`.
    Stall,
    /// Firmware rejection.
    Reject(u32),
    /// Tag belongs to a different operation.
    Tag,
    /// Excessive response word count.
    Words,
    /// DMA reply longer than the supplied capacity.
    Overrun,
}
/// Security processor simulation. No cryptographic authentication.
pub struct Gsa {
    cfg: ModelConfig,
    presence: Presence,
    port: Model,
    /// Storage key distribution and retention.
    pub keys: kdn::Bank,
    /// Bound hardware manager services.
    pub services: manager::Services,
    /// Pending response behavior.
    pub fault: Option<Fault>,
    /// Active wake reference.
    pub awake: bool,
    /// Received commands and parameters.
    pub log: Vec<(u32, Vec<u32>)>,
    /// Most recent write datagram.
    pub datagram: Vec<u8>,
    /// Response to a read datagram or application call.
    pub reply: Vec<u8>,
    /// Application-level status.
    pub status: u32,
    /// Debug consent, status and ticks, returned atomically.
    pub sjtag: [u32; 3],
    /// Last metadata page fetched through DMA.
    pub header: Vec<u8>,
    /// Submitted firmware body physical address.
    pub body: u64,
}
impl Default for Gsa {
    fn default() -> Self {
        Self::new(ModelConfig::default())
    }
}
impl Gsa {
    /// Initialize one mailbox and its three manager endpoints.
    pub fn new(cfg: ModelConfig) -> Self {
        Self {
            cfg,
            presence: Presence::new(0xc0),
            port: Model::new(Config::GSA),
            services: manager::Services::new(cfg.dsp_images),
            keys: kdn::Bank::default(),
            fault: None,
            awake: false,
            log: Vec::new(),
            datagram: Vec::new(),
            reply: Vec::new(),
            status: 0,
            sjtag: [u32::MAX, 0x10, 0],
            header: Vec::new(),
            body: 0,
        }
    }
}
fn address(low: u32, high: u32) -> BusAddr {
    BusAddr(u64::from(low) | (u64::from(high) << 32))
}
impl Gsa {
    /// Initial policy before the host staged any firmware.
    pub const fn config(&self) -> ModelConfig {
        self.cfg
    }
    /// Change the response to the next mailbox request.
    pub fn inject(&mut self, fault: Fault) {
        self.fault = Some(fault);
    }
    /// Disconnect mailbox and hardware-manager service access.
    pub fn vanish(&mut self) {
        self.presence.vanish();
    }
    /// Deliver a delayed response.
    pub fn complete(&mut self) {
        self.port.raise(1);
    }
    /// Model a reset initiated by the platform.
    pub fn reset(&mut self) {
        self.awake = false;
        self.keys = kdn::Bank::default();
        self.port = Model::new(Config::GSA);
    }
    fn execute(&mut self, cx: &mut Ctx) {
        let data = self.port.data;
        let cmd = data[0];
        let args = &data[2..2 + (data[1] as usize).min(14)];
        self.log.push((cmd, args.to_vec()));
        let mut rsp = [0; 16];
        rsp[0] = cmd | 0x8000_0000;
        let fault = self.fault.take();
        if let Some(Fault::Reject(code)) = fault {
            rsp[1] = code;
        } else {
            match (cmd, args) {
                (150, []) if !self.awake => self.awake = true,
                (151, []) if self.awake => self.awake = false,
                (100, []) => {
                    rsp[2] = if fault == Some(Fault::Overrun) { 4 } else { 3 };
                    rsp[3..6].copy_from_slice(&self.sjtag);
                }
                (60, []) => self.datagram.clear(),
                (74 | 75, _) => self.keys.execute(cx, cmd, args, &mut rsp),
                _ if !self.awake => rsp[1] = 131,
                (72 | 73, _) => {
                    self.keys.execute(cx, cmd, args, &mut rsp);
                    if fault == Some(Fault::Overrun) {
                        rsp[3] += 1;
                    }
                }
                (50 | 90 | 240, &[lo, hi, blo, bhi]) => {
                    self.header.resize(google_gsa::wire::HEADER, 0);
                    cx.bus().read(address(lo, hi), &mut self.header);
                    self.body = address(blo, bhi).0;
                    rsp[1] = self.services.load(cmd, self.body);
                }
                (61, &[op, len, lo, hi]) => {
                    let addr = address(lo, hi);
                    if op >> 31 == 1 {
                        let n = (len as usize).min(self.reply.len());
                        cx.bus().write(addr, &self.reply[..n]);
                    } else {
                        self.datagram.resize(len as usize, 0);
                        cx.bus().read(addr, &mut self.datagram);
                    }
                }
                (65, &[_, _, lo, hi, len, out_lo, out_hi, cap]) => {
                    let mut input = vec![0; len as usize];
                    cx.bus().read(address(lo, hi), &mut input);
                    self.datagram = input;
                    let n = self.reply.len().min(cap as usize);
                    cx.bus().write(address(out_lo, out_hi), &self.reply[..n]);
                    rsp[2] = 2;
                    rsp[3] = self.status;
                    rsp[4] = if fault == Some(Fault::Overrun) {
                        cap.saturating_add(1)
                    } else {
                        n as u32
                    };
                }
                _ => rsp[1] = 1,
            }
        }
        if fault == Some(Fault::Tag) {
            rsp[0] ^= 1;
        }
        if fault == Some(Fault::Words) {
            rsp[2] = 14;
        }
        self.port.data = rsp;
        if fault != Some(Fault::Stall) {
            self.complete();
        }
    }
}
impl DwordRegs for Gsa {
    fn read_dword(&mut self, cx: &mut Ctx, o: usize) -> u32 {
        self.port.read_dword(cx, o)
    }
    fn write_dword(&mut self, cx: &mut Ctx, o: usize, v: u32) {
        self.port.write_dword(cx, o, v);
        if self.port.drain() & 1 != 0 {
            self.execute(cx);
        }
    }
}
impl Device for Gsa {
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
        self.presence.is_present() && (self.port.irq())
    }
}
