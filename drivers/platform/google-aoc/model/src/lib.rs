//! AoC power, firmware publication, service queues and Trusty manager model.
#![forbid(unsafe_code)]
use google_aoc::{
    Kind, Parameter,
    regs::{REQ, STATUS},
};
use hw::BusAddr;
use ipc::Packet;
use sim::{Ctx, Device, Presence, Sim, Width, regfile::DwordRegs};
pub mod control;
pub mod layout;
pub mod pcu;
pub use layout::{Entry, Layout, Region, Service};

/// Model configuration.
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq)]
pub struct ModelConfig {
    /// Number of status reads before the power transition.
    pub delay: u32,
}
/// Device fault.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Fault {
    /// Ignore requests to change power state.
    Power,
    /// Do not publish a directory at boot.
    Boot,
}
/// AOC_REQ and status.
pub struct Model {
    presence: Presence,
    cfg: ModelConfig,
    fault: Option<Fault>,
    reads: u32,
    on: bool,
    /// Last REQ value.
    pub requested: bool,
}
impl Model {
    /// Start unpowered.
    pub fn new(cfg: ModelConfig) -> Self {
        Self {
            presence: Presence::new(0x44),
            cfg,
            fault: None,
            reads: 0,
            on: false,
            requested: false,
        }
    }
    /// Timing parameters.
    pub const fn config(&self) -> ModelConfig {
        self.cfg
    }
    /// Set or clear a fault.
    pub fn inject(&mut self, fault: Option<Fault>) {
        self.fault = fault;
    }
    /// Remove the MMIO window.
    pub fn vanish(&mut self) {
        self.presence.vanish();
    }
}
impl Default for Model {
    fn default() -> Self {
        Self::new(ModelConfig::default())
    }
}
impl DwordRegs for Model {
    fn read_dword(&mut self, _: &mut Ctx, o: usize) -> u32 {
        if o == REQ.offset {
            return u32::from(self.requested);
        }
        if o != STATUS.offset {
            return 0;
        }
        if self.reads == 0 {
            if self.fault != Some(Fault::Power) {
                self.on = self.requested;
            }
        } else {
            self.reads -= 1;
        }
        u32::from(self.on)
    }
    fn write_dword(&mut self, _: &mut Ctx, o: usize, v: u32) {
        if o == REQ.offset {
            self.requested = v != 0;
            self.reads = self.cfg.delay;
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
fn word(b: &[u8]) -> u32 {
    u32::from_le_bytes(b[..4].try_into().unwrap())
}
/// A simulated GSA management port. Each request crosses the packet
/// interface and sees the same device-visible memory as the processor.
pub struct Manager<'a> {
    sim: &'a Sim<Model>,
    addr: BusAddr,
    ipc: usize,
    layout: &'a Layout,
    reply: Option<Vec<u8>>,
    /// Manager state 0 inactive, 1 loaded, 2 running.
    pub state: u32,
    /// Validated arguments observed by firmware before service publication.
    pub params: Vec<Parameter>,
    /// Management commands including unload (represented by u32::MAX).
    pub commands: Vec<u32>,
    /// Reject the next request with a Trusty error.
    pub reject: Option<u32>,
}
impl<'a> Manager<'a> {
    /// Bind to the modeled processor after a successful authentication.
    pub fn loaded(sim: &'a Sim<Model>, addr: BusAddr, ipc: usize, layout: &'a Layout) -> Self {
        Self {
            sim,
            addr,
            ipc,
            layout,
            reply: None,
            state: 1,
            params: vec![],
            commands: vec![],
            reject: None,
        }
    }
    fn boot(&mut self) -> bool {
        self.sim.with_device(|m, cx| {
            if !m.on {
                return false;
            }
            let Some(ipc) = cx.bus().region_mut(self.addr).get_mut(self.ipc..) else {
                return false;
            };
            let Some(header) = ipc.get(..12) else {
                return false;
            };
            let count = word(&header[4..]) as usize;
            let len = word(&header[8..]) as usize;
            if word(header) != 0x0a0c_da7a
                || len > ipc.len()
                || len < 12
                || !(len - 12).is_multiple_of(12)
                || count != (len - 12) / 12
            {
                return false;
            }
            self.params.clear();
            for b in ipc[12..len].as_chunks::<12>().0 {
                if word(&b[4..]) != 4 {
                    return false;
                }
                self.params.push(Parameter {
                    key: word(b),
                    value: word(&b[8..]),
                });
            }
            if m.fault != Some(Fault::Boot) {
                self.layout.publish(ipc);
            }
            true
        })
    }
    fn apply(&mut self, cmd: u32) -> u32 {
        self.commands.push(cmd);
        if let Some(code) = self.reject.take() {
            return code;
        }
        match (cmd, self.state) {
            (0, _) => (),
            (1, 1) if self.boot() => self.state = 2,
            (4 | 6, 2) => self.state = 1,
            (5, 1) => self.state = 2,
            (u32::MAX, 1) => self.state = 0,
            _ => return 1,
        }
        0
    }
}
impl Packet for Manager<'_> {
    type Error = hw::Kind;
    fn try_send(&mut self, b: &[u8]) -> Result<bool, hw::Kind> {
        if self.reply.is_some() {
            return Ok(false);
        }
        let (cmd, tag) = match b {
            [1, 0, 0, 0, a, b, c, d] => (u32::from_le_bytes([*a, *b, *c, *d]), 0x8000_0001u32),
            [2, 0, 0, 0] => (u32::MAX, 0x8000_0002),
            _ => return Err(hw::Kind::Invalid),
        };
        let status = self.apply(cmd);
        let mut r = tag.to_le_bytes().to_vec();
        r.extend(status.to_le_bytes());
        if b.len() == 8 {
            r.extend(self.state.to_le_bytes());
        }
        self.reply = Some(r);
        Ok(true)
    }
    fn try_recv(&mut self, b: &mut [u8]) -> Result<Option<usize>, hw::Kind> {
        let Some(r) = &self.reply else {
            return Ok(None);
        };
        let n = r.len();
        b.get_mut(..n).ok_or(hw::Kind::Invalid)?.copy_from_slice(r);
        self.reply = None;
        Ok(Some(n))
    }
}
/// Synthetic signed-layout image, for protocol simulation only.
pub fn image(ipc: u32) -> Vec<u8> {
    let mut b = vec![0; 4096 + 192];
    for (i, v) in [
        (1024, 0x0043_4f41),
        (1028, 2),
        (4096, 0xaabb_ccdd),
        (4100, 1),
        (4108, ipc),
        (4120, 160),
        (4124, 16),
        (4128, 176),
        (4132, 16),
    ] {
        b[i..i + 4].copy_from_slice(&v.to_le_bytes());
    }
    b[4144..4149].copy_from_slice(b"model");
    b[4272..].copy_from_slice(b"model identifier");
    b
}
/// An endpoint with both directions. Ring and buffer directions have
/// one region. Queue directions are described as (slot size, count).
pub fn duplex(name: &str, kind: Kind, size: u32, count: u32) -> Entry<'_> {
    Entry {
        name,
        kind,
        irq: 0,
        push: false,
        up: (size, count),
        down: (size, count),
    }
}
/// Simulated mailbox for a firmware notification route.
pub fn mailbox() -> Sim<gs_mailbox_model::Model> {
    Sim::new(
        gs_mailbox_model::Model::new(gs_mailbox::Config::AOC),
        sim::DMA_BASE,
    )
}
