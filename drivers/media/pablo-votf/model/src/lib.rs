//! VOTF ring, connection and token-credit model. Map module `i` at
//! `i * APERTURE` in the simulated MMIO region. Pixel payloads are
//! carried by the attached engines. This model transfers notifications.
#![forbid(unsafe_code)]
#![warn(missing_docs)]
use core::time::Duration;
use hw::{Instant, Reg, time::us};
use pablo_votf::{Endpoint, Module, Route, regs::APERTURE};
use sim::{Ctx, Device, Presence, Width, regfile::DwordRegs};
mod block;
mod transfer;
use block::{Action, Block, Service};
use transfer::Flight;
pub use transfer::{Delivery, Error};
/// Independent hardware descriptions and latencies.
#[derive(Debug, Clone, Copy)]
pub struct ModelConfig<const N: usize = 2> {
    /// Hardware layouts in aperture order.
    pub modules: [Module; N],
    /// Wrapper or module reset latency.
    pub reset: Duration,
    /// Time until a flush has emptied a service.
    pub flush: Duration,
    /// Delay per transport notification.
    pub token: Duration,
}
impl<const N: usize> ModelConfig<N> {
    /// Simulation defaults for a given layout.
    #[must_use]
    pub const fn new(modules: [Module; N]) -> Self {
        Self {
            modules,
            reset: us(3),
            flush: us(4),
            token: us(2),
        }
    }
}
/// Faults, abnormal connection states and clock changes.
#[derive(Debug, Clone, Copy)]
pub enum Fault {
    /// Hold a wrapper in reset.
    Wrapper(usize),
    /// Hold a module in either software reset.
    Reset(usize),
    /// Hold a service flush in the selected module.
    Flush(usize),
    /// Pause all token forwarding.
    Stall,
    /// Drop writes to one word.
    Ignore(usize, Reg<u32>),
    /// Turn the local clock off unexpectedly.
    Offline(usize),
    /// Put a server pair in the mutual connection-wait state.
    Mutual(Route),
    /// Raise lost connection and apply the configured flush policy.
    Lost(Endpoint),
    /// Set arbitrary C2SERV debug output and busy state.
    State {
        /// Endpoint address.
        endpoint: Endpoint,
        /// Select a writer instead of a reader.
        writer: bool,
        /// Diagnostic output.
        value: u16,
        /// Force the current busy indication.
        busy: bool,
    },
    /// Release stuck pulses, stalls and write faults.
    Clear,
}
#[derive(Default)]
struct Faults {
    wrapper: Option<usize>,
    reset: Option<usize>,
    flush: Option<usize>,
    stall: bool,
    ignore: Option<(usize, usize)>,
}
impl Faults {
    fn blocked(&self, node: usize, off: usize) -> bool {
        let stuck = match off {
            0xd300 => self.wrapper,
            0x18 | 0x1c => self.reset,
            _ => self.flush,
        };
        stuck == Some(node)
    }
}
/// Ring of service blocks with independently decoded endpoints.
pub struct Model<const N: usize = 2> {
    presence: Presence,
    cfg: ModelConfig<N>,
    blocks: [Block; N],
    faults: Faults,
    frames: Vec<Flight>,
    done: Vec<Delivery>,
    rejects: u64,
}
impl<const N: usize> Model<N> {
    /// Create a powered, idle register bank per module.
    #[must_use]
    pub fn new(cfg: ModelConfig<N>) -> Self {
        Self {
            presence: Presence::new(N * APERTURE),
            blocks: cfg.modules.map(Block::new),
            cfg,
            faults: Faults::default(),
            frames: vec![],
            done: vec![],
            rejects: 0,
        }
    }
    /// Hardware arrangements and timing.
    pub const fn config(&self) -> ModelConfig<N> {
        self.cfg
    }
    /// Simulate disappearance of all mapped blocks.
    pub fn vanish(&mut self) {
        self.presence.vanish();
    }
    /// Current word relative to one aperture.
    #[must_use]
    pub fn word(&self, node: usize, reg: Reg<u32>) -> u32 {
        self.blocks[node].get(reg.offset)
    }
    /// Completed frame notifications, in completion order.
    pub fn done(&self) -> &[Delivery] {
        &self.done
    }
    /// Correctly addressed rejection tokens accepted in the mutual wait state.
    pub const fn rejections(&self) -> u64 {
        self.rejects
    }
    fn service(&self, endpoint: Endpoint, writer: bool) -> Option<Service> {
        let i = self
            .blocks
            .iter()
            .position(|b| b.enabled() && b.get(0x14) == u32::from(endpoint.ip))?;
        self.blocks[i].service(i, endpoint.id, writer)
    }
    fn force(&mut self, e: Endpoint, writer: bool, value: u16, busy: bool) {
        if let Some(p) = self.service(e, writer) {
            self.blocks[p.node].show(p, busy, 0, value);
        }
    }
    /// Apply a perturbation to the live hardware state.
    pub fn inject(&mut self, fault: Fault) {
        match fault {
            Fault::Wrapper(i) => self.faults.wrapper = Some(i),
            Fault::Reset(i) => self.faults.reset = Some(i),
            Fault::Flush(i) => self.faults.flush = Some(i),
            Fault::Stall => self.faults.stall = true,
            Fault::Ignore(i, r) => self.faults.ignore = Some((i, r.offset)),
            Fault::Offline(i) => self.blocks[i].put(0xc, 0),
            Fault::Mutual(r) => {
                self.force(r.source, true, 2, true);
                self.force(r.destination, false, 1, true);
            }
            Fault::Lost(endpoint) => self.lost(endpoint),
            Fault::State {
                endpoint,
                writer,
                value,
                busy,
            } => self.force(endpoint, writer, value, busy),
            Fault::Clear => self.faults = Faults::default(),
        }
    }
    fn reject(&mut self, index: usize, v: u32) {
        if v & 0xff00 != 0xa00 {
            return;
        }
        let Some(tx) = self.blocks[index].service(index, (v & 15) as u8, true) else {
            return;
        };
        let dest = Endpoint::new((v >> 16) as u16, ((v >> 4) & 15) as u8);
        let Some(rx) = self.service(dest, false) else {
            return;
        };
        let word = ((v >> 16) << 4) | ((v >> 4) & 15);
        if tx.bytes
            || rx.bytes
            || self.blocks[index].get(tx.base + 8) != word
            || self.blocks[index].flags[tx.debug()] & 15 != 2
            || self.blocks[rx.node].flags[rx.debug()] & 15 != 1
        {
            return;
        }
        self.blocks[index].show(tx, false, 0, 0);
        self.blocks[rx.node].show(rx, false, 0, 0);
        self.rejects += 1;
    }
    fn apply(&mut self, i: usize, action: Action) {
        if let Some(port) = action.port {
            self.abort(|p| p == port);
            let block = &mut self.blocks[i];
            block.show(port, false, 0, 0);
            block.put(action.register, 0);
            if !port.tx && !port.bytes {
                block.put(port.base + 0x28, 0);
            }
        } else {
            self.abort(|p| p.node == i);
            if action.register == 0x1c {
                self.reset_core(i);
            } else {
                self.blocks[i].restore();
            }
        }
    }
}
impl<const N: usize> DwordRegs for Model<N> {
    fn read_dword(&mut self, _: &mut Ctx, offset: usize) -> u32 {
        self.blocks[offset / APERTURE].get(offset % APERTURE)
    }
    fn write_dword(&mut self, cx: &mut Ctx, offset: usize, v: u32) {
        let index = offset / APERTURE;
        let off = offset % APERTURE;
        if self.faults.ignore == Some((index, off)) {
            return;
        }
        let b = &mut self.blocks[index];
        b.put(off, v);
        if off == 0xffe0 {
            self.reject(index, v);
            return;
        }
        let (duration, port) = match (off, v) {
            (0x18 | 0x1c, 1) | (0xd300, 0x11) => (self.cfg.reset, None),
            (_, 1) => {
                let Some(p) = b.flush_port(index, off) else {
                    return;
                };
                b.put(p.busy(), 1);
                (self.cfg.flush, Some(p))
            }
            _ => return,
        };
        let at = cx.now() + duration;
        b.actions.retain(|a| a.register != off);
        b.actions.push(Action {
            at,
            register: off,
            port,
        });
        cx.wake_at(at);
    }
}
impl<const N: usize> Device for Model<N> {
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
        let now = cx.now();
        let mut next = None;
        for i in 0..N {
            while let Some(action) = self.blocks[i].take_due(i, now, &self.faults) {
                self.apply(i, action);
            }
            next = self.blocks[i]
                .actions
                .iter()
                .filter(|a| !self.faults.blocked(i, a.register))
                .map(|a| a.at)
                .chain(next)
                .min();
        }
        next.into_iter().chain(self.transfer(now)).min()
    }
}
