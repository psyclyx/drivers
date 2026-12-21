//! IPCC protocol window with coalescing pending IDs and explicit clears.
#![forbid(unsafe_code)]
use qcom_ipcc::{
    Route,
    regs::{
        CLEAR_ON_RECV_RD, CONFIG, RECV_ID, RECV_SIGNAL_CLEAR, RECV_SIGNAL_DISABLE,
        RECV_SIGNAL_ENABLE, SEND_ID,
    },
};
use sim::{Ctx, Device, Presence, Width, regfile::DwordRegs};
use std::collections::{BTreeSet, VecDeque};
/// Reset behavior.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct ModelConfig {
    /// CONFIG at power-on.
    pub config: u32,
    /// Reflect outbound doorbells into the interrupt queue.
    pub echo: bool,
}
impl Default for ModelConfig {
    fn default() -> Self {
        Self {
            config: 0x91,
            echo: false,
        }
    }
}
/// Device faults.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum Fault {
    /// Reject writes to CONFIG.
    ReadOnly,
    /// An unexpected ID arrives despite masking.
    Unexpected(u32),
}
/// Protocol register file.
pub struct Model {
    cfg: ModelConfig,
    presence: Presence,
    enabled: BTreeSet<u32>,
    pending: VecDeque<u32>,
    fault: Option<Fault>,
    /// Live CONFIG.
    pub mode: u32,
    /// Outgoing signals in issue order.
    pub sent: Vec<Route>,
}
impl Model {
    /// New masked protocol block.
    pub fn new(cfg: ModelConfig) -> Self {
        Self {
            cfg,
            presence: Presence::new(0x3c),
            enabled: BTreeSet::new(),
            pending: VecDeque::new(),
            fault: None,
            mode: cfg.config,
            sent: vec![],
        }
    }
    /// Power-on behavior.
    pub const fn config(&self) -> ModelConfig {
        self.cfg
    }
    /// Simulate a device fault.
    pub fn inject(&mut self, fault: Option<Fault>) {
        self.fault = fault;
    }
    /// Remove access to the protocol window.
    pub fn vanish(&mut self) {
        self.presence.vanish();
    }
    /// Reset pending state and masks.
    pub fn reset(&mut self) {
        self.mode = self.cfg.config;
        self.pending.clear();
        self.enabled.clear();
    }
    /// Add a signal without duplicating a pending route.
    pub fn raise(&mut self, route: Route) {
        let id = route.packed();
        if !self.pending.contains(&id) {
            self.pending.push_back(id);
        }
    }
    /// Receive route is currently unmasked.
    pub fn enabled(&self, r: Route) -> bool {
        self.enabled.contains(&r.packed())
    }
    fn peek(&self) -> Option<u32> {
        if let Some(Fault::Unexpected(id)) = self.fault {
            return Some(id);
        }
        self.pending
            .iter()
            .copied()
            .find(|id| self.enabled.contains(id))
    }
    fn clear(&mut self, id: u32) {
        if self.fault == Some(Fault::Unexpected(id)) {
            self.fault = None;
        }
        self.pending.retain(|&v| v != id);
    }
}
impl Default for Model {
    fn default() -> Self {
        Self::new(ModelConfig::default())
    }
}
impl DwordRegs for Model {
    fn read_dword(&mut self, _: &mut Ctx, o: usize) -> u32 {
        if o == CONFIG.offset {
            return self.mode;
        }
        if o == RECV_ID.offset {
            let id = self.peek().unwrap_or(u32::MAX);
            if self.mode & CLEAR_ON_RECV_RD != 0 {
                self.clear(id);
            }
            return id;
        }
        0
    }
    fn write_dword(&mut self, _: &mut Ctx, o: usize, v: u32) {
        if o == CONFIG.offset && self.fault != Some(Fault::ReadOnly) {
            self.mode = v;
        }
        if o == RECV_SIGNAL_ENABLE.offset {
            self.enabled.insert(v);
        }
        if o == RECV_SIGNAL_DISABLE.offset {
            self.enabled.remove(&v);
        }
        if o == RECV_SIGNAL_CLEAR.offset {
            self.clear(v);
        }
        if o == SEND_ID.offset {
            let r = Route::new((v >> 16) as u16, v as u16);
            self.sent.push(r);
            if self.cfg.echo {
                self.raise(r);
            }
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
        self.presence.is_present() && (self.peek().is_some())
    }
}
