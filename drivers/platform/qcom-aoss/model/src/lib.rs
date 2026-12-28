//! Message RAM with the always-on processor behind it, and one IPCC window
//! for its doorbell.
//!
//! The processor only looks when the doorbell rings. The model keeps
//! accesses that are not 32 bits wide, and messages rung for before the
//! channel is open, in [`Model::violations`].
#![forbid(unsafe_code)]
use core::time::Duration;
use hw::{Instant, Window, time::us};
use qcom_aoss::{
    Config, Controller,
    regs::{
        DOWN, LOCAL_CHANNEL, LOCAL_CHANNEL_ACK, LOCAL_LINK, LOCAL_LINK_ACK, LOCAL_OFFSET,
        LOCAL_SIZE, MAGIC, MAILBOX, PROTOCOL, REMOTE_CHANNEL, REMOTE_CHANNEL_ACK, REMOTE_LINK,
        REMOTE_OFFSET, REMOTE_SIZE, UP, VERSION,
    },
};
use qcom_ipcc::{Controller as Ipcc, Route, regs::SEND_ID};
use sim::{Ctx, Device, Presence, Width, regfile::DwordRegs};
use std::collections::BTreeMap;

/// Offset of the IPCC window in this model.
pub const DOORBELL: usize = 0x1000;
/// Route of the doorbell, `mboxes` of the node.
pub const ROUTE: Route = Route::new(0, 0);

/// A controller for a mapping of this model. Starts the IPCC part.
pub fn controller<M: hw::Mmio + Clone, H: hw::Hal + Clone>(
    m: M,
    h: &H,
) -> Result<Controller<M, Window<M>, H>, qcom_ipcc::Error> {
    let window = Window::new(m.clone(), DOORBELL);
    let mut ipcc = Ipcc::new(window, qcom_ipcc::Config::MPROC)?;
    ipcc.start(h)?;
    Ok(Controller::new(
        m,
        ipcc.doorbell(ROUTE)?,
        h.clone(),
        Config::SM8850,
    ))
}
/// Firmware parameters.
#[derive(Clone, Copy, Debug)]
pub struct ModelConfig {
    /// Length of the message area towards the processor.
    pub area: u32,
    /// Time until it reacts to the doorbell.
    pub latency: Duration,
}
impl Default for ModelConfig {
    fn default() -> Self {
        Self {
            area: 0x100,
            latency: us(200),
        }
    }
}
/// What the processor stops doing.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Injection {
    /// Everything.
    Dead,
    /// Opening its side of the channel.
    NoChannel,
    /// Answering our channel state.
    NoAck,
    /// Taking messages.
    Deaf,
}
/// The device.
pub struct Model {
    presence: Presence,
    cfg: ModelConfig,
    mem: BTreeMap<usize, u32>,
    due: Option<Instant>,
    fault: Option<Injection>,
    /// Messages taken, in order.
    pub messages: Vec<String>,
    /// Broken rules.
    pub violations: Vec<String>,
}
const AREA: usize = 0x200;
impl Model {
    /// Booted firmware waiting for a peer.
    pub fn new(cfg: ModelConfig) -> Self {
        let mem = BTreeMap::from([
            (MAGIC.offset, MAILBOX),
            (VERSION.offset, PROTOCOL),
            (REMOTE_LINK.offset, UP),
            (REMOTE_CHANNEL.offset, DOWN),
            (REMOTE_SIZE.offset, 0x100),
            (REMOTE_OFFSET.offset, 0x100),
            (LOCAL_SIZE.offset, cfg.area),
            (LOCAL_OFFSET.offset, AREA as u32),
        ]);
        Self {
            presence: Presence::new(DOORBELL + 0x1000),
            cfg,
            mem,
            due: None,
            fault: None,
            messages: Vec::new(),
            violations: Vec::new(),
        }
    }
    /// Set or clear a fault.
    pub fn inject(&mut self, f: Option<Injection>) {
        self.fault = f;
    }
    /// Raw register.
    pub fn register(&self, offset: usize) -> u32 {
        self.mem.get(&offset).copied().unwrap_or(0)
    }
    /// Set a raw register.
    pub fn poke(&mut self, offset: usize, v: u32) {
        self.mem.insert(offset, v);
    }
    /// Forget the channel, as in a deep sleep.
    pub fn forget(&mut self) {
        let (messages, violations) = (
            core::mem::take(&mut self.messages),
            core::mem::take(&mut self.violations),
        );
        *self = Self {
            messages,
            violations,
            ..Self::new(self.cfg)
        };
    }
    fn open(&self) -> bool {
        self.register(LOCAL_CHANNEL_ACK.offset) == UP && self.register(LOCAL_CHANNEL.offset) == UP
    }
    fn react(&mut self) {
        if self.fault == Some(Injection::Dead) {
            return;
        }
        let link = self.register(LOCAL_LINK.offset);
        self.mem.insert(LOCAL_LINK_ACK.offset, link);
        let channel = self.register(LOCAL_CHANNEL.offset);
        if link != UP || channel != UP {
            self.mem.insert(LOCAL_CHANNEL_ACK.offset, DOWN);
            self.mem.insert(REMOTE_CHANNEL.offset, DOWN);
            return;
        }
        if self.fault != Some(Injection::NoChannel) {
            self.mem.insert(REMOTE_CHANNEL.offset, UP);
        }
        if self.register(REMOTE_CHANNEL_ACK.offset) == UP && self.fault != Some(Injection::NoAck) {
            self.mem.insert(LOCAL_CHANNEL_ACK.offset, UP);
        }
        let len = self.register(AREA) as usize;
        if len != 0 && self.fault != Some(Injection::Deaf) {
            let bytes: Vec<u8> = (0..len.div_ceil(4))
                .flat_map(|i| self.register(AREA + 4 + 4 * i).to_le_bytes())
                .take(len)
                .take_while(|b| *b != 0)
                .collect();
            self.messages
                .push(String::from_utf8_lossy(&bytes).into_owned());
            self.mem.insert(AREA, 0);
        }
    }
    fn run(&mut self, now: Instant) {
        if self.due.is_some_and(|t| t <= now) {
            self.due = None;
            self.react();
        }
    }
}
impl DwordRegs for Model {
    fn read_dword(&mut self, cx: &mut Ctx, o: usize) -> u32 {
        self.run(cx.now());
        self.register(o)
    }
    fn write_dword(&mut self, cx: &mut Ctx, o: usize, v: u32) {
        self.run(cx.now());
        if o != DOORBELL + SEND_ID.offset {
            self.mem.insert(o, v);
            return;
        }
        if v != ROUTE.packed() {
            self.violations.push(format!("doorbell {v:#x}"));
        }
        if self.register(AREA) != 0 && !self.open() {
            self.violations.push("message on a closed channel".into());
        }
        let t = cx.now() + self.cfg.latency;
        self.due = Some(t);
        cx.wake_at(t);
    }
}
impl Device for Model {
    fn mmio_read(&mut self, cx: &mut Ctx, o: usize, w: Width) -> u64 {
        if w != Width::W32 {
            self.violations.push(format!("{w:?} read at {o:#x}"));
        }
        self.presence
            .guard(o, w)
            .unwrap_or_else(|| self.read_dwords(cx, o, w))
    }
    fn mmio_write(&mut self, cx: &mut Ctx, o: usize, w: Width, v: u64) {
        if w != Width::W32 {
            self.violations.push(format!("{w:?} write at {o:#x}"));
        }
        if self.presence.accepts(o, w) {
            self.write_dwords(cx, o, w, v);
        }
    }
    fn irq_asserted(&self) -> bool {
        false
    }
    fn tick(&mut self, cx: &mut Ctx) -> Option<Instant> {
        self.run(cx.now());
        self.due
    }
}
