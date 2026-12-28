//! The engine's side of the mailbox. It acts when the doorbell rings,
//! from the bytes in shared memory alone.
#![forbid(unsafe_code)]
use hw::BusAddr;
use qcom_ipcc::{
    Route,
    regs::{CONFIG, SEND_ID},
};
use qcom_tme::wire::{DOWN, MAGIC, UP, desc};
use sim::{Bus, Ctx, Device, Presence, Width, regfile::DwordRegs};
use std::collections::VecDeque;

/// The engine's route on the SM8850.
pub const ROUTE: Route = Route::new(16, 0);
/// Bytes of the shared item in this model.
pub const LEN: usize = 0x900;

/// Layout the engine publishes.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct ModelConfig {
    /// Offset and size of the engine's mailbox.
    pub theirs: (u32, u32),
    /// Offset and size of the mailbox for requests.
    pub ours: (u32, u32),
}
impl Default for ModelConfig {
    fn default() -> Self {
        Self {
            theirs: (64, 1044),
            ours: (1108, 1044),
        }
    }
}

/// Misbehavior.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Fault {
    /// Ignore the doorbell.
    Deaf,
    /// Take messages, but keep the answers until [`Model::release`].
    Slow,
    /// Leave messages in the mailbox.
    Full,
    /// Claim this length for the next answer.
    Length(u32),
    /// Acknowledge the channel without opening it.
    Shy,
}

/// The engine behind the IPCC window.
pub struct Model {
    cfg: ModelConfig,
    presence: Presence,
    base: Option<u64>,
    answers: VecDeque<Vec<u8>>,
    /// Current misbehavior.
    pub fault: Option<Fault>,
    /// Requests without their header, with padding.
    pub requests: Vec<Vec<u8>>,
    /// How to answer. The default echoes the request.
    pub handler: fn(&[u8]) -> Vec<u8>,
}
impl Default for Model {
    fn default() -> Self {
        Self::new(ModelConfig::default())
    }
}
impl Model {
    /// An engine that has not booted.
    #[must_use]
    pub fn new(cfg: ModelConfig) -> Self {
        Self {
            cfg,
            presence: Presence::new(0x3c),
            base: None,
            answers: VecDeque::new(),
            fault: None,
            requests: vec![],
            handler: <[u8]>::to_vec,
        }
    }
    /// Published layout.
    #[must_use]
    pub const fn config(&self) -> ModelConfig {
        self.cfg
    }
    /// Remove the doorbell.
    pub fn vanish(&mut self) {
        self.presence.vanish();
    }
    /// Publish the descriptor at `base`.
    pub fn boot(&mut self, bus: &mut Bus, base: BusAddr) {
        self.base = Some(base.0);
        let (theirs, ours) = (self.cfg.theirs, self.cfg.ours);
        for (at, v) in [
            (desc::VERSION, 1),
            (desc::REMOTE + desc::LINK, UP),
            (desc::REMOTE + desc::LINK_ACK, DOWN),
            (desc::REMOTE + desc::CHANNEL, DOWN),
            (desc::REMOTE + desc::CHANNEL_ACK, DOWN),
            (desc::REMOTE + desc::OFFSET, theirs.0),
            (desc::REMOTE + desc::SIZE, theirs.1),
            (desc::LOCAL + desc::OFFSET, ours.0),
            (desc::LOCAL + desc::SIZE, ours.1),
            (desc::MAGIC, MAGIC),
        ] {
            self.put(bus, at, v);
        }
    }
    fn at(&self, offset: usize) -> BusAddr {
        BusAddr(self.base.unwrap() + offset as u64)
    }
    fn get(&self, bus: &Bus, offset: usize) -> u32 {
        bus.read_u32_le(self.at(offset))
    }
    fn put(&self, bus: &mut Bus, offset: usize, v: u32) {
        bus.write(self.at(offset), &v.to_le_bytes());
    }
    /// Close the channel from this side.
    pub fn hang_up(&mut self, bus: &mut Bus) {
        self.put(bus, desc::REMOTE + desc::CHANNEL, DOWN);
    }
    /// Deliver the next answer that was held back.
    pub fn release(&mut self, bus: &mut Bus) {
        let theirs = self.cfg.theirs.0 as usize;
        if self.get(bus, theirs) == 0
            && let Some(a) = self.answers.pop_front()
        {
            let mut data = vec![0; 12];
            data.extend(a);
            let mut len = data.len() as u32;
            if let Some(Fault::Length(n)) = self.fault {
                self.fault = None;
                len = n;
            }
            bus.write(self.at(theirs + 4), &data);
            self.put(bus, theirs, len);
        }
    }
    fn react(&mut self, bus: &mut Bus) {
        if self.base.is_none() || self.fault == Some(Fault::Deaf) {
            return;
        }
        let (local, remote) = (desc::LOCAL, desc::REMOTE);
        if self.get(bus, local + desc::LINK) == UP && self.get(bus, remote + desc::LINK_ACK) == UP {
            self.put(bus, local + desc::LINK_ACK, UP);
        }
        let channel = self.get(bus, local + desc::CHANNEL);
        self.put(bus, local + desc::CHANNEL_ACK, channel);
        if channel != UP {
            return;
        }
        if self.fault != Some(Fault::Shy) {
            self.put(bus, remote + desc::CHANNEL, UP);
        }
        let ours = self.cfg.ours.0 as usize;
        let len = self.get(bus, ours) as usize;
        if len != 0 && self.fault != Some(Fault::Full) {
            assert!(len.is_multiple_of(4) && len > 8 && len + 4 <= self.cfg.ours.1 as usize);
            let mut data = vec![0; len];
            bus.read(self.at(ours + 4), &mut data);
            assert_eq!(data[..8], [0; 8]);
            self.answers.push_back((self.handler)(&data[8..]));
            self.requests.push(data[8..].to_vec());
            self.put(bus, ours, 0);
        }
        if self.fault != Some(Fault::Slow) {
            self.release(bus);
        }
    }
}
impl DwordRegs for Model {
    fn read_dword(&mut self, _: &mut Ctx, o: usize) -> u32 {
        assert_eq!(o, CONFIG.offset);
        0
    }
    fn write_dword(&mut self, cx: &mut Ctx, o: usize, v: u32) {
        if o == SEND_ID.offset {
            assert_eq!(v, ROUTE.packed());
            self.react(cx.bus());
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
