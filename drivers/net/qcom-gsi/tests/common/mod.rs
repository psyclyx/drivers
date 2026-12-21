//! Synthetic AP contexts.
#![allow(dead_code, unreachable_pub)]
use hw::{Bound, DmaBuffer, Segment, time::us};
use qcom_gsi::{
    Buffers, Channel, ChannelKind, Config, Controller, EventRing, Queues, RingBuffers, Slot,
};
use qcom_gsi_model::Model;
use sim::{Sim, SimDma, SimMmio};
pub type S = Sim<Model>;
pub type Ap = Controller<SimMmio<Model>>;
pub type Group<'a, const N: usize = 1> = Queues<'a, SimMmio<Model>, SimDma<Model>, N>;
pub fn config() -> Config {
    let mut c = Config::LINUX;
    c.timeouts.command = Bound::new(us(50), us(10));
    c.timeouts.firmware = c.timeouts.command;
    c
}
pub fn boot(s: &S) -> Ap {
    let mut c = Controller::new(s.mmio(), config());
    s.run(c.handoff(s)).unwrap();
    c
}
pub fn ring<'a>(
    s: &S,
    id: u8,
    kind: ChannelKind,
    slots: &'a mut [Slot],
) -> RingBuffers<'a, SimDma<Model>> {
    let bytes = slots.len() * 16;
    let count = (slots.len() / 2).min(64) as u8;
    RingBuffers {
        channel: Channel::new(id, kind, count),
        ring: s.alloc(bytes, bytes as u64),
        slots,
    }
}
pub fn open<'a>(s: &S, c: &mut Ap, kind: ChannelKind, slots: &'a mut [Slot]) -> Group<'a> {
    let buffers = Buffers {
        channels: [ring(s, 3, kind, slots)],
        events: s.alloc(128, 128),
        update: None,
    };
    let mut q = Queues::new(s.mmio(), EventRing::new(5), buffers).unwrap();
    s.run(c.setup(s, &mut q)).unwrap();
    s.run(c.start(s, &mut q)).unwrap();
    q
}
pub fn bytes(s: &S, data: &[u8]) -> Segment {
    let mut b = s.alloc(data.len(), 4);
    b.write_bytes(0, data);
    b.sync_for_device(0, data.len());
    Segment::new(b.bus_addr(), data.len() as u32)
}
pub fn once(f: impl Future) {
    let mut pinned = core::pin::pin!(f);
    let mut cx = core::task::Context::from_waker(core::task::Waker::noop());
    assert!(pinned.as_mut().poll(&mut cx).is_pending());
}
