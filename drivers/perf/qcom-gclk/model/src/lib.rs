//! The counter of a cluster, driven by virtual time.
#![forbid(unsafe_code)]
use hw::Instant;
use sim::{Ctx, Device, Presence, Width};

/// One cluster.
pub struct Model {
    presence: Presence,
    khz: u64,
    cycles: u64,
    since: Instant,
}
impl Model {
    /// A cluster that runs at this clock.
    pub const fn new(khz: u64) -> Self {
        Self {
            presence: Presence::new(8),
            khz,
            cycles: 0,
            since: Instant::from_nanos(0),
        }
    }
    fn settle(&mut self, now: Instant) {
        let ns = now.since(self.since).as_nanos() as u64;
        self.cycles += self.khz * ns / 1_000_000;
        self.since = now;
    }
    /// Change the clock. Zero is an idle cluster.
    pub fn clock(&mut self, now: Instant, khz: u64) {
        self.settle(now);
        self.khz = khz;
    }
    /// Start again from a count, as after a loss of power.
    pub fn restart(&mut self, now: Instant, cycles: u64) {
        self.settle(now);
        self.cycles = cycles;
    }
    /// Remove the block.
    pub fn vanish(&mut self) {
        self.presence.vanish();
    }
}
impl Device for Model {
    fn mmio_read(&mut self, cx: &mut Ctx, o: usize, w: Width) -> u64 {
        assert_eq!(w, Width::W64, "one access");
        self.settle(cx.now());
        self.presence.guard(o, w).unwrap_or(self.cycles)
    }
    fn mmio_write(&mut self, _: &mut Ctx, _: usize, _: Width, _: u64) {
        panic!("the counter is only read");
    }
    fn irq_asserted(&self) -> bool {
        false
    }
}
