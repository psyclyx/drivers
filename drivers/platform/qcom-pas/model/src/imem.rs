//! PIL memory aperture with observable size commits and one-shot bus faults.
use sim::{Ctx, Device, Presence, Width};
/// Initial PIL publication memory.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct ModelConfig {
    /// Number of packed 20-byte records.
    pub count: usize,
    /// Initial value of all bytes before host initialization.
    pub fill: u8,
}

impl Default for ModelConfig {
    fn default() -> Self {
        Self {
            count: 16,
            fill: 0xa5,
        }
    }
}
/// One-shot memory bus error.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Fault {
    /// Ignore the next write at this byte offset.
    DropWrite(usize),
}
/// Byte array independent of the driver's internal representation.
pub struct Model {
    cfg: ModelConfig,
    memory: Vec<u8>,
    presence: Presence,
    lose: Option<usize>,
    /// Snapshot of every nonempty record on the size write.
    pub commits: Vec<[u8; 20]>,
}
impl Model {
    /// Dirty memory at first boot.
    pub fn new(count: usize) -> Self {
        Self::with_config(ModelConfig {
            count,
            ..ModelConfig::default()
        })
    }
    /// Select the record capacity and power-on memory contents.
    pub fn with_config(cfg: ModelConfig) -> Self {
        let length = cfg.count * 20;
        Self {
            cfg,
            memory: vec![cfg.fill; length],
            presence: Presence::new(length),
            lose: None,
            commits: vec![],
        }
    }
    /// Reset configuration.
    pub const fn config(&self) -> ModelConfig {
        self.cfg
    }
    /// Arm a one-shot fault.
    pub fn inject(&mut self, fault: Fault) {
        let Fault::DropWrite(offset) = fault;
        self.lose = Some(offset);
    }
    /// Entire packed record as seen by the consuming firmware.
    pub fn read(&self, index: usize) -> [u8; 20] {
        self.memory[index * 20..][..20].try_into().unwrap()
    }
    /// Lose the next write at a byte offset.
    pub fn drop_write(&mut self, offset: usize) {
        self.inject(Fault::DropWrite(offset));
    }
    /// Remove the physical window.
    pub fn vanish(&mut self) {
        self.presence.vanish();
    }
}
fn check(offset: usize, width: Width) {
    assert!(offset.is_multiple_of(4));
    assert_eq!(width, Width::W32);
}
impl Device for Model {
    fn mmio_read(&mut self, _: &mut Ctx, o: usize, w: Width) -> u64 {
        check(o, w);
        self.presence.guard(o, w).unwrap_or_else(|| {
            u64::from(u32::from_le_bytes(
                self.memory[o..][..4].try_into().unwrap(),
            ))
        })
    }
    fn mmio_write(&mut self, _: &mut Ctx, o: usize, w: Width, v: u64) {
        check(o, w);
        if self.lose == Some(o) {
            self.lose = None;
            return;
        }
        if !self.presence.accepts(o, w) {
            return;
        }
        self.memory[o..][..4].copy_from_slice(&(v as u32).to_le_bytes());
        if o % 20 == 16 && v != 0 {
            self.commits.push(self.read(o / 20));
        }
    }
}
