//! Retained memory across independent boot sessions.
#![forbid(unsafe_code)]
use ramoops::{
    Config,
    regs::{DATA, SIG, SIZE, START},
    wire::MAGIC,
};
use sim::{Ctx, Device, Presence, Width, regfile::DwordRegs};

/// Size and power-on pattern of the whole memory window.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct ModelConfig {
    /// Bytes in the mapping.
    pub bytes: usize,
    /// Initial byte value.
    pub fill: u8,
}
impl Default for ModelConfig {
    fn default() -> Self {
        Self {
            bytes: 128,
            fill: 0,
        }
    }
}
/// Memory disturbances. Word offsets are relative to the whole mapping.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Fault {
    /// Drop the next write to the selected dword.
    Ignore(usize),
    /// Replace a word immediately.
    Word(usize, u32),
    /// A competing producer updates a word on the next read of a given dword.
    Change {
        /// Access that publishes the change.
        after: usize,
        /// Dword to change.
        offset: usize,
        /// Replacement value.
        value: u32,
    },
    /// Cancel a pending disturbance.
    Recover,
}
/// Byte-addressable memory with little-endian aligned dword accesses.
pub struct Model {
    cfg: ModelConfig,
    presence: Presence,
    data: Vec<u8>,
    fault: Option<Fault>,
}
impl Default for Model {
    fn default() -> Self {
        Self::new(ModelConfig::default())
    }
}
impl Model {
    /// Cold memory.
    pub fn new(cfg: ModelConfig) -> Self {
        let data = vec![cfg.fill; cfg.bytes];
        Self {
            cfg,
            presence: Presence::new(cfg.bytes),
            data,
            fault: None,
        }
    }
    /// Warm reset, preserving the exact bytes left in RAM.
    pub fn retained(data: Vec<u8>) -> Self {
        let cfg = ModelConfig {
            bytes: data.len(),
            fill: 0,
        };
        Self {
            cfg,
            presence: Presence::new(data.len()),
            data,
            fault: None,
        }
    }
    /// Mapping supplied at creation.
    pub const fn config(&self) -> ModelConfig {
        self.cfg
    }
    /// Raw bytes for inspection or reuse at the next boot.
    pub fn image(&self) -> &[u8] {
        &self.data
    }
    /// Seed the image from one prior-boot write without using the driver's
    /// cursor or write planner. Returns false for an invalid zone.
    pub fn seed(&mut self, cfg: Config, bytes: &[u8]) -> bool {
        let Some(end) = cfg.offset.checked_add(cfg.bytes) else {
            return false;
        };
        let Some(zone) = self.data.get_mut(cfg.offset..end) else {
            return false;
        };
        if zone.len() <= DATA.offset || zone.len() - DATA.offset > i32::MAX as usize {
            return false;
        }
        let n = zone.len() - DATA.offset;
        let keep = bytes.len().min(n);
        zone[SIG.offset..START.offset].copy_from_slice(&(MAGIC ^ cfg.salt).to_le_bytes());
        zone[START.offset..SIZE.offset].copy_from_slice(&((keep % n) as u32).to_le_bytes());
        zone[SIZE.offset..DATA.offset].copy_from_slice(&(keep as u32).to_le_bytes());
        zone[DATA.offset..DATA.offset + keep].copy_from_slice(&bytes[bytes.len() - keep..]);
        true
    }

    /// Schedule a fault.
    pub fn inject(&mut self, fault: Fault) {
        match fault {
            Fault::Recover => self.fault = None,
            Fault::Word(o, v) => self.store(o, v),
            _ => self.fault = Some(fault),
        }
    }
    /// Lose the retained window.
    pub fn vanish(&mut self) {
        self.presence.vanish();
    }
    fn store(&mut self, o: usize, v: u32) {
        if let Some(dst) = self.data.get_mut(o..) {
            let n = dst.len().min(4);
            dst[..n].copy_from_slice(&v.to_le_bytes()[..n]);
        }
    }
}
impl DwordRegs for Model {
    fn read_dword(&mut self, _: &mut Ctx, o: usize) -> u32 {
        let mut data = [0u8; 4];
        let bytes = &self.data[o..];
        let n = bytes.len().min(4);
        data[..n].copy_from_slice(&bytes[..n]);
        if let Some(Fault::Change {
            after,
            offset,
            value,
        }) = self.fault
            && o == after
        {
            self.fault = None;
            self.store(offset, value);
        }
        u32::from_le_bytes(data)
    }
    fn write_dword(&mut self, _: &mut Ctx, o: usize, v: u32) {
        if self.fault == Some(Fault::Ignore(o)) {
            self.fault = None;
            return;
        }
        self.store(o, v);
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
