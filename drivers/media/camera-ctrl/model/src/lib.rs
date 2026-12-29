//! Sparse byte-addressed camera target on either I²C or four-wire SPI.
//! The device decodes the address phase independently, exposes a FIFO
//! port, can change registers on a clock edge and tracks confirmed bytes.

#![forbid(unsafe_code)]
#![warn(missing_docs)]

pub mod lens;
pub mod sensor;
pub mod vl53l8;
use camera_ctrl::Width;
use hw::Instant;
use sim::Presence;
use std::collections::{BTreeMap, VecDeque};

/// Device-side framing.
#[derive(Debug, Clone, Copy)]
pub struct ModelConfig {
    /// Register-address phase width.
    pub offset: Width,
    /// Optional data port. A message starting there pushes or pops
    /// bytes without changing the address.
    pub fifo: Option<u32>,
    /// Value returned by unpopulated registers.
    pub reset: u8,
}
impl Default for ModelConfig {
    fn default() -> Self {
        Self {
            offset: Width::U16,
            fifo: None,
            reset: 0,
        }
    }
}

/// Single-use faults and asynchronous target events.
#[derive(Debug, Clone, Copy)]
pub enum Fault {
    /// NACK an I²C read at this offset.
    Read(u32),
    /// Reject an I²C data byte after the given number of successful writes.
    RejectAfter(usize),
    /// NACK the address of the next writes, this many.
    Refuse(usize),
    /// Lose the next write to the given offset, leaving ACK asserted.
    Discard(u32),
    /// Change a register when the I²C adapter next ticks at or after the deadline.
    Change {
        /// Absolute deadline.
        at: Instant,
        /// Byte address.
        offset: u32,
        /// Replacement.
        value: u8,
    },
}

/// A camera peripheral with independently decoded SPI direction and
/// repeated START behavior. Supports sparse 32-bit offsets.
pub struct CameraModel {
    cfg: ModelConfig,
    bytes: BTreeMap<u32, u8>,
    queue: VecDeque<u8>,
    writes: Vec<(u32, u8)>,
    reads: Vec<u32>,
    pointer: u32,
    remaining: u8,
    port: bool,
    write: bool,
    presence: Presence,
    read_fault: Option<u32>,
    discard: Option<u32>,
    reject: Option<usize>,
    refusals: usize,
    change: Option<(Instant, u32, u8)>,
}

impl CameraModel {
    /// Powered target in reset state.
    #[must_use]
    pub fn new(cfg: ModelConfig) -> Self {
        Self {
            cfg,
            bytes: BTreeMap::new(),
            queue: VecDeque::new(),
            writes: Vec::new(),
            reads: Vec::new(),
            pointer: 0,
            remaining: 0,
            port: false,
            write: false,
            presence: Presence::new(0),
            read_fault: None,
            discard: None,
            reject: None,
            refusals: 0,
            change: None,
        }
    }
    /// Device framing.
    #[must_use]
    pub const fn config(&self) -> &ModelConfig {
        &self.cfg
    }
    /// Lose the target on either bus.
    pub fn vanish(&mut self) {
        self.presence.vanish();
    }
    /// Inject one failure or timing change.
    pub fn inject(&mut self, f: Fault) {
        match f {
            Fault::Read(offset) => self.read_fault = Some(offset),
            Fault::RejectAfter(n) => self.reject = Some(n),
            Fault::Refuse(writes) => self.refusals = writes,
            Fault::Discard(offset) => self.discard = Some(offset),
            Fault::Change { at, offset, value } => self.change = Some((at, offset, value)),
        }
    }
    /// Preload bytes, independent of wire transactions.
    pub fn load(&mut self, offset: u32, bytes: &[u8]) {
        for (i, &b) in bytes.iter().enumerate() {
            self.bytes.insert(offset.wrapping_add(i as u32), b);
        }
    }
    /// Inspect a byte without bus effects.
    #[must_use]
    pub fn byte(&self, offset: u32) -> u8 {
        self.bytes.get(&offset).copied().unwrap_or(self.cfg.reset)
    }
    /// Wire data writes in arrival order.
    #[must_use]
    pub fn writes(&self) -> &[(u32, u8)] {
        &self.writes
    }
    /// Addresses of bytes requested by the controller.
    #[must_use]
    pub fn reads(&self) -> &[u32] {
        &self.reads
    }
    /// Current FIFO depth.
    #[must_use]
    pub fn queued(&self) -> usize {
        self.queue.len()
    }

    fn begin(&mut self) {
        self.pointer = 0;
        self.remaining = self.cfg.offset as u8;
        self.port = false;
    }
    fn address(&mut self, b: u8) {
        self.pointer = (self.pointer << 8) | u32::from(b);
        self.remaining -= 1;
        self.port = self.remaining == 0 && self.cfg.fifo == Some(self.pointer);
    }
    fn put(&mut self, b: u8) {
        let offset = self.pointer;
        self.writes.push((offset, b));
        if !self.port {
            self.pointer = self.pointer.wrapping_add(1);
        }
        if self.discard == Some(offset) {
            self.discard = None;
        } else if self.port {
            self.queue.push_back(b);
        } else {
            self.bytes.insert(offset, b);
        }
    }
    fn get(&mut self) -> u8 {
        if !self.presence.is_present() {
            return 0xff;
        }
        self.reads.push(self.pointer);
        if self.port {
            return self.queue.pop_front().unwrap_or(0xff);
        }
        let value = self.byte(self.pointer);
        self.pointer = self.pointer.wrapping_add(1);
        value
    }
}
impl i2c_model::Target for CameraModel {
    fn start(&mut self, read: bool) -> bool {
        if !self.presence.is_present() {
            return false;
        }
        if !read && self.refusals > 0 {
            self.refusals -= 1;
            return false;
        }
        if !read {
            self.begin();
        } else if self.read_fault == Some(self.pointer) {
            self.read_fault = None;
            return false;
        }
        self.remaining == 0 || !read
    }
    fn write(&mut self, b: u8) -> bool {
        if !self.presence.is_present() {
            return false;
        }
        if self.remaining > 0 {
            self.address(b);
        } else {
            if self.reject == Some(0) {
                self.reject = None;
                return false;
            }
            if let Some(left) = &mut self.reject {
                *left -= 1;
            }
            self.put(b);
        }
        true
    }
    fn read(&mut self) -> u8 {
        self.get()
    }
    fn stop(&mut self) {
        self.remaining = 0;
    }
    fn tick(&mut self, now: Instant) -> Option<Instant> {
        let (at, offset, value) = self.change?;
        if now < at {
            return Some(at);
        }
        self.change = None;
        self.bytes.insert(offset, value);
        None
    }
}

impl spi_model::Target for CameraModel {
    fn select(&mut self) {
        self.begin();
    }
    fn exchange(&mut self, b: u8) -> u8 {
        if !self.presence.is_present() {
            return 0xff;
        }
        if self.remaining > 0 {
            if self.remaining == self.cfg.offset as u8 {
                self.write = b & 0x80 != 0;
                self.address(b & 0x7f);
            } else {
                self.address(b);
            }
            0
        } else if self.write {
            self.put(b);
            0
        } else {
            self.get()
        }
    }
    fn deselect(&mut self) {
        self.remaining = 0;
    }
}
