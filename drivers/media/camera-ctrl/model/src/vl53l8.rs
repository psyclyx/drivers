//! Independently framed SPI range target. The test owns the result
//! contents and controls each update. No optical or firmware simulation.

mod report;
pub use report::{Echo, Report, Zone};
use sim::Presence;

/// Page-zero ID bytes presented to the host.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct ModelConfig {
    /// Device family.
    pub id: u8,
    /// Hardware revision.
    pub revision: u8,
}
impl Default for ModelConfig {
    fn default() -> Self {
        Self {
            id: 0xf0,
            revision: 0x0c,
        }
    }
}

/// Device events, independent of the SPI host.
#[derive(Debug)]
pub enum Fault {
    /// Replace the result after exactly this many more result bytes
    /// (including status bytes), even within a message.
    ReplaceAfter(usize, Vec<u8>),
    /// Return an application status error until the next publication.
    Status(u8),
}

/// A single SPI target, including the page latch and command decoder.
pub struct Model {
    cfg: ModelConfig,
    presence: Presence,
    page: u8,
    offset: u16,
    length: usize,
    selecting: Option<u8>,
    violations: usize,
    result: Vec<u8>,
    replacement: Option<(usize, Vec<u8>)>,
    irq: bool,
}
impl Model {
    /// Begin on the result page, with no completed frame.
    pub fn new(cfg: ModelConfig) -> Self {
        Self {
            cfg,
            presence: Presence::new(0),
            page: 2,
            offset: 0,
            length: 0,
            selecting: None,
            violations: 0,
            result: vec![255, 0, 0, 0],
            replacement: None,
            irq: false,
        }
    }
    /// Identity configuration.
    pub const fn config(&self) -> &ModelConfig {
        &self.cfg
    }
    /// Currently selected page.
    pub const fn page(&self) -> u8 {
        self.page
    }
    /// Unexpected addresses, writes or nonzero dummy bytes.
    pub const fn violations(&self) -> usize {
        self.violations
    }
    /// Set the result window and assert the simulated ready line.
    /// Allows arbitrary malformed frames for decoder tests.
    pub fn publish(&mut self, raw: Vec<u8>) {
        self.result = raw;
        self.irq = true;
    }
    /// End the synthetic ready pulse. Its length is externally controlled.
    pub fn release_irq(&mut self) {
        self.irq = false;
    }
    /// Cause later exchanges to return all ones.
    pub fn vanish(&mut self) {
        self.presence.vanish();
    }
    /// Apply a fault or schedule a race with the reader.
    pub fn inject(&mut self, fault: Fault) {
        match fault {
            Fault::Status(code) => self.publish(vec![0, 0, code, 0x80]),
            Fault::ReplaceAfter(n, raw) => self.replacement = Some((n, raw)),
        }
    }

    fn read(&mut self) -> u8 {
        if self.offset == 0x7fff {
            return self.page;
        }
        if self.page == 0 {
            return match self.offset {
                0 => self.cfg.id,
                1 => self.cfg.revision,
                _ => {
                    self.violations += 1;
                    0
                }
            };
        }
        if let Some((remaining, _)) = &mut self.replacement {
            if *remaining == 0 {
                let (_, next) = self.replacement.take().unwrap();
                self.publish(next);
            } else {
                *remaining -= 1;
            }
        }
        self.result
            .get(usize::from(self.offset))
            .copied()
            .unwrap_or(0)
    }
}
impl spi_model::Target for Model {
    fn select(&mut self) {
        self.length = 0;
        self.offset = 0;
        self.selecting = None;
    }
    fn exchange(&mut self, byte: u8) -> u8 {
        if !self.presence.is_present() {
            return 0xff;
        }
        self.length += 1;
        if self.length <= 2 {
            // DS14161 section 5, MISO mirrors the two command bytes.
            self.offset = (self.offset << 8) | u16::from(byte);
            return byte;
        }
        if self.offset & 0x8000 != 0 {
            if self.offset == 0xffff && self.length == 3 && matches!(byte, 0 | 2) {
                self.selecting = Some(byte);
            } else {
                self.violations += 1;
                self.selecting = None;
            }
            return 0;
        }
        if byte != 0 {
            self.violations += 1;
        }
        let value = self.read();
        self.offset = self.offset.wrapping_add(1);
        value
    }
    fn deselect(&mut self) {
        if let Some(page) = self.selecting.take()
            && self.presence.is_present()
        {
            self.page = page;
        }
    }
    fn irq_asserted(&self) -> bool {
        self.irq && self.presence.is_present()
    }
}
