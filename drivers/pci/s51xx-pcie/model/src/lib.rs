//! S51xx conventional MSI, type 0 configuration and posted BAR0 writes.
//! Use [`Function`] for a standalone configuration interface or mirror
//! a separate host bridge model with [`Model::mirror`].
#![forbid(unsafe_code)]
#![warn(missing_docs)]

use hw::{
    Kind, MsiMsg, PciConfig, PciId, PciKey,
    pci::{PCI_CAP_ID_MSI, PCI_COMMAND, vendor},
};
use s51xx_pcie::{Config, DState, Doorbell};
use sim::{Ctx, Device, Presence, Sim, Width, pci::ConfigBytes};

const CAP: u16 = 0x40;
const MODE: u16 = CAP + 2;
const STATUS: u16 = 0x06;
const BASE: u16 = 0x10;
const HIGH: u16 = 0x14;
const MASK: u16 = CAP + 16;
const FIXED: u16 = (4 << 1) | (1 << 7) | (1 << 8);

/// Synthetic endpoint, with a 64-bit maskable MSI capability.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct ModelConfig {
    /// Host-discovered identity including class.
    pub key: PciKey,
    /// PCI bus aperture.
    pub doorbell: Doorbell,
    /// First MSI destination.
    pub msi: MsiMsg,
    /// Log2 assigned vectors, 0 through 4.
    pub log_vectors: u8,
    /// Command word at attach.
    pub command: u16,
}
impl Default for ModelConfig {
    fn default() -> Self {
        Self {
            key: PciKey::new(PciId::new(vendor::SAMSUNG, 0xabcd)).with_class(0x07_8000),
            doorbell: Doorbell::assigned(0x2_6100_0000, 65536).expect("aligned"),
            msi: MsiMsg {
                address: 0x7_8000_1000,
                data: 0x40,
            },
            log_vectors: 2,
            command: 0x406,
        }
    }
}
impl ModelConfig {
    /// Driver settings for this test endpoint.
    pub fn driver(self) -> Config {
        let mut cfg = Config::for_pci(self.key, self.doorbell).expect("Samsung modem");
        cfg.vectors = 1u8.checked_shl(u32::from(self.log_vectors)).unwrap_or(0);
        cfg
    }
}
/// One injected fault at a time.
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq)]
pub enum Fault {
    /// Normal operation.
    #[default]
    None,
    /// Drop this many writes to PCI_COMMAND.
    Command(u8),
    /// Ignore writes to BAR0.
    Bar,
    /// Ignore writes to the MSI address.
    Address,
    /// Discard all posted notifications. Return all ones on flush.
    Reject,
    /// Accept the notification, but fail the posted-write flush.
    Ambiguous,
    /// Fail power transactions.
    Power,
}

/// The function and mapped BAR of one modem.
pub struct Model {
    cfg: ModelConfig,
    bytes: ConfigBytes,
    present: Presence,
    power: DState,
    fault: Fault,
    last: u32,
    delivered: Vec<u16>,
    violations: u32,
}
impl Default for Model {
    fn default() -> Self {
        Self::new(ModelConfig::default())
    }
}
impl Model {
    /// Synthetic PCI space with live assignment and MSI.
    pub fn new(cfg: ModelConfig) -> Self {
        let mut bytes = ConfigBytes::new()
            .with_id(cfg.key.id)
            .with_class(cfg.key.class)
            .with_subsystem(cfg.key.subsystem)
            .with_revision(cfg.key.revision);
        bytes.set16(PCI_COMMAND, cfg.command);
        bytes.set16(STATUS, 0x8000);
        bytes.set32(BASE, cfg.doorbell.base() as u32 | 4);
        bytes.set32(HIGH, (cfg.doorbell.base() >> 32) as u32);
        let body = (FIXED | 1 | (u16::from(cfg.log_vectors & 7) << 4)).to_le_bytes();
        assert_eq!(
            u16::from(bytes.add_capability(PCI_CAP_ID_MSI, 24, &body)),
            CAP
        );
        bytes.set32(CAP + 4, cfg.msi.address as u32);
        bytes.set32(CAP + 8, (cfg.msi.address >> 32) as u32);
        bytes.set16(CAP + 12, cfg.msi.data as u16);
        let bytes_in_bar = usize::try_from(cfg.doorbell.size()).unwrap_or(usize::MAX);
        Self {
            cfg,
            bytes,
            present: Presence::new(bytes_in_bar),
            power: DState::D0,
            fault: Fault::None,
            last: 0,
            delivered: Vec::new(),
            violations: 0,
        }
    }
    /// Model settings.
    pub const fn config(&self) -> ModelConfig {
        self.cfg
    }
    /// Replace the active fault.
    pub fn inject(&mut self, f: Fault) {
        self.fault = f;
    }
    /// Fail all subsequent reads and discard writes.
    pub fn vanish(&mut self) {
        self.present.vanish();
    }
    /// Accepted notifications in order.
    pub fn delivered(&self) -> &[u16] {
        &self.delivered
    }
    /// Invalid accesses and D3 requests with an active function.
    pub const fn violations(&self) -> u32 {
        self.violations
    }
    /// Current power state.
    pub const fn state(&self) -> DState {
        self.power
    }
    /// Model a full loss of writable configuration in D3. An enabled
    /// function entering D3 violates the host protocol.
    pub fn power(&mut self, state: DState) -> Result<(), Kind> {
        if !self.present.accepts(0, Width::W32) {
            return Err(Kind::Gone);
        }
        if self.fault == Fault::Power {
            return Err(Kind::Device);
        }
        if state == DState::D3Hot {
            if self.bytes.get16(PCI_COMMAND) & 7 != 0 || self.bytes.get16(MODE) & 1 != 0 {
                self.violations += 1;
                return Err(Kind::Invalid);
            }
            self.bytes.set16(PCI_COMMAND, 0);
            self.bytes.set32(BASE, 4);
            self.bytes.set32(HIGH, 0);
            self.bytes.set16(MODE, FIXED);
            for off in [4, 8, 12, 16] {
                self.bytes.set32(CAP + off, 0);
            }
            self.last = 0;
        }
        self.power = state;
        Ok(())
    }
    /// Mirror an externally modelled function's command and BAR for
    /// independent verification of its decode on the data path.
    pub fn mirror(&mut self, c: &(impl PciConfig + ?Sized)) {
        for off in [BASE, HIGH] {
            self.bytes.set32(off, c.read32(off));
        }
        self.bytes.set16(PCI_COMMAND, c.read16(PCI_COMMAND));
        if let Some(msi) = c.find_capability(PCI_CAP_ID_MSI) {
            let control = msi.read16(c, 2);
            self.bytes.set16(MODE, FIXED | (control & 0x71));
            self.bytes.set32(CAP + 4, msi.read32(c, 4));
            let data = if control & 0x80 != 0 {
                self.bytes.set32(CAP + 8, msi.read32(c, 8));
                12
            } else {
                self.bytes.set32(CAP + 8, 0);
                8
            };
            self.bytes.set16(CAP + 12, msi.read16(c, data));
            self.bytes.set32(
                MASK,
                if control & 0x100 != 0 {
                    msi.read32(c, data + 4)
                } else {
                    0
                },
            );
        } else {
            self.bytes.set16(MODE, FIXED);
        }
    }
    /// Produce an enabled, unmasked MSI with the live programmed value.
    pub fn message(&self, index: u8) -> Option<MsiMsg> {
        let control = self.bytes.get16(MODE);
        if !self.present.accepts(0, Width::W32)
            || self.power != DState::D0
            || self.bytes.get16(PCI_COMMAND) & 4 == 0
            || control & 1 == 0
            || index >= 16
            || index >= 1 << ((control >> 4) & 7)
            || self.bytes.get32(MASK) & (1 << index) != 0
        {
            return None;
        }
        Some(MsiMsg {
            address: u64::from(self.bytes.get32(CAP + 4))
                | (u64::from(self.bytes.get32(CAP + 8)) << 32),
            data: u32::from(self.bytes.get16(CAP + 12)) | u32::from(index),
        })
    }
    fn decode(&self, offset: usize, width: Width) -> bool {
        self.power == DState::D0
            && offset == self.cfg.doorbell.offset() as usize
            && width == Width::W32
            && self.bytes.get16(PCI_COMMAND) & 6 == 6
            && self.bytes.get32(BASE) == (self.cfg.doorbell.base() as u32 | 4)
            && self.bytes.get32(HIGH) == (self.cfg.doorbell.base() >> 32) as u32
    }
    fn config_read(&self, offset: u16) -> u32 {
        if !self.present.accepts(0, Width::W32) {
            return u32::MAX;
        }
        self.bytes.get32(offset)
    }
    fn config_write(&mut self, offset: u16, value: u32) {
        if !self.present.accepts(0, Width::W32) {
            return;
        }
        match offset {
            PCI_COMMAND => {
                if let Fault::Command(n) = self.fault
                    && n > 0
                {
                    self.fault = Fault::Command(n - 1);
                    return;
                }
                self.bytes.set16(PCI_COMMAND, value as u16);
                let clear = (value >> 16) as u16 & 0xf900;
                self.bytes.set16(STATUS, self.bytes.get16(STATUS) & !clear);
            }
            BASE | HIGH if self.fault == Fault::Bar => {}
            BASE => self
                .bytes
                .set32(BASE, (value & !(self.cfg.doorbell.size() - 1) as u32) | 4),
            CAP => self
                .bytes
                .set16(MODE, FIXED | ((value >> 16) as u16 & 0x71)),
            addr if addr == CAP + 4 && self.fault == Fault::Address => {}
            _ => self.bytes.set32(offset, value),
        }
    }
}
impl Device for Model {
    fn mmio_read(&mut self, _: &mut Ctx, offset: usize, width: Width) -> u64 {
        if let Some(v) = self.present.guard(offset, width) {
            return v;
        }
        if !self.decode(offset, width) {
            self.violations += 1;
            return width.mask();
        }
        if matches!(self.fault, Fault::Reject | Fault::Ambiguous) {
            return width.mask();
        }
        u64::from(self.last)
    }
    fn mmio_write(&mut self, _: &mut Ctx, offset: usize, width: Width, value: u64) {
        if !self.present.accepts(offset, width) {
            return;
        }
        if !self.decode(offset, width) || value >> 16 != 1 {
            self.violations += 1;
            return;
        }
        if self.fault != Fault::Reject {
            self.last = value as u32;
            self.delivered.push(value as u16);
        }
    }
}

/// PCI configuration adapter for the endpoint.
#[derive(Clone)]
pub struct Function(pub Sim<Model>);
impl PciConfig for Function {
    fn read32(&self, offset: u16) -> u32 {
        self.0.with_device(|m, _| m.config_read(offset))
    }
    fn write32(&self, offset: u16, value: u32) {
        self.0.with_device(|m, _| m.config_write(offset, value));
    }
}
