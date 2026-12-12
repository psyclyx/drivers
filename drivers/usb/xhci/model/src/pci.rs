//! The xHC's PCI configuration space, with the two chipset mechanisms
//! Linux drives through it (`drivers/usb/host/pci-quirks.c`):
//!
//! * Intel port routing: `USB3PRM`/`USB2PRM` are read-only masks of the
//!   ports the OS may move; `USB3_PSSEN`/`XUSB2PR` keep only bits inside
//!   their mask.
//! * The ASMedia indirect write: writing the control register's write bit
//!   latches the two data dwords as one transfer and keeps the bit set for
//!   a configurable number of reads (or forever).
//!
//! Everything else is plain bytes ([`ConfigBytes`]). Offsets come from the
//! driver's `regs`; the behaviour is the chipset's, written here.

use std::cell::{Cell, RefCell};

use hw::{PciConfig, PciId};
use sim::pci::ConfigBytes;
use xhci::regs::asmedia::{
    ASMT_CONTROL_REG, ASMT_CONTROL_WRITE_BIT, ASMT_DATA_WRITE0_REG, ASMT_DATA_WRITE1_REG,
};
use xhci::regs::intel_ports::{
    USB_INTEL_USB2PRM, USB_INTEL_USB3_PSSEN, USB_INTEL_USB3PRM, USB_INTEL_XUSB2PR,
};

/// What the function looks like.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct PciParams {
    /// Vendor/device.
    pub id: PciId,
    /// Subsystem vendor/device.
    pub subsystem: PciId,
    /// `USB3PRM`: SuperSpeed terminations the OS may enable.
    pub usb3prm: u32,
    /// `USB2PRM`: USB 2.0 ports the OS may route to xHCI.
    pub usb2prm: u32,
    /// Reads of the ASMedia control register that still show the write
    /// bit after a transfer starts; `None` never clears it.
    pub asmedia_busy_reads: Option<u32>,
}

impl PciParams {
    /// A function with id `id`, no routable ports, transfers that finish
    /// after two looks.
    #[must_use]
    pub const fn new(id: PciId) -> Self {
        Self {
            id,
            subsystem: PciId::new(0, 0),
            usb3prm: 0,
            usb2prm: 0,
            asmedia_busy_reads: Some(2),
        }
    }
}

/// The configuration space (`&self` everywhere, as [`PciConfig`] wants).
#[derive(Debug, Clone)]
pub struct XhciPciConfig {
    params: PciParams,
    bytes: ConfigBytes,
    pssen: Cell<u32>,
    xusb2pr: Cell<u32>,
    /// Looks left with the write bit set; `u32::MAX` is forever.
    busy: Cell<u32>,
    transfers: RefCell<Vec<(u32, u32)>>,
    gone: Cell<bool>,
    /// Accesses left before the function vanishes.
    vanish_in: Cell<Option<u32>>,
}

impl XhciPciConfig {
    /// A function as `params` says, class `0x0c0330` (xHCI).
    #[must_use]
    pub fn new(params: PciParams) -> Self {
        Self {
            bytes: ConfigBytes::new()
                .with_id(params.id)
                .with_subsystem(params.subsystem)
                .with_class(0x0c_0330),
            params,
            pssen: Cell::new(0),
            xusb2pr: Cell::new(0),
            busy: Cell::new(0),
            transfers: RefCell::new(Vec::new()),
            gone: Cell::new(false),
            vanish_in: Cell::new(None),
        }
    }
    /// The function leaves the bus: every read is all ones from now on.
    pub fn vanish(&self) {
        self.gone.set(true);
    }
    /// The function leaves the bus at its `n`th access from now (0: the
    /// next one), for surprise-removal sweeps.
    pub fn vanish_after(&self, n: u32) {
        self.vanish_in.set(Some(n));
    }
    /// Count one access; whether the function is gone for it.
    fn gone_now(&self) -> bool {
        if let Some(n) = self.vanish_in.get() {
            if n == 0 {
                self.gone.set(true);
                self.vanish_in.set(None);
            } else {
                self.vanish_in.set(Some(n - 1));
            }
        }
        self.gone.get()
    }
    /// `USB3_PSSEN` as the chipset holds it.
    #[must_use]
    pub fn pssen(&self) -> u32 {
        self.pssen.get()
    }
    /// `XUSB2PR` as the chipset holds it.
    #[must_use]
    pub fn xusb2pr(&self) -> u32 {
        self.xusb2pr.get()
    }
    /// Every ASMedia transfer started: `(DATA_WRITE0, DATA_WRITE1)`.
    #[must_use]
    pub fn asmedia_transfers(&self) -> Vec<(u32, u32)> {
        self.transfers.borrow().clone()
    }
    /// A look at the control register: the write bit while a transfer is
    /// in progress.
    fn control_read(&self) -> u8 {
        let b = self.busy.get();
        if b == 0 {
            return 0;
        }
        if b != u32::MAX {
            self.busy.set(b - 1);
        }
        ASMT_CONTROL_WRITE_BIT
    }
    fn control_write(&self, v: u8) {
        if v & ASMT_CONTROL_WRITE_BIT == 0 {
            return;
        }
        self.transfers.borrow_mut().push((
            self.bytes.read32(ASMT_DATA_WRITE0_REG),
            self.bytes.read32(ASMT_DATA_WRITE1_REG),
        ));
        self.busy
            .set(self.params.asmedia_busy_reads.unwrap_or(u32::MAX));
    }
}

impl PciConfig for XhciPciConfig {
    fn read32(&self, offset: u16) -> u32 {
        if self.gone_now() {
            return u32::MAX;
        }
        match offset & !3 {
            USB_INTEL_USB3PRM => self.params.usb3prm,
            USB_INTEL_USB2PRM => self.params.usb2prm,
            USB_INTEL_USB3_PSSEN => self.pssen.get(),
            USB_INTEL_XUSB2PR => self.xusb2pr.get(),
            ASMT_CONTROL_REG => u32::from(self.control_read()),
            o => self.bytes.read32(o),
        }
    }
    fn write32(&self, offset: u16, value: u32) {
        if self.gone_now() {
            return;
        }
        match offset & !3 {
            USB_INTEL_USB3PRM | USB_INTEL_USB2PRM => {}
            USB_INTEL_USB3_PSSEN => self.pssen.set(value & self.params.usb3prm),
            USB_INTEL_XUSB2PR => self.xusb2pr.set(value & self.params.usb2prm),
            ASMT_CONTROL_REG => self.control_write(value as u8),
            o => self.bytes.write32(o, value),
        }
    }
    fn read16(&self, offset: u16) -> u16 {
        (self.read32(offset & !3) >> (8 * (offset & 2))) as u16
    }
    fn read8(&self, offset: u16) -> u8 {
        (self.read32(offset & !3) >> (8 * (offset & 3))) as u8
    }
    fn write16(&self, offset: u16, value: u16) {
        if offset & !3 == ASMT_CONTROL_REG {
            if offset & 2 == 0 && !self.gone_now() {
                self.control_write(value as u8);
            }
            return;
        }
        let a = offset & !3;
        let sh = 8 * (offset & 2);
        let cur = self.read32(a) & !(0xffff << sh);
        self.write32(a, cur | (u32::from(value) << sh));
    }
    fn write8(&self, offset: u16, value: u8) {
        if offset & !3 == ASMT_CONTROL_REG {
            if offset == ASMT_CONTROL_REG && !self.gone_now() {
                self.control_write(value);
            }
            return;
        }
        let a = offset & !3;
        let sh = 8 * (offset & 3);
        let cur = self.read32(a) & !(0xff << sh);
        self.write32(a, cur | (u32::from(value) << sh));
    }
}
