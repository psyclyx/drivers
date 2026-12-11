//! PCI configuration space, enumeration and resource assignment.
//!
//! SeaBIOS runs before a Multiboot `-kernel` image on q35 and may have
//! assigned BARs already, but we do not trust its map: [`enumerate`] does
//! what a firmware would, from scratch: depth-first over bridges, size
//! every BAR, hand out
//! naturally aligned addresses from the host bridge's MMIO window, program
//! bridge windows, enable memory decoding and bus mastering.
//!
//! Config access is behind [`ConfigSpace`] with two implementations: the
//! PCIe [`Ecam`] (q35 `PCIEXBAR`, programmed by [`program_pciexbar`]) and
//! the legacy [`PortCfg`] over ports `0xCF8`/`0xCFC`. Nothing in here
//! prints; callers format [`Function`]s however they like.
//!
//! Register offsets follow the PCI 3.0 / PCIe base specification; the names
//! match Linux `include/uapi/linux/pci_regs.h`.

use core::fmt;

use hal_baremetal::{VolatileMmio, X86PortIo};
use pure_hw::{Mmio, PortIo};

// Common header (`PCI_*` in pci_regs.h).
const VENDOR_ID: u16 = 0x00;
const COMMAND: u16 = 0x04;
const CLASS_REVISION: u16 = 0x08;
const HEADER_TYPE: u16 = 0x0e;
const BASE_ADDRESS_0: u16 = 0x10;
// Type 1 (bridge) header.
const PRIMARY_BUS: u16 = 0x18;
const SECONDARY_BUS: u16 = 0x19;
const SUBORDINATE_BUS: u16 = 0x1a;
const IO_BASE: u16 = 0x1c;
const IO_LIMIT: u16 = 0x1d;
const MEMORY_BASE: u16 = 0x20;
const MEMORY_LIMIT: u16 = 0x22;
const PREF_MEMORY_BASE: u16 = 0x24;
const PREF_MEMORY_LIMIT: u16 = 0x26;
const PREF_BASE_UPPER32: u16 = 0x28;
const PREF_LIMIT_UPPER32: u16 = 0x2c;
const BRIDGE_CONTROL: u16 = 0x3e;

const COMMAND_IO: u16 = 1 << 0;
const COMMAND_MEMORY: u16 = 1 << 1;
const COMMAND_MASTER: u16 = 1 << 2;
const HEADER_TYPE_MASK: u8 = 0x7f;
const HEADER_TYPE_MULTI_FUNCTION: u8 = 0x80;
const HEADER_TYPE_NORMAL: u8 = 0;
const HEADER_TYPE_BRIDGE: u8 = 1;

const BAR_SPACE_IO: u32 = 1 << 0;
const BAR_MEM_TYPE_MASK: u32 = 0b11 << 1;
const BAR_MEM_TYPE_64: u32 = 0b10 << 1;
const BAR_MEM_PREFETCH: u32 = 1 << 3;
const BAR_MEM_ADDR_MASK: u32 = !0xf;
const BAR_IO_ADDR_MASK: u32 = !0x3;

/// Upper bound on functions we record; `-M q35` with our devices has a dozen.
pub const MAX_DEVICES: usize = 32;
/// Granularity of a bridge's memory window.
const BRIDGE_WINDOW_ALIGN: u64 = 1 << 20;
/// Smallest allocation unit; keeps every BAR on its own page.
const MIN_BAR_ALIGN: u64 = 4096;

/// Bus, device, function.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct Bdf {
    /// Bus number.
    pub bus: u8,
    /// Device (slot) number, 0..32.
    pub dev: u8,
    /// Function number, 0..8.
    pub func: u8,
}

impl Bdf {
    /// Construct from the three fields.
    pub const fn new(bus: u8, dev: u8, func: u8) -> Self {
        Self { bus, dev, func }
    }
    /// Byte offset of this function's 4 KiB config block in an ECAM region.
    pub const fn ecam_offset(self) -> usize {
        ((self.bus as usize) << 20) | ((self.dev as usize) << 15) | ((self.func as usize) << 12)
    }
}

impl fmt::Display for Bdf {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        write!(f, "{:02x}:{:02x}.{}", self.bus, self.dev, self.func)
    }
}

/// Configuration-space accessor. Implemented per host bridge type.
///
/// The 8- and 16-bit defaults are read-modify-write over 32-bit accesses,
/// which is correct on any mechanism; implementations with native narrow
/// access (ECAM) override them.
pub trait ConfigSpace {
    /// Read a naturally aligned 32-bit register.
    fn read32(&self, bdf: Bdf, offset: u16) -> u32;
    /// Write a naturally aligned 32-bit register.
    fn write32(&self, bdf: Bdf, offset: u16, value: u32);

    /// Read a 16-bit register.
    fn read16(&self, bdf: Bdf, offset: u16) -> u16 {
        let shift = (offset & 2) * 8;
        (self.read32(bdf, offset & !3) >> shift) as u16
    }
    /// Read an 8-bit register.
    fn read8(&self, bdf: Bdf, offset: u16) -> u8 {
        let shift = (offset & 3) * 8;
        (self.read32(bdf, offset & !3) >> shift) as u8
    }
    /// Write a 16-bit register.
    fn write16(&self, bdf: Bdf, offset: u16, value: u16) {
        let shift = (offset & 2) * 8;
        let aligned = offset & !3;
        let old = self.read32(bdf, aligned);
        let new = (old & !(0xffff << shift)) | (u32::from(value) << shift);
        self.write32(bdf, aligned, new);
    }
    /// Write an 8-bit register.
    fn write8(&self, bdf: Bdf, offset: u16, value: u8) {
        let shift = (offset & 3) * 8;
        let aligned = offset & !3;
        let old = self.read32(bdf, aligned);
        let new = (old & !(0xff << shift)) | (u32::from(value) << shift);
        self.write32(bdf, aligned, new);
    }
}

/// PCIe Enhanced Configuration Access Mechanism: config space flat in memory.
pub struct Ecam {
    regs: VolatileMmio,
    buses: u16,
}

impl Ecam {
    /// An ECAM region of `len` bytes at `base` (1 MiB per bus).
    ///
    /// # Safety
    ///
    /// `base..base + len` must be the host bridge's ECAM window, mapped as
    /// device memory, and not accessed through any other path.
    pub const unsafe fn new(base: *mut u8, len: usize) -> Self {
        Self {
            // SAFETY: forwarded from our own contract.
            regs: unsafe { VolatileMmio::new(base, len) },
            buses: if len >> 20 > 256 {
                256
            } else {
                (len >> 20) as u16
            },
        }
    }

    /// Number of buses the region covers (the last bus is `buses - 1`).
    pub const fn buses(&self) -> u16 {
        self.buses
    }
}

/// Byte offset of `offset` in `bdf`'s config block inside an ECAM region.
#[inline(always)]
const fn ecam_at(bdf: Bdf, offset: u16) -> usize {
    bdf.ecam_offset() + offset as usize
}

impl ConfigSpace for Ecam {
    #[inline(always)]
    fn read32(&self, bdf: Bdf, offset: u16) -> u32 {
        self.regs.read32(ecam_at(bdf, offset))
    }
    #[inline(always)]
    fn write32(&self, bdf: Bdf, offset: u16, value: u32) {
        self.regs.write32(ecam_at(bdf, offset), value);
    }
    #[inline(always)]
    fn read16(&self, bdf: Bdf, offset: u16) -> u16 {
        self.regs.read16(ecam_at(bdf, offset))
    }
    #[inline(always)]
    fn read8(&self, bdf: Bdf, offset: u16) -> u8 {
        self.regs.read8(ecam_at(bdf, offset))
    }
    #[inline(always)]
    fn write16(&self, bdf: Bdf, offset: u16, value: u16) {
        self.regs.write16(ecam_at(bdf, offset), value);
    }
    #[inline(always)]
    fn write8(&self, bdf: Bdf, offset: u16, value: u8) {
        self.regs.write8(ecam_at(bdf, offset), value);
    }
}

/// One base address register after assignment.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum Bar {
    /// Not implemented by the device.
    Unused,
    /// Upper half of the preceding 64-bit BAR.
    UpperHalf,
    /// Memory BAR, assigned at `addr`.
    Mem {
        /// Assigned bus (== CPU) address.
        addr: u64,
        /// Size in bytes, a power of two.
        size: u64,
        /// 64-bit BAR (occupies two slots).
        is_64: bool,
        /// Prefetchable.
        prefetchable: bool,
    },
    /// I/O-space BAR. Left unassigned: nothing here uses port I/O.
    Io {
        /// Size in bytes.
        size: u32,
    },
    /// A memory BAR the window could not fit.
    Unassigned {
        /// Size requested.
        size: u64,
    },
}

impl Bar {
    /// The assigned range of a memory BAR.
    pub fn mem(self) -> Option<(u64, u64)> {
        match self {
            Bar::Mem { addr, size, .. } => Some((addr, size)),
            _ => None,
        }
    }
}

/// Capabilities we take note of (none are configured).
#[derive(Debug, Clone, Copy, Default, PartialEq, Eq)]
pub struct Caps {
    /// MSI capability present.
    pub msi: bool,
    /// PCI Express capability present.
    pub pcie: bool,
    /// MSI-X capability present.
    pub msix: bool,
    /// MSI-X table size (entries) if present.
    pub msix_table_size: u16,
    /// BAR holding the MSI-X table if present.
    pub msix_table_bar: u8,
}

/// A PCI function as found and configured by [`enumerate`].
#[derive(Debug, Clone, Copy)]
pub struct Function {
    /// Location.
    pub bdf: Bdf,
    /// Vendor ID.
    pub vendor: u16,
    /// Device ID.
    pub device: u16,
    /// Base class.
    pub class: u8,
    /// Sub-class.
    pub subclass: u8,
    /// Programming interface.
    pub prog_if: u8,
    /// Revision ID.
    pub revision: u8,
    /// Header type with the multi-function bit stripped: 0 normal, 1 bridge.
    pub header_type: u8,
    /// BARs 0..6 (only the first two are meaningful for a bridge).
    pub bars: [Bar; 6],
    /// Capability summary.
    pub caps: Caps,
}

impl Function {
    /// Does this function match `vendor:device`?
    pub fn is(&self, vendor: u16, device: u16) -> bool {
        self.vendor == vendor && self.device == device
    }
    /// Assigned range of memory BAR `n`.
    pub fn bar_mem(&self, n: usize) -> Option<(u64, u64)> {
        self.bars.get(n).copied().and_then(Bar::mem)
    }
    /// Is this a PCI-to-PCI bridge?
    pub fn is_bridge(&self) -> bool {
        self.header_type == HEADER_TYPE_BRIDGE
    }
}

/// Functions found during enumeration, in discovery order.
pub struct Devices {
    items: [Option<Function>; MAX_DEVICES],
    len: usize,
    /// Functions seen but not recorded because the table filled up.
    pub overflow: usize,
}

impl Devices {
    const fn new() -> Self {
        Self {
            items: [None; MAX_DEVICES],
            len: 0,
            overflow: 0,
        }
    }
    fn push(&mut self, d: Function) {
        if self.len < MAX_DEVICES {
            self.items[self.len] = Some(d);
            self.len += 1;
        } else {
            self.overflow += 1;
        }
    }
    /// Recorded functions.
    pub fn iter(&self) -> impl Iterator<Item = &Function> {
        self.items[..self.len].iter().flatten()
    }
    /// Number of recorded functions.
    pub fn len(&self) -> usize {
        self.len
    }
    /// Nothing found.
    #[allow(dead_code)] // pairs with `len` for clippy; nothing calls it yet
    pub fn is_empty(&self) -> bool {
        self.len == 0
    }
    /// First function matching `vendor:device`.
    pub fn find(&self, vendor: u16, device: u16) -> Option<&Function> {
        self.iter().find(|d| d.is(vendor, device))
    }
}

/// Bump allocator over the host bridge's memory window (bus == CPU addresses).
pub struct WindowAlloc {
    next: u64,
    end: u64,
}

impl WindowAlloc {
    /// Hand out addresses in `start..end`.
    pub const fn new(start: u64, end: u64) -> Self {
        Self { next: start, end }
    }
    /// Allocate `size` bytes aligned to `align` (power of two).
    pub fn alloc(&mut self, size: u64, align: u64) -> Option<u64> {
        let base = self.next.checked_next_multiple_of(align)?;
        let end = base.checked_add(size)?;
        if end > self.end {
            return None;
        }
        self.next = end;
        Some(base)
    }
    /// Move the cursor up to a multiple of `align`, returning it.
    fn align_up(&mut self, align: u64) -> u64 {
        self.next = self.next.next_multiple_of(align).min(self.end);
        self.next
    }
    /// Next free address.
    pub const fn cursor(&self) -> u64 {
        self.next
    }
}

/// Walk from bus 0, assign every resource and return what was found.
///
/// Bridges get bus numbers and a non-prefetchable memory window covering
/// everything allocated behind them (prefetchable BARs are placed in the
/// same window: legal, if not optimal). I/O BARs and expansion ROMs are
/// left disabled. Devices behind more than 15 bridges deep, or beyond the
/// ECAM's bus range, are not visited.
pub fn enumerate<C: ConfigSpace>(cfg: &C, window: &mut WindowAlloc, max_bus: u8) -> Devices {
    let mut found = Devices::new();
    let mut next_bus = 1u8;
    scan_bus(cfg, window, &mut found, 0, &mut next_bus, max_bus, 0);
    found
}

fn scan_bus<C: ConfigSpace>(
    cfg: &C,
    window: &mut WindowAlloc,
    found: &mut Devices,
    bus: u8,
    next_bus: &mut u8,
    max_bus: u8,
    depth: u8,
) {
    for dev in 0..32u8 {
        let f0 = Bdf::new(bus, dev, 0);
        let id = cfg.read32(f0, VENDOR_ID);
        if id == 0xffff_ffff || id == 0 {
            continue;
        }
        let multi = cfg.read8(f0, HEADER_TYPE) & HEADER_TYPE_MULTI_FUNCTION != 0;
        let funcs = if multi { 8 } else { 1 };
        for func in 0..funcs {
            let bdf = Bdf::new(bus, dev, func);
            let id = cfg.read32(bdf, VENDOR_ID);
            if id == 0xffff_ffff || id == 0 {
                continue;
            }
            let device = configure_function(cfg, window, bdf, id);
            found.push(device);
            if device.is_bridge() && depth < 15 {
                configure_bridge(cfg, window, found, bdf, next_bus, max_bus, depth);
            }
        }
    }
}

fn configure_function<C: ConfigSpace>(
    cfg: &C,
    window: &mut WindowAlloc,
    bdf: Bdf,
    id: u32,
) -> Function {
    let class_rev = cfg.read32(bdf, CLASS_REVISION);
    let header_type = cfg.read8(bdf, HEADER_TYPE) & HEADER_TYPE_MASK;
    let bar_count = match header_type {
        HEADER_TYPE_NORMAL => 6,
        HEADER_TYPE_BRIDGE => 2,
        _ => 0,
    };

    // Decoding off while BARs are sized and moved.
    let cmd = cfg.read16(bdf, COMMAND);
    cfg.write16(bdf, COMMAND, cmd & !(COMMAND_IO | COMMAND_MEMORY));

    let mut bars = [Bar::Unused; 6];
    let mut i = 0;
    while i < bar_count {
        let (bar, slots) = assign_bar(cfg, window, bdf, i);
        bars[i] = bar;
        if slots == 2 {
            bars[i + 1] = Bar::UpperHalf;
        }
        i += slots;
    }

    let caps = read_caps(cfg, bdf);

    cfg.write16(
        bdf,
        COMMAND,
        (cmd & !COMMAND_IO) | COMMAND_MEMORY | COMMAND_MASTER,
    );

    Function {
        bdf,
        vendor: id as u16,
        device: (id >> 16) as u16,
        class: (class_rev >> 24) as u8,
        subclass: (class_rev >> 16) as u8,
        prog_if: (class_rev >> 8) as u8,
        revision: class_rev as u8,
        header_type,
        bars,
        caps,
    }
}

/// Size BAR `n` by the write-all-ones probe, allocate and program it.
/// Returns the result and how many BAR slots it consumed (1 or 2).
fn assign_bar<C: ConfigSpace>(
    cfg: &C,
    window: &mut WindowAlloc,
    bdf: Bdf,
    n: usize,
) -> (Bar, usize) {
    let off = BASE_ADDRESS_0 + (n as u16) * 4;
    let lo = cfg.read32(bdf, off);
    cfg.write32(bdf, off, 0xffff_ffff);
    let lo_mask = cfg.read32(bdf, off);
    cfg.write32(bdf, off, lo);
    if lo_mask == 0 {
        return (Bar::Unused, 1);
    }

    if lo & BAR_SPACE_IO != 0 {
        let size = (!(lo_mask & BAR_IO_ADDR_MASK)).wrapping_add(1);
        return (Bar::Io { size }, 1);
    }

    let is_64 = lo & BAR_MEM_TYPE_MASK == BAR_MEM_TYPE_64;
    let prefetchable = lo & BAR_MEM_PREFETCH != 0;
    let slots = if is_64 { 2 } else { 1 };
    if is_64 && n + 1 >= 6 {
        return (Bar::Unused, 1);
    }

    let mask = if is_64 {
        let hi_off = off + 4;
        let hi = cfg.read32(bdf, hi_off);
        cfg.write32(bdf, hi_off, 0xffff_ffff);
        let hi_mask = cfg.read32(bdf, hi_off);
        cfg.write32(bdf, hi_off, hi);
        (u64::from(hi_mask) << 32) | u64::from(lo_mask & BAR_MEM_ADDR_MASK)
    } else {
        u64::from(lo_mask & BAR_MEM_ADDR_MASK) | 0xffff_ffff_0000_0000
    };
    let size = (!mask).wrapping_add(1);
    if size == 0 {
        return (Bar::Unused, slots);
    }

    let Some(addr) = window.alloc(size, size.max(MIN_BAR_ALIGN)) else {
        return (Bar::Unassigned { size }, slots);
    };
    cfg.write32(bdf, off, (addr as u32) | (lo & 0xf));
    if is_64 {
        cfg.write32(bdf, off + 4, (addr >> 32) as u32);
    }
    (
        Bar::Mem {
            addr,
            size,
            is_64,
            prefetchable,
        },
        slots,
    )
}

/// Summarise the capability list (`pure_hw::Capabilities` does the walk,
/// with Linux's TTL and floor).
fn read_caps<C: ConfigSpace>(cfg: &C, bdf: Bdf) -> Caps {
    use pure_hw::pci::{
        PCI_CAP_ID_EXP, PCI_CAP_ID_MSI, PCI_CAP_ID_MSIX, PCI_MSIX_FLAGS, PCI_MSIX_FLAGS_QSIZE,
        PCI_MSIX_TABLE, PCI_MSIX_TABLE_BIR, PciConfig,
    };
    let fc = FunctionConfig::new(cfg, bdf);
    let mut caps = Caps::default();
    for cap in fc.capabilities() {
        match cap.id {
            PCI_CAP_ID_MSI => caps.msi = true,
            PCI_CAP_ID_EXP => caps.pcie = true,
            PCI_CAP_ID_MSIX => {
                caps.msix = true;
                caps.msix_table_size = (cap.read16(&fc, PCI_MSIX_FLAGS) & PCI_MSIX_FLAGS_QSIZE) + 1;
                caps.msix_table_bar = (cap.read32(&fc, PCI_MSIX_TABLE) & PCI_MSIX_TABLE_BIR) as u8;
            }
            _ => {}
        }
    }
    caps
}

/// Give a bridge a secondary bus, scan it, then close its windows around
/// whatever was allocated behind it.
fn configure_bridge<C: ConfigSpace>(
    cfg: &C,
    window: &mut WindowAlloc,
    found: &mut Devices,
    bdf: Bdf,
    next_bus: &mut u8,
    max_bus: u8,
    depth: u8,
) {
    if *next_bus > max_bus {
        return;
    }
    let secondary = *next_bus;
    *next_bus += 1;

    cfg.write8(bdf, PRIMARY_BUS, bdf.bus);
    cfg.write8(bdf, SECONDARY_BUS, secondary);
    cfg.write8(bdf, SUBORDINATE_BUS, max_bus);
    // Windows closed while we scan: I/O and prefetchable permanently.
    cfg.write8(bdf, IO_BASE, 0xf0);
    cfg.write8(bdf, IO_LIMIT, 0x00);
    cfg.write16(bdf, PREF_MEMORY_BASE, 0xfff0);
    cfg.write16(bdf, PREF_MEMORY_LIMIT, 0x0000);
    cfg.write32(bdf, PREF_BASE_UPPER32, 0);
    cfg.write32(bdf, PREF_LIMIT_UPPER32, 0);
    // Secondary bus reset, then release, so devices behind come up clean.
    let bc = cfg.read16(bdf, BRIDGE_CONTROL);
    cfg.write16(bdf, BRIDGE_CONTROL, bc | (1 << 6));
    cfg.write16(bdf, BRIDGE_CONTROL, bc & !(1 << 6));

    let base = window.align_up(BRIDGE_WINDOW_ALIGN);
    scan_bus(cfg, window, found, secondary, next_bus, max_bus, depth + 1);
    let end = window.align_up(BRIDGE_WINDOW_ALIGN);

    cfg.write8(bdf, SUBORDINATE_BUS, *next_bus - 1);
    if end > base {
        cfg.write16(bdf, MEMORY_BASE, (base >> 16) as u16 & 0xfff0);
        cfg.write16(bdf, MEMORY_LIMIT, ((end - 1) >> 16) as u16 & 0xfff0);
    } else {
        cfg.write16(bdf, MEMORY_BASE, 0xfff0);
        cfg.write16(bdf, MEMORY_LIMIT, 0x0000);
    }
}

/// One function's configuration space as the driver-facing
/// [`pure_hw::PciConfig`]: a [`ConfigSpace`] bound to a [`Bdf`], so a pure
/// driver can walk the function's capability list without knowing about
/// ECAM.
pub struct FunctionConfig<'a, C: ConfigSpace> {
    cfg: &'a C,
    bdf: Bdf,
}

impl<'a, C: ConfigSpace> FunctionConfig<'a, C> {
    /// The configuration space of `bdf` through `cfg`.
    pub const fn new(cfg: &'a C, bdf: Bdf) -> Self {
        Self { cfg, bdf }
    }
}

impl<C: ConfigSpace> pure_hw::PciConfig for FunctionConfig<'_, C> {
    #[inline(always)]
    fn read32(&self, offset: u16) -> u32 {
        self.cfg.read32(self.bdf, offset)
    }
    #[inline(always)]
    fn write32(&self, offset: u16, value: u32) {
        self.cfg.write32(self.bdf, offset, value);
    }
    #[inline(always)]
    fn read16(&self, offset: u16) -> u16 {
        self.cfg.read16(self.bdf, offset)
    }
    #[inline(always)]
    fn read8(&self, offset: u16) -> u8 {
        self.cfg.read8(self.bdf, offset)
    }
    #[inline(always)]
    fn write16(&self, offset: u16, value: u16) {
        self.cfg.write16(self.bdf, offset, value);
    }
    #[inline(always)]
    fn write8(&self, offset: u16, value: u8) {
        self.cfg.write8(self.bdf, offset, value);
    }
}

/// The legacy configuration mechanism #1: address to port `0xCF8`, data at
/// `0xCFC` (PCI 3.0 §3.2.2.3.2; Linux `pci_conf1_read()`).
///
/// Narrow accesses use the matching narrow data-port access, as Linux does,
/// so a byte write does not read-modify-write its neighbours.
#[derive(Debug, Clone, Copy)]
pub struct PortCfg {
    io: X86PortIo,
}

/// `CONFIG_ADDRESS`.
const PCI_CONF1_ADDRESS: u16 = 0xcf8;
/// `CONFIG_DATA`.
const PCI_CONF1_DATA: u16 = 0xcfc;

impl PortCfg {
    /// Configuration space through `io`.
    pub const fn new(io: X86PortIo) -> Self {
        Self { io }
    }

    /// `PCI_CONF1_ADDRESS(bus, devfn, reg)`: enable bit, bus, device,
    /// function, dword-aligned register.
    #[inline(always)]
    const fn address(bdf: Bdf, offset: u16) -> u32 {
        0x8000_0000
            | ((bdf.bus as u32) << 16)
            | ((bdf.dev as u32) << 11)
            | ((bdf.func as u32) << 8)
            | (offset as u32 & 0xfc)
    }

    #[inline(always)]
    fn select(self, bdf: Bdf, offset: u16) -> u16 {
        self.io.outl(PCI_CONF1_ADDRESS, Self::address(bdf, offset));
        PCI_CONF1_DATA + (offset & 3)
    }
}

impl ConfigSpace for PortCfg {
    #[inline]
    fn read32(&self, bdf: Bdf, offset: u16) -> u32 {
        let p = self.select(bdf, offset & !3);
        self.io.inl(p)
    }
    #[inline]
    fn write32(&self, bdf: Bdf, offset: u16, value: u32) {
        let p = self.select(bdf, offset & !3);
        self.io.outl(p, value);
    }
    #[inline]
    fn read16(&self, bdf: Bdf, offset: u16) -> u16 {
        let p = self.select(bdf, offset & !1);
        self.io.inw(p)
    }
    #[inline]
    fn read8(&self, bdf: Bdf, offset: u16) -> u8 {
        let p = self.select(bdf, offset);
        self.io.inb(p)
    }
    #[inline]
    fn write16(&self, bdf: Bdf, offset: u16, value: u16) {
        let p = self.select(bdf, offset & !1);
        self.io.outw(p, value);
    }
    #[inline]
    fn write8(&self, bdf: Bdf, offset: u16, value: u8) {
        let p = self.select(bdf, offset);
        self.io.outb(p, value);
    }
}

/// Q35 host bridge (`MCH`, 00:00.0) `PCIEXBAR`: the 64-bit register at
/// configuration offset `0x60` whose bit 0 enables the ECAM window, bits
/// 2:1 select its length (`0b00` = 256 MiB = 256 buses) and bits 35:28 its
/// base (QEMU `hw/pci-host/q35.c`, `MCH_HOST_BRIDGE_PCIEXBAR*`; Linux
/// `arch/x86/pci/mmconfig-shared.c` `pci_mmcfg_intel_945()` decodes the
/// same layout).
pub const MCH_PCIEXBAR: u16 = 0x60;
/// `MCH_HOST_BRIDGE_PCIEXBAREN`.
const PCIEXBAR_ENABLE: u64 = 1;
/// Length field: `0b00` is 256 MiB.
const PCIEXBAR_LENGTH_MASK: u64 = 0b110;
/// Base address bits.
const PCIEXBAR_ADDR_MASK: u64 = 0x0000_000f_f000_0000;

/// What `PCIEXBAR` held before [`program_pciexbar`] touched it.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct PciExBar {
    /// Raw register.
    pub raw: u64,
    /// Enabled.
    pub enabled: bool,
    /// Base address.
    pub base: u64,
    /// Window length in bytes (256, 128 or 64 MiB).
    pub len: usize,
}

impl PciExBar {
    fn decode(raw: u64) -> Self {
        let len = match (raw & PCIEXBAR_LENGTH_MASK) >> 1 {
            0 => 256 << 20,
            1 => 128 << 20,
            _ => 64 << 20,
        };
        Self {
            raw,
            enabled: raw & PCIEXBAR_ENABLE != 0,
            base: raw & PCIEXBAR_ADDR_MASK,
            len,
        }
    }
}

/// Make the Q35 ECAM window live at `base` with 256 buses. Returns the
/// previous value (SeaBIOS usually has already programmed `0xB000_0000`)
/// and what it reads back as. `None` if 00:00.0 is not a Q35 MCH.
pub fn program_pciexbar<C: ConfigSpace>(cfg: &C, base: u64) -> Option<(PciExBar, PciExBar)> {
    let mch = Bdf::new(0, 0, 0);
    let id = cfg.read32(mch, VENDOR_ID);
    if id != (u32::from(crate::ctx::DEVICE_Q35_MCH) << 16) | u32::from(crate::ctx::VENDOR_INTEL) {
        return None;
    }
    let before = PciExBar::decode(
        u64::from(cfg.read32(mch, MCH_PCIEXBAR))
            | (u64::from(cfg.read32(mch, MCH_PCIEXBAR + 4)) << 32),
    );
    if !before.enabled || before.base != base || before.len != 256 << 20 {
        // Disable, move, enable: QEMU re-maps the region on each write.
        cfg.write32(mch, MCH_PCIEXBAR, 0);
        cfg.write32(mch, MCH_PCIEXBAR + 4, (base >> 32) as u32);
        cfg.write32(
            mch,
            MCH_PCIEXBAR,
            (base as u32 & 0xf000_0000) | PCIEXBAR_ENABLE as u32,
        );
    }
    let after = PciExBar::decode(
        u64::from(cfg.read32(mch, MCH_PCIEXBAR))
            | (u64::from(cfg.read32(mch, MCH_PCIEXBAR + 4)) << 32),
    );
    Some((before, after))
}
