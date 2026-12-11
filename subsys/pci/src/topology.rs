//! What enumeration finds and assignment fills in: one [`Function`] per
//! discovered function with its BARs, capabilities and (for a bridge) its
//! windows, kept in a caller-sized [`Topology`] store. Plain data: the
//! enumerator writes it, the allocator reads and updates it, the
//! programming pass writes it to the devices, and a kernel keeps it as its
//! device table.

use hw::PciId;

use crate::bus::Bdf;
use crate::caps::PcieCap;
use crate::error::Invalid;
use crate::header::{Header, HeaderType};
use crate::quirks::Quirks;
use crate::wire::Range;
use crate::wire::bar::BarKind;
use crate::wire::bridge::{BusNumbers, IoGranularity};

/// A resource a function asks for: a BAR, the ROM, or a bridge window
/// (Linux `struct resource` with `IORESOURCE_*` flags folded into `kind`).
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct Resource {
    /// I/O, 32-bit or 64-bit memory, prefetchable or not.
    pub kind: BarKind,
    /// Bytes.
    pub size: u64,
    /// Required alignment; the size for a BAR (`IORESOURCE_SIZEALIGN`),
    /// the computed minimum for a bridge window (`IORESOURCE_STARTALIGN`).
    pub align: u64,
    /// Assigned (or firmware-left) bus address; `None` is
    /// `IORESOURCE_UNSET`.
    pub addr: Option<u64>,
    /// `IORESOURCE_PCI_FIXED`: never moved (legacy IDE ports).
    pub fixed: bool,
}

impl Resource {
    /// The range if assigned.
    #[must_use]
    pub const fn range(&self) -> Option<Range> {
        match self.addr {
            Some(a) => Some(Range::from_size(a, self.size)),
            None => None,
        }
    }
}

/// One of the six base address registers.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum Bar {
    /// Not implemented (reads zero after the sizing write).
    Unused,
    /// The high half of the preceding 64-bit BAR.
    UpperHalf,
    /// Implemented.
    Res(Resource),
}

impl Bar {
    /// The resource, if any.
    #[must_use]
    pub const fn resource(&self) -> Option<&Resource> {
        match self {
            Bar::Res(r) => Some(r),
            _ => None,
        }
    }
    /// Mutable resource.
    pub const fn resource_mut(&mut self) -> Option<&mut Resource> {
        match self {
            Bar::Res(r) => Some(r),
            _ => None,
        }
    }
    /// The assigned memory range (`None` for I/O, unused or unassigned).
    #[must_use]
    pub const fn mem(&self) -> Option<Range> {
        match self {
            Bar::Res(r) if r.kind.is_mem() => r.range(),
            _ => None,
        }
    }
}

/// The expansion ROM BAR.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct Rom {
    /// Size and (optionally) address; `kind` is always 32-bit prefetchable.
    pub res: Resource,
    /// `PCI_ROM_ADDRESS_ENABLE` was set when read.
    pub enabled: bool,
    /// Which register (`PCI_ROM_ADDRESS` or `PCI_ROM_ADDRESS1`).
    pub reg: u16,
}

/// Index of a bridge window in [`BridgeInfo::windows`].
#[derive(Debug, Clone, Copy, PartialEq, Eq, Hash)]
#[repr(usize)]
pub enum WindowKind {
    /// `PCI_BRIDGE_IO_WINDOW`.
    Io = 0,
    /// `PCI_BRIDGE_MEM_WINDOW`: non-prefetchable memory.
    Mem = 1,
    /// `PCI_BRIDGE_PREF_MEM_WINDOW`.
    Pref = 2,
}

impl WindowKind {
    /// All three, in `__pci_setup_bridge()` order.
    pub const ALL: [WindowKind; 3] = [WindowKind::Io, WindowKind::Mem, WindowKind::Pref];
    /// Array index.
    #[must_use]
    pub const fn index(self) -> usize {
        self as usize
    }
}

/// A bridge window request and assignment.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Default)]
pub struct Window {
    /// Bytes needed (0 means "disable the window").
    pub size: u64,
    /// Minimum alignment of the start.
    pub align: u64,
    /// Assigned range.
    pub range: Option<Range>,
}

/// The type 1 header's forwarding state (`pci_read_bridge_windows()`,
/// `pci_scan_bridge_extend()`).
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct BridgeInfo {
    /// Primary, secondary and subordinate as programmed.
    pub buses: BusNumbers,
    /// `dev->io_window` with its granularity (`io_window_1k`).
    pub io_window: Option<IoGranularity>,
    /// `dev->pref_window`, and `dev->pref_64_window`.
    pub pref_window: Option<bool>,
    /// The three windows (`PCI_BRIDGE_RESOURCES`).
    pub windows: [Window; 3],
    /// `dev->is_hotplug_bridge` (`PCI_EXP_SLTCAP_HPC`, or a quirk).
    pub hotplug: bool,
    /// `dev->transparent`: subtractive decode.
    pub transparent: bool,
    /// Bus numbers were left by firmware and kept
    /// (`pci_scan_bridge_extend()` pass 0).
    pub firmware_configured: bool,
}

impl BridgeInfo {
    /// A bridge forwarding to `secondary..=subordinate`.
    #[must_use]
    pub const fn new(buses: BusNumbers) -> Self {
        Self {
            buses,
            io_window: None,
            pref_window: None,
            windows: [Window {
                size: 0,
                align: 0,
                range: None,
            }; 3],
            hotplug: false,
            transparent: false,
            firmware_configured: false,
        }
    }
    /// Does the bridge have window `w` at all (`pci_bridge_check_ranges()`)?
    #[must_use]
    pub const fn has_window(&self, w: WindowKind) -> bool {
        match w {
            WindowKind::Io => self.io_window.is_some(),
            WindowKind::Mem => true,
            WindowKind::Pref => self.pref_window.is_some(),
        }
    }
    /// Is the prefetchable window 64-bit?
    #[must_use]
    pub const fn pref_is_64(&self) -> bool {
        matches!(self.pref_window, Some(true))
    }
}

/// Which capabilities a function has (`pci_init_capabilities()`'s
/// positions).
#[derive(Debug, Clone, Copy, PartialEq, Eq, Default)]
pub struct CapPositions {
    /// `dev->msi_cap`.
    pub msi: Option<u8>,
    /// `dev->msix_cap`.
    pub msix: Option<u8>,
    /// `dev->pm_cap`.
    pub pm: Option<u8>,
    /// Advanced Features (`PCI_CAP_ID_AF`).
    pub af: Option<u8>,
    /// `dev->aer_cap`.
    pub aer: Option<u16>,
    /// `dev->dpc_cap`.
    pub dpc: Option<u16>,
    /// `dev->l1ss`.
    pub l1ss: Option<u16>,
    /// `dev->ptm_cap`.
    pub ptm: Option<u16>,
    /// `dev->acs_cap`.
    pub acs: Option<u16>,
    /// ARI.
    pub ari: Option<u16>,
    /// SR-IOV (`iov->pos`).
    pub sriov: Option<u16>,
}

/// One function as found by the enumerator.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct Function {
    /// Where.
    pub bdf: Bdf,
    /// The common header.
    pub header: Header,
    /// Standard BARs (only the first two mean anything for a bridge).
    pub bars: [Bar; 6],
    /// Expansion ROM.
    pub rom: Option<Rom>,
    /// Bridge state for a type 1 header.
    pub bridge: Option<BridgeInfo>,
    /// The PCI Express capability, with its port type corrected
    /// (`set_pcie_port_type()`).
    pub pcie: Option<PcieCap>,
    /// `dev->cfg_size`: 256 or 4096.
    pub cfg_size: u16,
    /// Capability positions.
    pub caps: CapPositions,
    /// `dev->pcie_mpss`: `PCI_EXP_DEVCAP_PAYLOAD`.
    pub mpss: u8,
    /// `dev->link_active_reporting`.
    pub link_active_reporting: bool,
    /// What `quirks.c` sets on it ([`function_quirks`](crate::quirks::function_quirks)).
    pub quirks: Quirks,
}

impl Function {
    /// Vendor/device.
    #[must_use]
    pub const fn id(&self) -> PciId {
        self.header.id
    }
    /// Is this a PCI-to-PCI bridge with a secondary bus?
    #[must_use]
    pub const fn is_bridge(&self) -> bool {
        self.bridge.is_some()
    }
    /// The secondary bus of a bridge.
    #[must_use]
    pub const fn secondary_bus(&self) -> Option<u8> {
        match &self.bridge {
            Some(b) => Some(b.buses.secondary),
            None => None,
        }
    }
    /// `pci_is_pcie()`.
    #[must_use]
    pub const fn is_pcie(&self) -> bool {
        self.pcie.is_some()
    }
    /// Implemented BARs with their index.
    pub fn resources(&self) -> impl Iterator<Item = (u8, &Resource)> + '_ {
        self.bars
            .iter()
            .enumerate()
            .filter_map(|(i, b)| b.resource().map(|r| (i as u8, r)))
    }
    /// The assigned range of memory BAR `n`, for a caller mapping it.
    #[must_use]
    pub fn bar_mem(&self, n: usize) -> Option<Range> {
        self.bars.get(n).and_then(Bar::mem)
    }
    /// The header type.
    #[must_use]
    pub const fn header_type(&self) -> HeaderType {
        self.header.header_type
    }
}

/// Fixed-capacity store of the functions found, in discovery order
/// (functions of one bus are contiguous, and a bus's functions precede
/// those of the buses behind its bridges).
#[derive(Debug, Clone)]
pub struct Topology<const N: usize> {
    items: [Option<Function>; N],
    len: usize,
    overflow: usize,
    /// The highest bus number in use after the scan.
    pub max_bus: u8,
    /// The root bus the scan started at.
    pub root_bus: u8,
}

impl<const N: usize> Default for Topology<N> {
    fn default() -> Self {
        Self::new()
    }
}

impl<const N: usize> Topology<N> {
    /// Empty.
    #[must_use]
    pub const fn new() -> Self {
        Self {
            items: [None; N],
            len: 0,
            overflow: 0,
            max_bus: 0,
            root_bus: 0,
        }
    }
    /// Record a function; `Err(TopologyFull)` when the store is full (the
    /// function is counted in [`overflow`](Self::overflow)).
    pub fn push(&mut self, f: Function) -> Result<usize, Invalid> {
        if self.len < N {
            self.items[self.len] = Some(f);
            self.len += 1;
            Ok(self.len - 1)
        } else {
            self.overflow += 1;
            Err(Invalid::TopologyFull)
        }
    }
    /// Functions recorded.
    #[must_use]
    pub const fn len(&self) -> usize {
        self.len
    }
    /// Nothing found.
    #[must_use]
    pub const fn is_empty(&self) -> bool {
        self.len == 0
    }
    /// Functions seen but not recorded.
    #[must_use]
    pub const fn overflow(&self) -> usize {
        self.overflow
    }
    /// Capacity.
    #[must_use]
    pub const fn capacity(&self) -> usize {
        N
    }
    /// Every function, in discovery order.
    pub fn iter(&self) -> impl Iterator<Item = &Function> + '_ {
        self.items[..self.len].iter().flatten()
    }
    /// Mutable iteration.
    pub fn iter_mut(&mut self) -> impl Iterator<Item = &mut Function> + '_ {
        self.items[..self.len].iter_mut().flatten()
    }
    /// The `i`th function.
    #[must_use]
    pub fn get(&self, i: usize) -> Option<&Function> {
        self.items.get(i).and_then(Option::as_ref)
    }
    /// Mutable `i`th function.
    pub fn get_mut(&mut self, i: usize) -> Option<&mut Function> {
        self.items.get_mut(i).and_then(Option::as_mut)
    }
    /// The function at `bdf`.
    #[must_use]
    pub fn find_bdf(&self, bdf: Bdf) -> Option<&Function> {
        self.iter().find(|f| f.bdf == bdf)
    }
    /// Index of the function at `bdf`.
    #[must_use]
    pub fn index_of(&self, bdf: Bdf) -> Option<usize> {
        self.items[..self.len]
            .iter()
            .position(|f| f.as_ref().is_some_and(|f| f.bdf == bdf))
    }
    /// The first function matching `id`.
    #[must_use]
    pub fn find(&self, id: PciId) -> Option<&Function> {
        self.iter().find(|f| f.id() == id)
    }
    /// Functions on `bus`.
    pub fn on_bus(&self, bus: u8) -> impl Iterator<Item = &Function> + '_ {
        self.iter().filter(move |f| f.bdf.bus == bus)
    }
    /// The bridge whose secondary bus is `bus` (`bus->self`).
    #[must_use]
    pub fn bridge_of(&self, bus: u8) -> Option<&Function> {
        self.iter().find(|f| f.secondary_bus() == Some(bus))
    }
    /// Index of the bridge whose secondary bus is `bus`.
    #[must_use]
    pub fn bridge_index_of(&self, bus: u8) -> Option<usize> {
        self.items[..self.len]
            .iter()
            .position(|f| f.as_ref().is_some_and(|f| f.secondary_bus() == Some(bus)))
    }
    /// The upstream bridge of `f` (`pci_upstream_bridge()`): `None` on the
    /// root bus.
    #[must_use]
    pub fn upstream_of(&self, f: &Function) -> Option<&Function> {
        if f.bdf.bus == self.root_bus {
            None
        } else {
            self.bridge_of(f.bdf.bus)
        }
    }
    /// Forget every function on buses `first..=last` (a slot emptied, or
    /// about to be rescanned), keeping the order of the rest.
    pub fn remove_buses(&mut self, first: u8, last: u8) {
        let mut w = 0;
        for r in 0..self.len {
            let keep = self.items[r]
                .as_ref()
                .is_some_and(|f| !(first..=last).contains(&f.bdf.bus));
            if keep {
                self.items.swap(w, r);
                w += 1;
            }
        }
        for it in &mut self.items[w..self.len] {
            *it = None;
        }
        self.len = w;
    }
    /// The root port above `f` (`pcie_find_root_port()`): the topmost
    /// PCIe root port on the path, or `None`.
    #[must_use]
    pub fn root_port_of<'a>(&'a self, f: &'a Function) -> Option<&'a Function> {
        use crate::wire::pcie::PortType;
        let mut cur = Some(f);
        let mut found = None;
        let mut hops = 0;
        while let Some(c) = cur {
            if c.pcie.is_some_and(|p| p.port_type() == PortType::RootPort) {
                found = Some(c);
            }
            cur = self.upstream_of(c);
            hops += 1;
            if hops > 256 {
                break;
            }
        }
        found
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    pub(crate) fn func(bus: u8, dev: u8, bridge_to: Option<u8>) -> Function {
        let header = Header {
            id: PciId::new(0x1b36, 0x000c),
            command: 0,
            status: 0,
            revision: 0,
            class: 0x0006_0400,
            header_type: if bridge_to.is_some() {
                HeaderType::Bridge
            } else {
                HeaderType::Normal
            },
            multifunction: false,
            interrupt_pin: 0,
            interrupt_line: 0,
            subsystem: None,
            buses: None,
        };
        Function {
            bdf: Bdf::new(bus, dev, 0),
            header,
            bars: [Bar::Unused; 6],
            rom: None,
            bridge: bridge_to.map(|s| {
                BridgeInfo::new(BusNumbers {
                    primary: bus,
                    secondary: s,
                    subordinate: s,
                    sec_latency: 0,
                })
            }),
            pcie: None,
            cfg_size: 256,
            caps: CapPositions::default(),
            mpss: 0,
            link_active_reporting: false,
            quirks: Quirks::NONE,
        }
    }

    #[test]
    fn store_and_lookups() {
        let mut t = Topology::<3>::new();
        assert!(t.is_empty());
        assert_eq!(t.capacity(), 3);
        t.push(func(0, 1, Some(1))).unwrap();
        t.push(func(1, 0, None)).unwrap();
        let mut ep = func(0, 2, None);
        ep.bars[0] = Bar::Res(Resource {
            kind: BarKind::Mem32 { prefetch: false },
            size: 0x1000,
            align: 0x1000,
            addr: Some(0x1000_0000),
            fixed: false,
        });
        t.push(ep).unwrap();
        assert_eq!(t.push(func(0, 3, None)), Err(Invalid::TopologyFull));
        assert_eq!(t.len(), 3);
        assert_eq!(t.overflow(), 1);
        assert_eq!(t.on_bus(0).count(), 2);
        assert_eq!(t.bridge_of(1).unwrap().bdf, Bdf::new(0, 1, 0));
        assert_eq!(t.bridge_index_of(1), Some(0));
        assert_eq!(t.bridge_of(2), None);
        assert_eq!(t.index_of(Bdf::new(1, 0, 0)), Some(1));
        assert_eq!(
            t.find_bdf(Bdf::new(0, 2, 0)).unwrap().bar_mem(0),
            Some(Range::new(0x1000_0000, 0x1000_0fff))
        );
        assert_eq!(t.get(2).unwrap().resources().count(), 1);
        assert!(t.find(PciId::new(0x1b36, 0x000c)).is_some());
        let child = *t.get(1).unwrap();
        assert_eq!(t.upstream_of(&child).unwrap().bdf, Bdf::new(0, 1, 0));
        assert_eq!(t.upstream_of(t.get(0).unwrap()), None);
        assert_eq!(t.root_port_of(&child), None);
        t.get_mut(1).unwrap().header.revision = 7;
        assert_eq!(t.iter_mut().count(), 3);
        assert!(!t.get(1).unwrap().is_pcie());
        assert_eq!(t.get(0).unwrap().header_type(), HeaderType::Bridge);
        assert!(
            t.get(0)
                .unwrap()
                .bridge
                .unwrap()
                .has_window(WindowKind::Mem)
        );
        assert!(!t.get(0).unwrap().bridge.unwrap().has_window(WindowKind::Io));
        assert!(!t.get(0).unwrap().bridge.unwrap().pref_is_64());
        assert_eq!(WindowKind::Pref.index(), 2);
        let mut b = Bar::Unused;
        assert!(b.resource_mut().is_none());
        assert_eq!(Topology::<1>::default().len(), 0);
    }
}
