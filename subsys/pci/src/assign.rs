//! Resource assignment (`setup-bus.c`'s core): size every bridge window
//! from what lies behind it (`pbus_size_mem()`, `pbus_size_io()`,
//! `calculate_memsize()`, `calculate_iosize()`, `calculate_head_align()`),
//! pick the window a resource goes to (`pbus_select_window_for_type()`),
//! hand out naturally aligned addresses largest-alignment-first
//! (`pdev_sort_resources()` + `assign_requested_resources_sorted()`), and
//! program the result (`pci_setup_bridge()`, `pci_update_resource()`).
//!
//! Everything but [`program`] is pure over a [`Topology`]: the caller
//! gives the host bridge's windows, the allocator fills `Resource::addr`
//! and `Window::range`. A resource that does not fit stays unassigned and
//! is counted; nothing is reallocated (`pci=realloc`'s optional sizes and
//! the release-and-retry of `__assign_resources_sorted()` are not done).

use crate::bus::ConfigSpace;
use crate::error::Error;
use crate::regs::{
    PCI_CLASS_BRIDGE_HOST, PCI_CLASS_NOT_DEFINED, PCI_CLASS_SYSTEM_PIC, PCI_COMMAND,
    PCI_COMMAND_DECODE_ENABLE, PCI_P2P_DEFAULT_IO_ALIGN, PCI_P2P_DEFAULT_IO_ALIGN_1K,
    PCI_P2P_DEFAULT_MEM_ALIGN,
};
use crate::topology::{BridgeInfo, Function, Resource, Topology, Window, WindowKind};
use crate::wire::bar::BarKind;
use crate::wire::bridge::{BusNumbers, IoGranularity};
use crate::wire::{Range, align_up};
use crate::{bar, bridge};

/// The host bridge's apertures (the root bus's `bus->resources`).
#[derive(Debug, Clone, Copy, PartialEq, Eq, Default)]
pub struct HostWindows {
    /// I/O port aperture.
    pub io: Option<Range>,
    /// Non-prefetchable (or any) memory aperture.
    pub mem: Option<Range>,
    /// Prefetchable memory aperture, if the host keeps one apart.
    pub pref: Option<Range>,
    /// The prefetchable aperture may hold 64-bit addresses.
    pub pref_is_64: bool,
}

/// `pci_hotplug_*_size` and friends.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct AssignPolicy {
    /// `pci_hotplug_io_size` (`DEFAULT_HOTPLUG_IO_SIZE`): extra I/O behind a
    /// hotplug bridge.
    pub hotplug_io_size: u64,
    /// `pci_hotplug_mmio_size`.
    pub hotplug_mmio_size: u64,
    /// `pci_hotplug_mmio_pref_size`.
    pub hotplug_mmio_pref_size: u64,
}

impl AssignPolicy {
    /// Linux's defaults: 256 bytes, 2 MiB, 2 MiB.
    pub const LINUX: Self = Self {
        hotplug_io_size: 256,
        hotplug_mmio_size: 2 * 1024 * 1024,
        hotplug_mmio_pref_size: 2 * 1024 * 1024,
    };
    /// No hotplug reserve.
    pub const NONE: Self = Self {
        hotplug_io_size: 0,
        hotplug_mmio_size: 0,
        hotplug_mmio_pref_size: 0,
    };
}

impl Default for AssignPolicy {
    fn default() -> Self {
        Self::LINUX
    }
}

/// `calculate_memsize()` with no optional part: `ALIGN(max(size,
/// min_size), align)`.
#[inline]
#[must_use]
pub const fn calculate_memsize(size: u64, min_size: u64, align: u64) -> u64 {
    let s = if size > min_size { size } else { min_size };
    align_up(s, align)
}

/// `calculate_iosize()` with no optional part: `size` is the sum of
/// resources below 1 KiB, `size1` of those at or above; the result is
/// `ALIGN(max(max(size, min_size) + size1, old_size), align)`.
#[inline]
#[must_use]
pub const fn calculate_iosize(
    size: u64,
    min_size: u64,
    size1: u64,
    old_size: u64,
    align: u64,
) -> u64 {
    let s = if size < min_size { min_size } else { size };
    let s = s + size1;
    let s = if s > old_size { s } else { old_size };
    align_up(s, align)
}

/// `aligns[]`: one accumulator per power of two from 1 MiB up (28 orders,
/// 1 MiB to 128 TiB).
pub const ALIGN_ORDERS: usize = 28;
/// `__ffs(SZ_1M)`.
const MB_SHIFT: u32 = 20;

/// `calculate_head_align()`: given the total of resources at each
/// alignment order below `max_order` (`aligns`, index = order above 1 MiB),
/// the smallest head alignment such that the smaller resources can fill
/// the head room left by reducing the largest's alignment.
#[must_use]
pub fn calculate_head_align(aligns: &[u64; ALIGN_ORDERS], max_order: u32) -> u64 {
    let max_order = max_order.min(ALIGN_ORDERS as u32 - 1);
    let mut head_align: u64 = 1u64 << (max_order + MB_SHIFT);
    let mut remainder: u64 = 0;
    for order in (0..max_order).rev() {
        let align1: u64 = 1u64 << (order + MB_SHIFT);
        remainder = remainder.saturating_add(aligns[order as usize]);
        while head_align > align1 && remainder >= head_align / 2 {
            head_align /= 2;
            remainder -= head_align;
        }
    }
    head_align
}

/// `pci_min_window_alignment()` without the arch hook.
#[must_use]
pub const fn min_window_alignment(kind: WindowKind, io_gran: IoGranularity) -> u64 {
    match kind {
        WindowKind::Io => match io_gran {
            IoGranularity::K4 => PCI_P2P_DEFAULT_IO_ALIGN,
            IoGranularity::K1 => PCI_P2P_DEFAULT_IO_ALIGN_1K,
        },
        WindowKind::Mem | WindowKind::Pref => PCI_P2P_DEFAULT_MEM_ALIGN,
    }
}

/// `pbus_select_window_for_type()` for a bus behind `bridge`: which of its
/// windows a resource of `kind` goes to, or `None` if none fits (no I/O
/// window for an I/O BAR). A 64-bit prefetchable resource goes to the
/// prefetchable window; a 32-bit prefetchable one goes there only if the
/// window is 32-bit (a 64-bit window may sit above 4 GiB).
#[must_use]
pub const fn select_bridge_window(bridge: &BridgeInfo, kind: BarKind) -> Option<WindowKind> {
    match kind {
        BarKind::Io => {
            if bridge.io_window.is_some() {
                Some(WindowKind::Io)
            } else {
                None
            }
        }
        BarKind::Mem32 { prefetch } | BarKind::Mem64 { prefetch } => {
            if !prefetch || bridge.pref_window.is_none() {
                return Some(WindowKind::Mem);
            }
            if kind.is_64() || !bridge.pref_is_64() {
                Some(WindowKind::Pref)
            } else {
                Some(WindowKind::Mem)
            }
        }
    }
}

/// `pbus_select_window_for_type()` on the root bus: the host aperture a
/// resource of `kind` goes to (`find_bus_resource_of_type()` with its
/// fallbacks: drop `MEM_64`, then drop `PREFETCH`).
#[must_use]
pub const fn select_host_window(host: &HostWindows, kind: BarKind) -> Option<WindowKind> {
    match kind {
        BarKind::Io => {
            if host.io.is_some() {
                Some(WindowKind::Io)
            } else {
                None
            }
        }
        BarKind::Mem32 { prefetch } | BarKind::Mem64 { prefetch } => {
            // A 64-bit prefetchable resource takes the prefetchable aperture
            // whatever its width (Linux drops `MEM_64` and finds it). A
            // 32-bit one takes it only when the aperture is 32-bit: in a
            // 64-bit aperture Linux fails it above 4 GiB and
            // `__pci_assign_resource()` retries without `PREFETCH`, so it
            // ends up in the memory aperture; we choose that directly.
            if prefetch && host.pref.is_some() && (kind.is_64() || !host.pref_is_64) {
                return Some(WindowKind::Pref);
            }
            if host.mem.is_some() {
                Some(WindowKind::Mem)
            } else {
                None
            }
        }
    }
}

/// `pdev_resources_assignable()`: classless devices, host bridges and
/// firmware-enabled IOAPICs are not touched.
#[must_use]
pub const fn resources_assignable(f: &Function) -> bool {
    let class = f.header.class16();
    if class == PCI_CLASS_NOT_DEFINED || class == PCI_CLASS_BRIDGE_HOST {
        return false;
    }
    if class == PCI_CLASS_SYSTEM_PIC && f.header.command & PCI_COMMAND_DECODE_ENABLE != 0 {
        return false;
    }
    true
}

/// One request against a bus's window: a function's BAR/ROM or a child
/// bridge's window.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
struct Req {
    /// Index of the function in the topology.
    func: usize,
    /// 0..6 a BAR, 6 the ROM, 7 + `WindowKind` a child bridge window.
    slot: u8,
    size: u64,
    align: u64,
    /// The highest address the register can hold.
    limit: u64,
}

/// The resource type a bridge window of kind `wk` asks its parent for.
const fn window_kind_as_bar(b: &BridgeInfo, wk: WindowKind) -> BarKind {
    match wk {
        WindowKind::Io => BarKind::Io,
        WindowKind::Mem => BarKind::Mem32 { prefetch: false },
        WindowKind::Pref => {
            if b.pref_is_64() {
                BarKind::Mem64 { prefetch: true }
            } else {
                BarKind::Mem32 { prefetch: true }
            }
        }
    }
}

const SLOT_ROM: u8 = 6;
const SLOT_WINDOW0: u8 = 7;

/// Visit every assignable request on `bus` that targets `window`
/// (through `select`), in topology order.
fn for_each_request<const N: usize>(
    topo: &Topology<N>,
    bus: u8,
    want: WindowKind,
    select: &impl Fn(BarKind) -> Option<WindowKind>,
    mut f: impl FnMut(Req),
) {
    for (idx, func) in topo.iter().enumerate() {
        if func.bdf.bus != bus || !resources_assignable(func) {
            continue;
        }
        for (i, r) in func.resources() {
            if r.fixed {
                continue;
            }
            if select(r.kind) == Some(want) {
                f(Req {
                    func: idx,
                    slot: i,
                    size: r.size,
                    align: r.align,
                    limit: if r.kind.is_64() { u64::MAX } else { MAX_MEM_32 },
                });
            }
        }
        if let Some(rom) = func.rom
            && select(rom.res.kind) == Some(want)
            && rom.res.size != 0
        {
            f(Req {
                func: idx,
                slot: SLOT_ROM,
                size: rom.res.size,
                align: rom.res.align,
                limit: MAX_MEM_32,
            });
        }
        if let Some(b) = func.bridge {
            // A child bridge's windows are requests like BARs of the
            // matching type (`IORESOURCE_IO`, `MEM`, `MEM | PREFETCH
            // [| MEM_64]`), so they fall back the same way: a prefetchable
            // window lands in the parent's memory window when the parent
            // has no prefetchable one.
            for wk in WindowKind::ALL {
                let w = b.windows[wk.index()];
                if !b.has_window(wk)
                    || w.size == 0
                    || select(window_kind_as_bar(&b, wk)) != Some(want)
                {
                    continue;
                }
                f(Req {
                    func: idx,
                    slot: SLOT_WINDOW0 + wk.index() as u8,
                    size: w.size,
                    align: w.align,
                    limit: if wk == WindowKind::Pref && b.pref_is_64() {
                        u64::MAX
                    } else {
                        MAX_MEM_32
                    },
                });
            }
        }
    }
}

/// How many bytes the requests on `bus` for `want` take when [`assign`]
/// places them (largest alignment first, first fit) from a start aligned
/// to `min_align`, which is at least every request's alignment, so the
/// answer does not depend on where the window lands. Windows are sized
/// to at least this, so what was sized always fits.
fn packed_size<const N: usize>(
    topo: &Topology<N>,
    bus: u8,
    want: WindowKind,
    select: &impl Fn(BarKind) -> Option<WindowKind>,
    min_align: u64,
) -> u64 {
    let base = min_align.max(1);
    let mut a = Allocator::new(Range::new(base, u64::MAX));
    let mut end = base;
    for shift in (0..64u32).rev() {
        for_each_request(topo, bus, want, select, |r| {
            let al = r
                .align
                .max(1)
                .checked_next_power_of_two()
                .unwrap_or(1 << 63);
            if al.trailing_zeros() == shift
                && let Some(g) = a.alloc(r.size, r.align)
            {
                end = end.max(g.end.saturating_add(1));
            }
        });
    }
    end - base
}

/// `pbus_size_mem()` for one memory window of the bridge above `bus`:
/// `(size, min_align)`, size 0 meaning "disable the window".
fn size_mem<const N: usize>(
    topo: &Topology<N>,
    bus: u8,
    bridge: &BridgeInfo,
    want: WindowKind,
    add_size: u64,
) -> (u64, u64) {
    let mut aligns = [0u64; ALIGN_ORDERS];
    let mut max_order = 0u32;
    let mut size = 0u64;
    let mut max_align = 1u64;
    let sel = |k: BarKind| select_bridge_window(bridge, k);
    for_each_request(topo, bus, want, &sel, |r| {
        let align = r.align.max(1);
        max_align = max_align.max(align.checked_next_power_of_two().unwrap_or(1 << 63));
        let order = align.trailing_zeros().saturating_sub(MB_SHIFT);
        if order as usize >= ALIGN_ORDERS {
            // "disabling; bad alignment"
            return;
        }
        size = size.saturating_add(r.size.max(align));
        if r.size <= align {
            aligns[order as usize] = aligns[order as usize].saturating_add(align);
        }
        max_order = max_order.max(order);
    });
    let win_align = min_window_alignment(want, IoGranularity::K4);
    // Linux lets the window start at `calculate_head_align()`, below the
    // largest alignment inside, betting that smaller resources fill the
    // head. First-fit placement in descending alignment does not always
    // manage that (the window would then be too small), so the start is
    // aligned to the largest alignment inside: the layout is then the
    // same wherever the window lands, and `packed_size()` is exact.
    let min_align = calculate_head_align(&aligns, max_order)
        .max(win_align)
        .max(max_align);
    let size0 = calculate_memsize(size, add_size, win_align);
    let packed = packed_size(topo, bus, want, &sel, min_align);
    (size0.max(align_up(packed, win_align)), min_align)
}

/// `pbus_size_io()`.
fn size_io<const N: usize>(
    topo: &Topology<N>,
    bus: u8,
    bridge: &BridgeInfo,
    add_size: u64,
) -> (u64, u64) {
    let gran = bridge.io_window.unwrap_or(IoGranularity::K4);
    let mut min_align = min_window_alignment(WindowKind::Io, gran);
    let mut size = 0u64;
    let mut size1 = 0u64;
    let sel = |k: BarKind| select_bridge_window(bridge, k);
    for_each_request(topo, bus, WindowKind::Io, &sel, |r| {
        if r.size < 1024 {
            size += r.size;
        } else {
            size1 += r.size;
        }
        min_align = min_align.max(r.align);
    });
    let size0 = calculate_iosize(size, add_size, size1, 0, min_align);
    let packed = packed_size(topo, bus, WindowKind::Io, &sel, min_align);
    (size0.max(align_up(packed, min_align)), min_align)
}

/// `__pci_bus_size_bridges()`: compute every bridge window's size and
/// alignment, deepest buses first (a child's window is a request on its
/// parent's bus). Buses are processed in descending number, which is
/// bottom-up for depth-first numbering.
pub fn size_bridges<const N: usize>(topo: &mut Topology<N>, policy: &AssignPolicy) {
    let (first, last) = (topo.root_bus, topo.max_bus);
    size_bridges_in(topo, policy, first, last);
}

/// [`size_bridges`] for the bridges whose secondary bus is in
/// `first..=last`, deepest first.
fn size_bridges_in<const N: usize>(
    topo: &mut Topology<N>,
    policy: &AssignPolicy,
    first: u8,
    last: u8,
) {
    if last < first {
        return;
    }
    let mut bus = last;
    loop {
        if let Some(bi) = topo.bridge_index_of(bus) {
            let b = topo
                .get(bi)
                .and_then(|f| f.bridge)
                .unwrap_or(BridgeInfo::new(BusNumbers::default()));
            let hp = b.hotplug;
            let (io_sz, io_al) = if b.has_window(WindowKind::Io) {
                size_io(topo, bus, &b, if hp { policy.hotplug_io_size } else { 0 })
            } else {
                (0, 0)
            };
            let (pref_sz, pref_al) = if b.has_window(WindowKind::Pref) {
                size_mem(
                    topo,
                    bus,
                    &b,
                    WindowKind::Pref,
                    if hp { policy.hotplug_mmio_pref_size } else { 0 },
                )
            } else {
                (0, 0)
            };
            let (mem_sz, mem_al) = size_mem(
                topo,
                bus,
                &b,
                WindowKind::Mem,
                if hp { policy.hotplug_mmio_size } else { 0 },
            );
            if let Some(f) = topo.get_mut(bi)
                && let Some(b) = f.bridge.as_mut()
            {
                // A window already placed (firmware's, kept) stays as it is.
                for (k, size, align) in [
                    (WindowKind::Io, io_sz, io_al),
                    (WindowKind::Mem, mem_sz, mem_al),
                    (WindowKind::Pref, pref_sz, pref_al),
                ] {
                    if b.windows[k.index()].range.is_none() {
                        b.windows[k.index()] = Window {
                            size,
                            align,
                            range: None,
                        };
                    }
                }
            }
        }
        if bus == first {
            break;
        }
        bus -= 1;
    }
}

/// Free gaps an [`Allocator`] remembers.
pub const ALLOC_HOLES: usize = 8;

/// A first-fit allocator over one window (`allocate_resource()` within a
/// parent): a bump pointer, plus up to [`ALLOC_HOLES`] gaps that
/// alignment padding left behind it, which later (smaller) requests fill
/// first. With requests in descending alignment, as this crate issues
/// them, this places a window's resources the way Linux's
/// `calculate_head_align()` sized it for: small ones in the head below
/// the first large one.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct Allocator {
    next: u64,
    end: u64,
    /// The last byte of the address space was handed out.
    full: bool,
    holes: [Option<Range>; ALLOC_HOLES],
}

/// The last address a 32-bit BAR, the ROM, a bridge's non-prefetchable
/// window or a 32-bit prefetchable window can hold
/// (`PCIBIOS_MAX_MEM_32` in `pci_bus_alloc_from_region()`).
pub const MAX_MEM_32: u64 = 0xffff_ffff;

/// `size` bytes aligned to `m + 1` inside `r`, ending at most at `limit`.
const fn fit(r: Range, size: u64, m: u64, limit: u64) -> Option<Range> {
    let Some(b) = r.start.checked_add(m) else {
        return None;
    };
    let base = b & !m;
    let Some(last) = base.checked_add(size - 1) else {
        return None;
    };
    if last > r.end || last > limit {
        return None;
    }
    Some(Range::new(base, last))
}

impl Allocator {
    /// Over `window`.
    #[must_use]
    pub const fn new(window: Range) -> Self {
        Self {
            next: window.start,
            end: window.end,
            full: window.end < window.start,
            holes: [None; ALLOC_HOLES],
        }
    }
    /// The bump pointer: nothing at or above it has been handed out.
    #[must_use]
    pub const fn next_free(&self) -> Option<u64> {
        if self.full { None } else { Some(self.next) }
    }
    /// Never hand out anything at or below `addr` (claimed elsewhere).
    pub fn reserve_through(&mut self, addr: u64) {
        if self.full || addr < self.next {
            return;
        }
        if addr >= self.end {
            self.full = true;
        } else {
            self.next = addr + 1;
        }
        for h in &mut self.holes {
            if h.is_some_and(|r| r.start <= addr) {
                *h = None;
            }
        }
    }
    /// Allocate `size` bytes at a multiple of `align` (rounded up to a
    /// power of two).
    pub fn alloc(&mut self, size: u64, align: u64) -> Option<Range> {
        self.alloc_below(size, align, u64::MAX)
    }
    fn remember(&mut self, r: Range) {
        if r.is_empty() {
            return;
        }
        if let Some(slot) = self.holes.iter_mut().find(|h| h.is_none()) {
            *slot = Some(r);
        }
    }
    /// [`alloc`](Self::alloc) with the range's last byte at most `limit`
    /// ([`MAX_MEM_32`] for a resource that cannot hold a 64-bit address).
    /// A failed request leaves the allocator unchanged.
    pub fn alloc_below(&mut self, size: u64, align: u64, limit: u64) -> Option<Range> {
        if size == 0 {
            return None;
        }
        let m = align.max(1).checked_next_power_of_two()? - 1;
        // First fit among the remembered gaps.
        for i in 0..ALLOC_HOLES {
            let Some(h) = self.holes[i] else { continue };
            if let Some(got) = fit(h, size, m, limit) {
                self.holes[i] = None;
                if got.start > h.start {
                    self.remember(Range::new(h.start, got.start - 1));
                }
                if got.end < h.end {
                    self.remember(Range::new(got.end + 1, h.end));
                }
                return Some(got);
            }
        }
        if self.full {
            return None;
        }
        let got = fit(Range::new(self.next, self.end), size, m, limit)?;
        if got.start > self.next {
            self.remember(Range::new(self.next, got.start - 1));
        }
        match got.end.checked_add(1) {
            Some(n) => self.next = n,
            None => self.full = true,
        }
        Some(got)
    }
}

/// What assignment achieved.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Default)]
pub struct AssignOutcome {
    /// Resources assigned.
    pub assigned: usize,
    /// Resources that did not fit (left `addr: None`).
    pub failed: usize,
}

/// Assign the requests on `bus` from `windows` (one allocator per
/// [`WindowKind`]), largest alignment first, stable in topology order.
fn assign_bus<const N: usize>(
    topo: &mut Topology<N>,
    bus: u8,
    allocs: &mut [Option<Allocator>; 3],
    select: &impl Fn(BarKind) -> Option<WindowKind>,
    out: &mut AssignOutcome,
) {
    for want in WindowKind::ALL {
        // Resources already placed (firmware's, kept) are claimed: new
        // ones go after the last of them, so nothing overlaps.
        let mut claimed_end: Option<u64> = None;
        for_each_request(topo, bus, want, select, |r| {
            if let Some(e) = topo.get(r.func).and_then(|f| request_range(f, r.slot)) {
                claimed_end = Some(claimed_end.map_or(e.end, |c| c.max(e.end)));
            }
        });
        if let (Some(e), Some(a)) = (claimed_end, allocs[want.index()].as_mut()) {
            a.reserve_through(e);
        }
        // Repeatedly pick the unassigned request with the largest
        // alignment (first in topology order on ties).
        loop {
            let mut best: Option<Req> = None;
            for_each_request(topo, bus, want, select, |r| {
                let unassigned = match topo.get(r.func) {
                    Some(f) => request_unassigned(f, r.slot),
                    None => false,
                };
                if unassigned && best.is_none_or(|b| r.align > b.align) {
                    best = Some(r);
                }
            });
            let Some(r) = best else { break };
            let got = allocs[want.index()]
                .as_mut()
                .and_then(|a| a.alloc_below(r.size, r.align, r.limit));
            if let Some(range) = got {
                out.assigned += 1;
                set_request(topo, r, Some(range));
            } else {
                out.failed += 1;
                // Mark as decided so the loop advances: a failed
                // request keeps `addr: None` but is skipped via the
                // sentinel.
                set_request_failed(topo, r);
            }
        }
    }
}

/// The range a request already holds, if any.
fn request_range(f: &Function, slot: u8) -> Option<Range> {
    if slot < 6 {
        f.bars[usize::from(slot)]
            .resource()
            .and_then(Resource::range)
    } else if slot == SLOT_ROM {
        f.rom.and_then(|r| r.res.range())
    } else {
        f.bridge
            .and_then(|b| b.windows[usize::from(slot - SLOT_WINDOW0)].range)
    }
}

fn request_unassigned(f: &Function, slot: u8) -> bool {
    if slot < 6 {
        f.bars[usize::from(slot)]
            .resource()
            .is_some_and(|r| r.addr.is_none() && !r.fixed)
    } else if slot == SLOT_ROM {
        f.rom.is_some_and(|r| r.res.addr.is_none() && !r.res.fixed)
    } else {
        let w = usize::from(slot - SLOT_WINDOW0);
        f.bridge
            .is_some_and(|b| b.windows[w].range.is_none() && b.windows[w].size != 0)
    }
}

fn set_request<const N: usize>(topo: &mut Topology<N>, r: Req, range: Option<Range>) {
    let Some(f) = topo.get_mut(r.func) else {
        return;
    };
    if r.slot < 6 {
        if let Some(res) = f.bars[usize::from(r.slot)].resource_mut() {
            res.addr = range.map(|x| x.start);
        }
    } else if r.slot == SLOT_ROM {
        if let Some(rom) = f.rom.as_mut() {
            rom.res.addr = range.map(|x| x.start);
        }
    } else if let Some(b) = f.bridge.as_mut() {
        b.windows[usize::from(r.slot - SLOT_WINDOW0)].range = range;
    }
}

/// A failed request is marked `fixed` (Linux's `reset_resource()` zeroes
/// its flags so it is never retried); `addr` stays `None`.
fn set_request_failed<const N: usize>(topo: &mut Topology<N>, r: Req) {
    let Some(f) = topo.get_mut(r.func) else {
        return;
    };
    if r.slot < 6 {
        if let Some(res) = f.bars[usize::from(r.slot)].resource_mut() {
            res.fixed = true;
        }
    } else if r.slot == SLOT_ROM {
        if let Some(rom) = f.rom.as_mut() {
            rom.res.fixed = true;
        }
    } else if let Some(b) = f.bridge.as_mut() {
        b.windows[usize::from(r.slot - SLOT_WINDOW0)].size = 0;
    }
}

/// Forget every address that is not `fixed`: BARs, ROMs and bridge
/// windows become unassigned, so [`assign`] lays the whole tree out
/// afresh (what `pci=realloc` with `pcibios_assign_all_busses()` amounts
/// to). [`assign`] does not claim addresses left by firmware: a tree that
/// mixes firmware addresses with new ones must be released first, or
/// fully firmware-assigned and not passed to [`assign`] at all.
pub fn release<const N: usize>(topo: &mut Topology<N>) {
    for f in topo.iter_mut() {
        for b in &mut f.bars {
            if let Some(r) = b.resource_mut()
                && !r.fixed
            {
                r.addr = None;
            }
        }
        if let Some(rom) = f.rom.as_mut()
            && !rom.res.fixed
        {
            rom.res.addr = None;
        }
        if let Some(b) = f.bridge.as_mut() {
            for w in &mut b.windows {
                w.range = None;
            }
        }
    }
}

/// `pci_bus_assign_resources()`: top-down from the root bus, each bus's
/// requests from its parent window (the host apertures on the root). Call
/// [`size_bridges`] first.
pub fn assign<const N: usize>(topo: &mut Topology<N>, host: &HostWindows) -> AssignOutcome {
    let mut out = AssignOutcome::default();
    // Root bus.
    let mut allocs = [
        host.io.map(Allocator::new),
        host.mem.map(Allocator::new),
        host.pref.map(Allocator::new),
    ];
    let root = topo.root_bus;
    let h = *host;
    assign_bus(
        topo,
        root,
        &mut allocs,
        &|k| select_host_window(&h, k),
        &mut out,
    );
    // Then every other bus in ascending order (a child's window was
    // assigned when its parent bus was processed).
    if root < topo.max_bus {
        let last = topo.max_bus;
        assign_buses(topo, root + 1, last, &mut out);
    }
    out
}

/// After [`rescan_bridge`](crate::enumerate::rescan_bridge): size the
/// bridges found behind the bridge at index `bridge` and place
/// everything below it inside its existing windows (the hotplug reserve
/// [`AssignPolicy`] sized them with). Then [`program`] writes the result.
pub fn assign_below<const N: usize>(
    topo: &mut Topology<N>,
    bridge: usize,
    policy: &AssignPolicy,
) -> AssignOutcome {
    let mut out = AssignOutcome::default();
    let Some(b) = topo.get(bridge).and_then(|f| f.bridge) else {
        return out;
    };
    let (sec, sub) = (b.buses.secondary, b.buses.subordinate);
    if sec < sub {
        size_bridges_in(topo, policy, sec + 1, sub);
    }
    assign_buses(topo, sec, sub, &mut out);
    out
}

/// Assign every bus in `first..=last` from its bridge's windows, in
/// ascending order.
fn assign_buses<const N: usize>(
    topo: &mut Topology<N>,
    first: u8,
    last: u8,
    out: &mut AssignOutcome,
) {
    let mut bus = first;
    while bus <= last {
        if let Some(bf) = topo.bridge_of(bus)
            && let Some(b) = bf.bridge
        {
            let mut allocs = [
                b.windows[0].range.map(Allocator::new),
                b.windows[1].range.map(Allocator::new),
                b.windows[2].range.map(Allocator::new),
            ];
            assign_bus(
                topo,
                bus,
                &mut allocs,
                &|k| select_bridge_window(&b, k),
                out,
            );
        }
        if bus == u8::MAX {
            break;
        }
        bus += 1;
    }
}

/// Every assigned memory/I/O range in the topology (BARs, ROMs with an
/// address, bridge windows), for a caller checking the plan.
pub fn assigned_ranges<const N: usize>(
    topo: &Topology<N>,
) -> impl Iterator<Item = (crate::bus::Bdf, u8, Range)> + '_ {
    topo.iter().flat_map(|f| {
        let bars = f
            .resources()
            .filter_map(move |(i, r)| r.range().map(|x| (f.bdf, i, x)));
        let rom = f
            .rom
            .and_then(|r| r.res.range().map(|x| (f.bdf, SLOT_ROM, x)));
        let wins = f.bridge.into_iter().flat_map(move |b| {
            WindowKind::ALL.into_iter().filter_map(move |w| {
                b.windows[w.index()]
                    .range
                    .map(|x| (f.bdf, SLOT_WINDOW0 + w.index() as u8, x))
            })
        });
        bars.chain(rom).chain(wins)
    })
}

/// Write the plan to the devices: every assigned BAR
/// (`pci_update_resource()`), every ROM that was enabled, and every bridge's
/// windows in `__pci_setup_bridge()` order (I/O, memory, prefetchable).
/// Unassigned windows are closed. A function with
/// [`Quirks::MMIO_ALWAYS_ON`](crate::quirks::Quirks::MMIO_ALWAYS_ON) keeps
/// decoding on around a 64-bit BAR update.
pub fn program<C: ConfigSpace + ?Sized, const N: usize>(
    topo: &Topology<N>,
    cfg: &C,
) -> Result<(), Error> {
    for f in topo.iter() {
        let fc = cfg.function(f.bdf);
        let always_on = f.quirks.contains(crate::quirks::Quirks::MMIO_ALWAYS_ON);
        for (i, r) in f.resources() {
            if let Some(addr) = r.addr {
                bar::program_bar(&fc, f.bdf, i, r.kind, addr, always_on)?;
            }
        }
        if let Some(rom) = f.rom
            && let Some(addr) = rom.res.addr
        {
            // linux: pci_std_update_resource(): a disabled ROM BAR that
            // overlaps another BAR is programmed anyway (rom_bar_overlap).
            let overlap = f.quirks.contains(crate::quirks::Quirks::ROM_BAR_OVERLAP);
            bar::program_rom(&fc, f.bdf, rom.reg, addr, rom.enabled, overlap)?;
        }
        if let Some(b) = f.bridge {
            if let Some(gran) = b.io_window {
                bridge::program_io(&fc, b.windows[WindowKind::Io.index()].range, gran);
            }
            bridge::program_mem(&fc, b.windows[WindowKind::Mem.index()].range);
            if let Some(is_64) = b.pref_window {
                bridge::program_pref(&fc, b.windows[WindowKind::Pref.index()].range, is_64);
            }
        }
    }
    Ok(())
}

/// `pci_enable_bridge()` for every bridge: memory and I/O decoding plus
/// bus mastering, so transactions are forwarded both ways.
pub fn enable_bridges<C: ConfigSpace + ?Sized, const N: usize>(topo: &Topology<N>, cfg: &C) {
    use crate::regs::{PCI_COMMAND_IO, PCI_COMMAND_MASTER, PCI_COMMAND_MEMORY};
    for f in topo.iter().filter(|f| f.is_bridge()) {
        let fc = cfg.function(f.bdf);
        let cmd = hw::PciConfig::read16(&fc, PCI_COMMAND);
        let want = cmd
            | PCI_COMMAND_MEMORY
            | PCI_COMMAND_MASTER
            | if f.bridge.is_some_and(|b| b.io_window.is_some()) {
                PCI_COMMAND_IO
            } else {
                0
            };
        if want != cmd {
            hw::PciConfig::write16(&fc, PCI_COMMAND, want);
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::bus::Bdf;
    use crate::header::{Header, HeaderType};
    use crate::topology::{Bar, BridgeInfo, CapPositions, Rom};
    use crate::wire::bridge::BusNumbers;
    use hw::PciId;
    use proptest::prelude::*;

    fn res(kind: BarKind, size: u64) -> Resource {
        Resource {
            kind,
            size,
            align: size,
            addr: None,
            fixed: false,
        }
    }
    fn ep(bus: u8, dev: u8, bars: &[(usize, BarKind, u64)]) -> Function {
        let mut f = Function {
            bdf: Bdf::new(bus, dev, 0),
            header: Header {
                id: PciId::new(0x8086, 0x10d3),
                command: 0,
                status: 0,
                revision: 0,
                class: 0x0002_0000,
                header_type: HeaderType::Normal,
                multifunction: false,
                interrupt_pin: 1,
                interrupt_line: 0,
                subsystem: None,
                buses: None,
            },
            bars: [Bar::Unused; 6],
            rom: None,
            bridge: None,
            pcie: None,
            cfg_size: 256,
            caps: CapPositions::default(),
            mpss: 0,
            link_active_reporting: false,
            quirks: crate::quirks::Quirks::NONE,
        };
        for (i, k, s) in bars {
            f.bars[*i] = Bar::Res(res(*k, *s));
            if k.is_64() {
                f.bars[*i + 1] = Bar::UpperHalf;
            }
        }
        f
    }
    fn br(
        bus: u8,
        dev: u8,
        secondary: u8,
        subordinate: u8,
        io: bool,
        pref64: Option<bool>,
    ) -> Function {
        let mut f = ep(bus, dev, &[]);
        f.header.class = 0x0006_0400;
        f.header.header_type = HeaderType::Bridge;
        let mut b = BridgeInfo::new(BusNumbers {
            primary: bus,
            secondary,
            subordinate,
            sec_latency: 0,
        });
        b.io_window = io.then_some(IoGranularity::K4);
        b.pref_window = pref64;
        f.bridge = Some(b);
        f
    }

    #[test]
    fn linux_size_arithmetic() {
        assert_eq!(calculate_memsize(0x3000, 0, 1 << 20), 1 << 20);
        assert_eq!(calculate_memsize(0x10_0000, 0x20_0000, 1 << 20), 0x20_0000);
        assert_eq!(calculate_memsize(0, 0, 1 << 20), 0);
        assert_eq!(calculate_iosize(32, 0, 0, 0, 4096), 4096);
        assert_eq!(calculate_iosize(0, 256, 0, 0, 4096), 4096);
        assert_eq!(calculate_iosize(0, 0, 0, 0, 4096), 0);
        assert_eq!(calculate_iosize(100, 0, 4096, 0, 4096), 8192);
        let mut a = [0u64; ALIGN_ORDERS];
        // One 4 MiB resource: head align 4 MiB.
        assert_eq!(calculate_head_align(&a, 2), 4 << 20);
        // Plus two 1 MiB resources: head room of 2 MiB can be filled by
        // them, so 2 MiB suffices.
        a[0] = 2 << 20;
        assert_eq!(calculate_head_align(&a, 2), 2 << 20);
        // Plus one more: 1 MiB.
        a[0] = 3 << 20;
        assert_eq!(calculate_head_align(&a, 2), 1 << 20);
        assert_eq!(calculate_head_align(&[0; ALIGN_ORDERS], 0), 1 << 20);
        assert_eq!(
            min_window_alignment(WindowKind::Io, IoGranularity::K1),
            1024
        );
        assert_eq!(
            min_window_alignment(WindowKind::Pref, IoGranularity::K4),
            1 << 20
        );
    }

    #[test]
    fn window_selection() {
        let mut b = BridgeInfo::new(BusNumbers::default());
        assert_eq!(select_bridge_window(&b, BarKind::Io), None);
        assert_eq!(
            select_bridge_window(&b, BarKind::Mem64 { prefetch: true }),
            Some(WindowKind::Mem)
        );
        b.io_window = Some(IoGranularity::K4);
        b.pref_window = Some(true);
        assert_eq!(select_bridge_window(&b, BarKind::Io), Some(WindowKind::Io));
        assert_eq!(
            select_bridge_window(&b, BarKind::Mem64 { prefetch: true }),
            Some(WindowKind::Pref)
        );
        // 32-bit prefetchable under a 64-bit window: non-pref window.
        assert_eq!(
            select_bridge_window(&b, BarKind::Mem32 { prefetch: true }),
            Some(WindowKind::Mem)
        );
        b.pref_window = Some(false);
        assert_eq!(
            select_bridge_window(&b, BarKind::Mem32 { prefetch: true }),
            Some(WindowKind::Pref)
        );
        assert_eq!(
            select_bridge_window(&b, BarKind::Mem64 { prefetch: true }),
            Some(WindowKind::Pref)
        );
        assert_eq!(
            select_bridge_window(&b, BarKind::Mem32 { prefetch: false }),
            Some(WindowKind::Mem)
        );
        let host = HostWindows {
            io: None,
            mem: Some(Range::new(0x1000_0000, 0x3eff_ffff)),
            pref: None,
            pref_is_64: false,
        };
        assert_eq!(select_host_window(&host, BarKind::Io), None);
        assert_eq!(
            select_host_window(&host, BarKind::Mem64 { prefetch: true }),
            Some(WindowKind::Mem)
        );
        let host2 = HostWindows {
            pref: Some(Range::new(0x8_0000_0000, 0xf_ffff_ffff)),
            pref_is_64: true,
            ..host
        };
        assert_eq!(
            select_host_window(&host2, BarKind::Mem64 { prefetch: true }),
            Some(WindowKind::Pref)
        );
        assert_eq!(
            select_host_window(&host2, BarKind::Mem32 { prefetch: true }),
            Some(WindowKind::Mem)
        );
        assert_eq!(
            select_host_window(&HostWindows::default(), BarKind::Mem32 { prefetch: false }),
            None
        );
        let mut hb = ep(0, 0, &[]);
        hb.header.class = 0x0006_0000;
        assert!(!resources_assignable(&hb));
        assert!(resources_assignable(&ep(0, 1, &[])));
    }

    #[test]
    fn sizes_and_assigns_a_small_tree() {
        // bus 0: root port (dev 1) -> bus 1: switch upstream (dev 0) -> bus 2:
        // two downstream ports (dev 0, dev 1) -> buses 3, 4 with endpoints.
        let mut t = Topology::<16>::new();
        t.push(ep(
            0,
            2,
            &[
                (0, BarKind::Mem32 { prefetch: false }, 0x4000),
                (2, BarKind::Io, 32),
            ],
        ))
        .unwrap();
        t.push(br(0, 1, 1, 4, true, Some(true))).unwrap();
        t.push(br(1, 0, 2, 4, true, Some(true))).unwrap();
        t.push(br(2, 0, 3, 3, true, Some(true))).unwrap();
        let mut e3 = ep(
            3,
            0,
            &[
                (0, BarKind::Mem32 { prefetch: false }, 0x2_0000),
                (1, BarKind::Mem64 { prefetch: true }, 0x10_0000),
                (3, BarKind::Io, 32),
            ],
        );
        e3.rom = Some(Rom {
            res: res(BarKind::Mem32 { prefetch: true }, 0x1_0000),
            enabled: true,
            reg: 0x30,
        });
        t.push(e3).unwrap();
        t.push(br(2, 1, 4, 4, true, Some(true))).unwrap();
        t.push(ep(4, 0, &[(0, BarKind::Mem32 { prefetch: false }, 0x1000)]))
            .unwrap();
        t.max_bus = 4;
        size_bridges(&mut t, &AssignPolicy::NONE);
        // Bus 3's bridge: mem = 128K + 64K ROM (prefetch 32-bit under a
        // 64-bit window goes to mem) rounded to 1 MiB; pref = 1 MiB; io 4K.
        let b3 = t.bridge_of(3).unwrap().bridge.unwrap();
        assert_eq!(b3.windows[1].size, 1 << 20);
        assert_eq!(b3.windows[1].align, 1 << 20);
        assert_eq!(b3.windows[2].size, 1 << 20);
        assert_eq!(b3.windows[0].size, 4096);
        // Bus 4's bridge: one 4K BAR -> 1 MiB mem, no pref, no io.
        let b4 = t.bridge_of(4).unwrap().bridge.unwrap();
        assert_eq!(b4.windows[1].size, 1 << 20);
        assert_eq!(b4.windows[2].size, 0);
        assert_eq!(b4.windows[0].size, 0);
        // Bus 2's bridge (upstream): sums its children: mem 2 MiB, pref 1 MiB, io 4K.
        let b2 = t.bridge_of(2).unwrap().bridge.unwrap();
        assert_eq!(b2.windows[1].size, 2 << 20);
        assert_eq!(b2.windows[2].size, 1 << 20);
        assert_eq!(b2.windows[0].size, 4096);
        let b1 = t.bridge_of(1).unwrap().bridge.unwrap();
        assert_eq!(b1.windows[1].size, 2 << 20);
        let host = HostWindows {
            io: Some(Range::new(0x1000, 0xffff)),
            mem: Some(Range::new(0x1000_0000, 0x3eff_ffff)),
            pref: Some(Range::new(0x8_0000_0000, 0x8_0fff_ffff)),
            pref_is_64: true,
        };
        let out = assign(&mut t, &host);
        assert_eq!(out.failed, 0);
        // Everything assigned, aligned, within its parent, non-overlapping.
        let all: std::vec::Vec<_> = assigned_ranges(&t).collect();
        assert_eq!(out.assigned, all.len());
        for (i, (bdf_a, slot_a, ra)) in all.iter().enumerate() {
            for (bdf_b, slot_b, rb) in all.iter().skip(i + 1) {
                let a_is_window = *slot_a >= SLOT_WINDOW0;
                let b_is_window = *slot_b >= SLOT_WINDOW0;
                // A window may contain things behind it; two leaves never overlap.
                if !a_is_window && !b_is_window {
                    assert!(
                        !ra.overlaps(rb),
                        "{bdf_a} {slot_a} {ra:?} overlaps {bdf_b} {slot_b} {rb:?}"
                    );
                }
            }
        }
        // The root port's windows sit in the host apertures; the 64-bit
        // pref BAR went above 4 GiB through the pref windows.
        let rp = t.bridge_of(1).unwrap().bridge.unwrap();
        assert!(host.mem.unwrap().contains(&rp.windows[1].range.unwrap()));
        assert!(host.pref.unwrap().contains(&rp.windows[2].range.unwrap()));
        let e3 = t.find_bdf(Bdf::new(3, 0, 0)).unwrap();
        let pref_bar = e3.bars[1].resource().unwrap();
        assert!(pref_bar.addr.unwrap() >= 0x8_0000_0000);
        assert!(b3_contains(
            &t,
            3,
            WindowKind::Pref,
            pref_bar.range().unwrap()
        ));
        assert!(b3_contains(
            &t,
            3,
            WindowKind::Mem,
            e3.bars[0].resource().unwrap().range().unwrap()
        ));
        assert!(b3_contains(
            &t,
            3,
            WindowKind::Mem,
            e3.rom.unwrap().res.range().unwrap()
        ));
        assert!(b3_contains(
            &t,
            3,
            WindowKind::Io,
            e3.bars[3].resource().unwrap().range().unwrap()
        ));
        // Largest first on bus 0: the root port window (2 MiB) precedes the 16K BAR.
        let root_mem = t.find_bdf(Bdf::new(0, 2, 0)).unwrap().bars[0]
            .resource()
            .unwrap()
            .addr
            .unwrap();
        assert!(root_mem >= rp.windows[1].range.unwrap().end);
        // Bus-4 endpoint lands in bus 4's window.
        let e4 = t.find_bdf(Bdf::new(4, 0, 0)).unwrap().bars[0]
            .resource()
            .unwrap()
            .range()
            .unwrap();
        assert!(b3_contains(&t, 4, WindowKind::Mem, e4));
    }

    fn b3_contains<const N: usize>(t: &Topology<N>, bus: u8, w: WindowKind, r: Range) -> bool {
        t.bridge_of(bus).unwrap().bridge.unwrap().windows[w.index()]
            .range
            .unwrap()
            .contains(&r)
    }

    #[test]
    fn failures_are_counted_and_not_retried() {
        let mut t = Topology::<4>::new();
        t.push(ep(
            0,
            1,
            &[
                (0, BarKind::Mem32 { prefetch: false }, 0x10_0000),
                (1, BarKind::Io, 32),
            ],
        ))
        .unwrap();
        t.push(ep(
            0,
            2,
            &[(0, BarKind::Mem32 { prefetch: false }, 0x10_0000)],
        ))
        .unwrap();
        let host = HostWindows {
            io: None,
            mem: Some(Range::new(0x1000_0000, 0x100f_ffff)),
            pref: None,
            pref_is_64: false,
        };
        size_bridges(&mut t, &AssignPolicy::LINUX);
        let out = assign(&mut t, &host);
        assert_eq!(out.assigned, 1);
        // The second 1 MiB BAR did not fit; the I/O BAR has no window at all
        // (not counted: it never selects a window).
        assert_eq!(out.failed, 1);
        let f2 = t.find_bdf(Bdf::new(0, 2, 0)).unwrap().bars[0]
            .resource()
            .unwrap();
        assert_eq!(f2.addr, None);
        assert!(f2.fixed);
        assert_eq!(assigned_ranges(&t).count(), 1);
        let mut a = Allocator::new(Range::new(0x1000, 0x1fff));
        assert_eq!(a.alloc(0, 1), None);
        assert_eq!(a.alloc(0x800, 0x800), Some(Range::new(0x1000, 0x17ff)));
        assert_eq!(a.alloc(0x800, 0x1000), None);
        assert_eq!(a.alloc(0x800, 0x800), Some(Range::new(0x1800, 0x1fff)));
        let mut a = Allocator::new(Range::new(u64::MAX - 0xfff, u64::MAX));
        assert_eq!(
            a.alloc(0x1000, 0x1000),
            Some(Range::new(u64::MAX - 0xfff, u64::MAX))
        );
        assert_eq!(a.alloc(1, 1), None);
    }

    #[test]
    fn hotplug_reserve_sizes_an_empty_bridge() {
        let mut t = Topology::<4>::new();
        let mut b = br(0, 1, 1, 1, true, Some(true));
        b.bridge.as_mut().unwrap().hotplug = true;
        t.push(b).unwrap();
        t.max_bus = 1;
        size_bridges(&mut t, &AssignPolicy::LINUX);
        let w = t.bridge_of(1).unwrap().bridge.unwrap().windows;
        assert_eq!(w[0].size, 4096);
        assert_eq!(w[1].size, 2 << 20);
        assert_eq!(w[2].size, 2 << 20);
        size_bridges(&mut t, &AssignPolicy::NONE);
        let w = t.bridge_of(1).unwrap().bridge.unwrap().windows;
        assert_eq!((w[0].size, w[1].size, w[2].size), (0, 0, 0));
    }

    proptest! {
        /// Random BAR sets on one bus under a host aperture: whatever is
        /// assigned is aligned, inside the aperture and pairwise disjoint.
        #[test]
        fn root_bus_assignments_are_disjoint_and_aligned(
            shifts in prop::collection::vec((12u32..24, any::<bool>()), 1..12),
            win_mb in 1u64..64,
        ) {
            let mut t = Topology::<16>::new();
            for (i, (s, pf)) in shifts.iter().enumerate() {
                let k = if *pf { BarKind::Mem64 { prefetch: true } } else { BarKind::Mem32 { prefetch: false } };
                t.push(ep(0, 1 + i as u8, &[(0, k, 1u64 << s)])).unwrap();
            }
            let host = HostWindows {
                io: None,
                mem: Some(Range::new(0x1000_0000, 0x1000_0000 + (win_mb << 20) - 1)),
                pref: None,
                pref_is_64: false,
            };
            size_bridges(&mut t, &AssignPolicy::NONE);
            let out = assign(&mut t, &host);
            let all: std::vec::Vec<_> = assigned_ranges(&t).collect();
            prop_assert_eq!(all.len(), out.assigned);
            prop_assert_eq!(out.assigned + out.failed, shifts.len());
            for (i, (_, _, ra)) in all.iter().enumerate() {
                prop_assert!(host.mem.unwrap().contains(ra));
                prop_assert_eq!(ra.start % ra.size(), 0);
                for (_, _, rb) in all.iter().skip(i + 1) {
                    prop_assert!(!ra.overlaps(rb));
                }
            }
            // Total fits implies all assigned (sorted largest-first wastes nothing).
            let total: u64 = shifts.iter().map(|(s, _)| 1u64 << s).sum();
            if total <= win_mb << 20 {
                prop_assert_eq!(out.failed, 0);
            }
        }

        #[test]
        fn head_align_is_power_of_two_within_bounds(a in prop::collection::vec(0u64..(1 << 40), ALIGN_ORDERS), max_order in 0u32..28) {
            let arr: [u64; ALIGN_ORDERS] = a.try_into().unwrap();
            let h = calculate_head_align(&arr, max_order);
            prop_assert!(h.is_power_of_two());
            prop_assert!(h >= 1 << 20);
            prop_assert!(h <= 1u64 << (max_order + 20));
        }
    }
}
