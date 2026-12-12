//! Bus enumeration (`probe.c`: `pci_scan_child_bus_extend()`,
//! `pci_scan_slot()`, `pci_scan_device()`, `pci_setup_device()`,
//! `pci_scan_bridge_extend()`, `pci_bus_wait_rrs()`), as an iterative
//! depth-first walk over a [`ConfigSpace`] that fills a [`Topology`].
//!
//! For every bus: visit the 32 slots, each function 0 and (for a
//! multifunction device) functions 1..=7, read the header, size the BARs,
//! locate the capabilities; then for every bridge found, give it bus
//! numbers (or keep firmware's, when sane) and descend. Bus numbers are
//! assigned depth-first (`next = max + 1`), the subordinate is written as
//! the highest reachable bus while scanning and fixed up to the real
//! maximum afterwards, as `pci_scan_bridge_extend()` does in its second
//! pass. Recursion is an explicit stack of [`DEPTH`] frames, so the walk
//! is an ordinary `async fn` without allocation.

use hw::{Diag, PciConfig, Sleep, log, wait};

use crate::bar::read_bases;
use crate::bridge;
use crate::bus::{Bdf, ConfigSpace};
use crate::caps::{PcieCap, cfg_space_size, find_ext_capability};
use crate::ctrl::{Config, Timeouts};
use crate::error::{Error, Invalid, Unsupported, Wait};
use crate::header::{Header, HeaderType, is_present, is_rrs};
use crate::quirks::{Quirks, class_override, function_quirks, header_fixups, topology_quirks};
use crate::regs::{
    PCI_CAP_ID_AF, PCI_CAP_ID_MSI, PCI_CAP_ID_MSIX, PCI_CAP_ID_PM, PCI_EXP_DEVCAP, PCI_EXP_LNKCAP,
    PCI_EXP_LNKCAP_DLLLARC, PCI_EXP_SLTCAP, PCI_EXP_SLTCAP_HPC, PCI_EXT_CAP_ID_ACS,
    PCI_EXT_CAP_ID_ARI, PCI_EXT_CAP_ID_DPC, PCI_EXT_CAP_ID_ERR, PCI_EXT_CAP_ID_L1SS,
    PCI_EXT_CAP_ID_PTM, PCI_EXT_CAP_ID_SRIOV, PCI_MAX_NR_DEVS, PCI_ROM_ADDRESS, PCI_ROM_ADDRESS1,
    PCI_VENDOR_ID,
};
use crate::topology::{BridgeInfo, CapPositions, Function, Topology, WindowKind};
use crate::wire::bridge::{BusNumbers, IoGranularity};
use crate::wire::misc::next_fn;
use crate::wire::pcie::{PortType, corrected_type};

/// Maximum bridge nesting the walk follows (PCIe hierarchies in practice
/// stay under 8; Linux bounds only by bus numbers).
pub const DEPTH: usize = 16;

/// How the scan numbers buses (the `pcibios_assign_all_busses()` and
/// `pci_hotplug_bus_size` knobs). Its one bound, the RRS wait, is
/// [`Timeouts::rrs`](crate::ctrl::Timeouts::rrs); per-function quirks
/// come from [`function_quirks`].
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct ScanPolicy {
    /// Renumber every bridge even when firmware's numbers are sane
    /// (`pcibios_assign_all_busses()`).
    pub assign_all_buses: bool,
    /// `pci_hotplug_bus_size`: buses reserved behind a hotplug bridge.
    pub hotplug_bus_size: u8,
}

impl ScanPolicy {
    /// Linux's defaults on a platform without firmware-assigned buses
    /// being trusted blindly: keep sane firmware numbers, one hotplug
    /// bus.
    pub const LINUX: Self = Self {
        assign_all_buses: false,
        hotplug_bus_size: 1,
    };
}

impl Default for ScanPolicy {
    fn default() -> Self {
        Self::LINUX
    }
}

/// `pci_bus_read_dev_vendor_id()` with `pci_bus_wait_rrs()`: read the
/// vendor/device dword of `bdf`, waiting out Configuration Request Retry
/// Status for up to `t.rrs` (doubling sleeps, see [`Timeouts`]).
/// `None` is an empty slot, or (as in Linux) a function that never
/// became ready: it is skipped, with a warning and an
/// [`Event::Waited`](hw::Event::Waited) for [`Wait::VendorId`].
pub async fn read_vendor_id<H: Sleep + Diag + ?Sized, C: ConfigSpace + ?Sized>(
    hal: &H,
    cfg: &C,
    bdf: Bdf,
    t: &Timeouts,
) -> Option<u32> {
    let l = cfg.read32(bdf, PCI_VENDOR_ID);
    if !is_present(l) {
        return None;
    }
    if !is_rrs(l) {
        return Some(l);
    }
    if t.rrs.bound.limit.is_zero() {
        return None;
    }
    let mut w = wait::Paced::start(hal, Wait::VendorId, t.rrs);
    loop {
        let l = cfg.read32(bdf, PCI_VENDOR_ID);
        if !is_rrs(l) {
            return w.ready(is_present(l).then_some(l));
        }
        let waited = w.waited();
        if waited >= t.rrs_note {
            log!(hal, Info, "{bdf}: not ready after {waited:?}; waiting");
        }
        if w.not_yet_unread().await.is_err() {
            log!(
                hal,
                Warn,
                "{bdf}: not ready after {:?}; giving up",
                t.rrs.bound.limit
            );
            return None;
        }
    }
}

/// `pci_setup_device()` + the read-only parts of `pci_init_capabilities()`:
/// read the header, size the BARs (and ROM), locate the capabilities,
/// and (for a bridge) probe the windows. `parent_type` is the upstream
/// port's PCIe type for `set_pcie_port_type()`'s correction.
pub fn setup_function<C: PciConfig + ?Sized>(
    cfg: &C,
    bdf: Bdf,
    vendor_dword: u32,
    parent_type: Option<PortType>,
) -> Function {
    // The class-keyed fixups Linux runs before its header fixups see the
    // class firmware left (`DECLARE_PCI_FIXUP_CLASS_EARLY`), the rest the
    // class after them: the union of both lookups.
    let early = function_quirks(cfg);
    let quirks = if header_fixups(cfg, bdf.func) {
        early.with(function_quirks(cfg))
    } else {
        early
    };
    let mut header = Header::read_present(cfg, vendor_dword);
    // linux: quirk_amd_dwc_class() (a DECLARE_PCI_FIXUP_HEADER on dev->class).
    header.class = class_override(header.id, header.class);
    if !header.class_matches_header() {
        header.class = u32::from(crate::regs::PCI_CLASS_NOT_DEFINED) << 8;
    }
    let pcie = PcieCap::find(cfg).map(|p| p.with_type(corrected_type(p.port_type(), parent_type)));
    let (mpss, link_active_reporting) = match pcie {
        Some(p) => {
            let devcap = p.read32(cfg, PCI_EXP_DEVCAP);
            let lnkcap = p.read32(cfg, PCI_EXP_LNKCAP);
            ((devcap & 7) as u8, lnkcap & PCI_EXP_LNKCAP_DLLLARC != 0)
        }
        None => (0, false),
    };
    let cfg_size = cfg_space_size(cfg, header.class16(), pcie.is_some());
    let always_on = quirks.contains(Quirks::MMIO_ALWAYS_ON);
    let (bars, rom, bridge) = match header.header_type {
        HeaderType::Normal => {
            let (b, r) = read_bases(cfg, 6, Some(PCI_ROM_ADDRESS), always_on);
            (b, r, None)
        }
        HeaderType::Bridge => {
            let (b, r) = read_bases(cfg, 2, Some(PCI_ROM_ADDRESS1), always_on);
            let gran = if quirks.contains(Quirks::IO_WINDOW_1K) {
                IoGranularity::K1
            } else {
                IoGranularity::K4
            };
            // DECchip 21050 pass 2 errata.
            let no_pref = header.id == hw::PciId::new(0x1011, 0x0001);
            let w = bridge::read_windows(cfg, gran, no_pref);
            let mut info = BridgeInfo::new(header.buses.unwrap_or_default());
            info.io_window = w.has_io.then_some(gran);
            info.pref_window = w.has_pref.then_some(w.pref_64);
            // What firmware left open is claimed as assigned (kept unless
            // the caller releases it).
            for (k, r) in [
                (WindowKind::Io, w.io.filter(|_| w.has_io)),
                (WindowKind::Mem, w.mem),
                (WindowKind::Pref, w.pref),
            ] {
                if let Some(r) = r {
                    info.windows[k.index()] = crate::topology::Window {
                        size: r.size(),
                        align: crate::assign::min_window_alignment(k, gran),
                        range: Some(r),
                    };
                }
            }
            info.transparent = header.is_transparent();
            info.hotplug =
                pcie.is_some_and(|p| p.read32(cfg, PCI_EXP_SLTCAP) & PCI_EXP_SLTCAP_HPC != 0);
            (b, r, Some(info))
        }
        HeaderType::Cardbus => {
            let (b, _) = read_bases(cfg, 1, None, always_on);
            (b, None, None)
        }
        HeaderType::Unknown(_) => ([crate::topology::Bar::Unused; 6], None, None),
    };
    let std_pos = |id: u8| cfg.find_capability(id).map(|c| c.offset);
    let ext_pos = |id: u16| {
        if cfg_size > 256 {
            find_ext_capability(cfg, id).map(|c| c.offset)
        } else {
            None
        }
    };
    let caps = CapPositions {
        msi: std_pos(PCI_CAP_ID_MSI),
        msix: std_pos(PCI_CAP_ID_MSIX),
        pm: std_pos(PCI_CAP_ID_PM),
        af: std_pos(PCI_CAP_ID_AF),
        aer: ext_pos(PCI_EXT_CAP_ID_ERR),
        dpc: ext_pos(PCI_EXT_CAP_ID_DPC),
        l1ss: ext_pos(PCI_EXT_CAP_ID_L1SS),
        ptm: ext_pos(PCI_EXT_CAP_ID_PTM),
        acs: ext_pos(PCI_EXT_CAP_ID_ACS),
        ari: ext_pos(PCI_EXT_CAP_ID_ARI),
        sriov: ext_pos(PCI_EXT_CAP_ID_SRIOV),
    };
    Function {
        bdf,
        header,
        bars,
        rom,
        bridge,
        pcie,
        cfg_size,
        caps,
        mpss,
        link_active_reporting,
        quirks,
    }
}

/// One level of the depth-first walk.
#[derive(Debug, Clone, Copy)]
struct Frame {
    /// The bus being scanned.
    bus: u8,
    /// One past the last `topo` index of this bus's functions.
    end: usize,
    /// Next function index to examine for a bridge.
    cursor: usize,
    /// The bridge whose child bus is being scanned, with its saved
    /// `PCI_BRIDGE_CONTROL`, awaiting its subordinate fix-up.
    pending: Option<(usize, u16, bool)>,
    /// Highest bus number used so far at this level (`max`).
    max: u8,
}

/// `pci_scan_child_bus_extend()` from `root_bus`, numbering buses up to
/// `max_bus` (the host bridge's `busn_res.end`, e.g. the last bus the
/// ECAM covers). Fills `topo` and returns the highest bus number used.
///
/// Bridges whose firmware-left numbers are sane are kept and their buses
/// scanned as they are (`pci_scan_bridge_extend()` pass 0); the rest are
/// assigned `max + 1`. Devices behind more than [`DEPTH`] bridges, or
/// beyond `max_bus`, are not visited (logged).
pub async fn scan<H: Sleep + Diag + ?Sized, C: ConfigSpace + ?Sized, const N: usize>(
    hal: &H,
    cfg: &C,
    root_bus: u8,
    max_bus: u8,
    config: &Config,
    topo: &mut Topology<N>,
) -> Result<u8, Error> {
    topo.root_bus = root_bus;
    let max = scan_tree(hal, cfg, root_bus, None, max_bus, config, topo).await?;
    topology_quirks(topo);
    topo.max_bus = max;
    Ok(max)
}

/// `pciehp_configure_device()` → `pci_scan_slot()` +
/// `pci_scan_bridge()` below the bridge at `topo` index `bridge`: forget
/// whatever was recorded behind it and scan its secondary bus again,
/// numbering buses within its `secondary..=subordinate` range. Returns
/// how many functions were found. Follow with
/// [`assign_below`](crate::assign::assign_below).
pub async fn rescan_bridge<H: Sleep + Diag + ?Sized, C: ConfigSpace + ?Sized, const N: usize>(
    hal: &H,
    cfg: &C,
    bridge: usize,
    config: &Config,
    topo: &mut Topology<N>,
) -> Result<usize, Error> {
    let (b, parent_type) = match topo.get(bridge) {
        Some(f) => match f.bridge {
            Some(b) => (b, f.pcie.map(|p| p.port_type())),
            None => return Err(Unsupported::NotBridge.into()),
        },
        None => return Err(Invalid::Range.into()),
    };
    let (sec, sub) = (b.buses.secondary, b.buses.subordinate);
    topo.remove_buses(sec, sub);
    let before = topo.len();
    scan_tree(hal, cfg, sec, parent_type, sub, config, topo).await?;
    topology_quirks(topo);
    Ok(topo.len() - before)
}

/// The depth-first walk from `start` (whose upstream port type is
/// `parent_type`), numbering new buses up to `max_bus`.
#[allow(clippy::too_many_arguments)]
async fn scan_tree<H: Sleep + Diag + ?Sized, C: ConfigSpace + ?Sized, const N: usize>(
    hal: &H,
    cfg: &C,
    start: u8,
    parent_type: Option<PortType>,
    max_bus: u8,
    config: &Config,
    topo: &mut Topology<N>,
) -> Result<u8, Error> {
    let root_bus = start;
    let mut stack: [Option<Frame>; DEPTH] = [None; DEPTH];
    let mut depth = 0usize;
    stack[0] = Some(scan_bus(hal, cfg, root_bus, parent_type, config, topo).await?);
    let mut result_max = root_bus;
    // `Frame` is `Copy`: work on a local and store it back, so the
    // stack is not borrowed across the awaits below.
    while let Some(mut frame) = stack[depth] {
        // Finish a child that just completed.
        if let Some((idx, bctl, keep)) = frame.pending.take() {
            let child_max = frame.max;
            let bdf = topo.get(idx).map(|f| f.bdf).unwrap_or_default();
            let fc = cfg.function(bdf);
            if !keep {
                bridge::set_subordinate(&fc, child_max);
            }
            if let Some(b) = topo.get_mut(idx).and_then(|f| f.bridge.as_mut()) {
                b.buses.subordinate = if keep {
                    b.buses.subordinate.max(child_max)
                } else {
                    child_max
                };
            }
            bridge::clear_errors(&fc);
            bridge::restore_control(&fc, bctl);
        }
        // Next bridge on this bus.
        let mut child_frame = None;
        while frame.cursor < frame.end {
            let idx = frame.cursor;
            frame.cursor += 1;
            let Some(f) = topo.get(idx) else { continue };
            let Some(info) = f.bridge else { continue };
            let bdf = f.bdf;
            let hotplug = info.hotplug;
            let parent_type = f.pcie.map(|p| p.port_type());
            let fc = cfg.function(bdf);
            let bctl = bridge::disable_master_abort(&fc);
            let buses = bridge::bus_numbers(&fc);
            let sane = buses.is_sane(frame.bus) && buses.subordinate <= max_bus;
            let keep = buses.is_configured() && sane && !config.scan.assign_all_buses;
            let child_bus;
            if keep {
                child_bus = buses.secondary;
                if let Some(b) = topo.get_mut(idx).and_then(|f| f.bridge.as_mut()) {
                    b.buses = buses;
                    b.firmware_configured = true;
                }
            } else {
                if buses.is_configured() && !sane {
                    log!(
                        hal,
                        Info,
                        "{bdf}: bridge configuration invalid ([bus {:02x}-{:02x}]), reconfiguring",
                        buses.secondary,
                        buses.subordinate
                    );
                }
                if frame.max >= max_bus {
                    log!(
                        hal,
                        Warn,
                        "{bdf}: no bus numbers left for the bridge (max {max_bus:#04x})"
                    );
                    bridge::restore_control(&fc, bctl);
                    continue;
                }
                fc.write16(crate::regs::PCI_STATUS, 0xffff);
                child_bus = frame.max + 1;
                let nb = BusNumbers {
                    primary: frame.bus,
                    secondary: child_bus,
                    subordinate: max_bus,
                    sec_latency: buses.sec_latency,
                };
                bridge::set_bus_numbers(&fc, nb);
                if let Some(b) = topo.get_mut(idx).and_then(|f| f.bridge.as_mut()) {
                    b.buses = nb;
                    b.firmware_configured = false;
                }
            }
            frame.pending = Some((idx, bctl, keep));
            if depth + 1 >= DEPTH {
                log!(
                    hal,
                    Warn,
                    "{bdf}: bus {child_bus:#04x} not scanned: hierarchy deeper than {DEPTH}"
                );
                // Finished on the next iteration with the bus reserved.
                frame.max = frame.max.max(child_bus);
                break;
            }
            let mut child = scan_bus(hal, cfg, child_bus, parent_type, config, topo).await?;
            // pci_scan_bridge_extend() pass 0: a kept bridge's range is
            // what firmware gave it.
            child.max = if keep {
                buses.subordinate.max(child_bus)
            } else {
                child_bus
            };
            // A hotplug bridge reserves at least `hotplug_bus_size` buses.
            if hotplug && config.scan.hotplug_bus_size > 1 {
                let want = child_bus
                    .saturating_add(config.scan.hotplug_bus_size - 1)
                    .min(max_bus);
                child.max = child.max.max(want);
            }
            child_frame = Some(child);
            break;
        }
        if let Some(child) = child_frame {
            stack[depth] = Some(frame);
            depth += 1;
            stack[depth] = Some(child);
            continue;
        }
        if frame.pending.is_some() {
            // Deep-hierarchy case: nothing scanned, fix up with current max.
            stack[depth] = Some(frame);
            continue;
        }
        // This bus is done: pop.
        let done_max = frame.max;
        stack[depth] = None;
        if depth == 0 {
            result_max = done_max;
            break;
        }
        depth -= 1;
        if let Some(parent) = stack[depth].as_mut() {
            parent.max = parent.max.max(done_max);
        }
    }
    Ok(result_max)
}

/// `pci_scan_slot()` for every slot of `bus`: record each function found.
async fn scan_bus<H: Sleep + Diag + ?Sized, C: ConfigSpace + ?Sized, const N: usize>(
    hal: &H,
    cfg: &C,
    bus: u8,
    parent_type: Option<PortType>,
    config: &Config,
    topo: &mut Topology<N>,
) -> Result<Frame, Error> {
    let first = topo.len();
    for dev in 0..PCI_MAX_NR_DEVS {
        let mut func = 0u8;
        let mut multifunction = false;
        loop {
            let bdf = Bdf::new(bus, dev, func);
            let id = read_vendor_id(hal, cfg, bdf, &config.timeouts).await;
            match id {
                Some(l) => {
                    let fc = cfg.function(bdf);
                    let f = setup_function(&fc, bdf, l, parent_type);
                    // A function removed while it was being read leaves a
                    // record made of all-ones reads (no BARs, no
                    // capabilities, a bogus subsystem id). Linux records it
                    // and learns later; one more read of the identity
                    // tells, so the topology never holds a function that
                    // was not there for the whole of `setup_function`.
                    if fc.read32(PCI_VENDOR_ID) != l {
                        log!(hal, Warn, "{bdf}: gone while being enumerated");
                        if func == 0 {
                            break;
                        }
                        match next_fn(func, multifunction) {
                            Some(n) => func = n,
                            None => break,
                        }
                        continue;
                    }
                    if func == 0 {
                        multifunction = f.header.multifunction;
                    }
                    if matches!(f.header.header_type, HeaderType::Unknown(_)) {
                        log!(hal, Warn, "{bdf}: unknown header type, ignoring device");
                    } else if topo.push(f).is_err() {
                        log!(
                            hal,
                            Warn,
                            "{bdf}: topology store full, function not recorded"
                        );
                    }
                }
                None if func == 0 => break, // function 0 is required
                None => {}
            }
            match next_fn(func, multifunction) {
                Some(n) => func = n,
                None => break,
            }
        }
    }
    Ok(Frame {
        bus,

        end: topo.len(),
        cursor: first,
        pending: None,
        max: bus,
    })
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn policy_defaults() {
        let p = ScanPolicy::default();
        assert_eq!(p, ScanPolicy::LINUX);
        assert!(!p.assign_all_buses);
        assert_eq!(p.hotplug_bus_size, 1);
    }
}
