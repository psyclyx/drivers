//! What the drivers' bounded waits did over a whole QEMU run, from `hw`'s
//! structured events: [`Logged`](crate::hal::Logged) turns events on and
//! feeds each into one [`probe::metrics::Counters`]; the runner prints
//! [`summary`] once, after the last scenario. One line per device: how many
//! waits it ran, how many timed out, found it gone or failed, and its
//! slowest wait against that wait's bound. Observation only: nothing here
//! changes a scenario's outcome.
//!
//! Then the register traffic: per device, its register (and on x86 port)
//! reads and writes over the run and its busiest registers, from the
//! [`probe::Tally`] every scenario's counted blocks record into
//! ([`crate::mmio`]).

use core::cell::RefCell;
use core::time::Duration;
use halos::pure::drivers::{hw, probe};

use core::fmt::Write;
use halos::pure::drivers::hw::event::Event;

use halos::pure::drivers::probe::metrics::Counters;
use halos::pure::drivers::probe::{Record, RegCount};

use crate::println;
use crate::runner::ArrayString;

/// Distinct `(device, wait label)` pairs kept; more are counted in
/// `waits_untracked` and reported.
const LABELS: usize = 160;

/// The run's counters, created on the first event.
pub struct Metrics(RefCell<Option<Counters<LABELS>>>);

// SAFETY: the harness runs on one CPU, and scenarios (the concurrent one
// included) run on that one context; interrupt handlers do not reach
// `Diag::event`. `record` uses `try_borrow_mut`, so a re-entrant call would
// drop its record rather than alias the counters.
unsafe impl Sync for Metrics {}

/// The one instance [`Logged`](crate::hal::Logged) records into.
pub static METRICS: Metrics = Metrics(RefCell::new(None));

impl Metrics {
    /// Count `event` (waits, lifecycle transitions, ignored failures).
    pub fn record(&self, event: &Event<'_>) {
        let Some(r) = Record::from_event(event) else {
            return;
        };
        if let Ok(mut c) = self.0.try_borrow_mut() {
            c.get_or_insert_with(Counters::default).add(&r);
        }
    }
}

/// Per device, folded from the per-label table at print time.
#[derive(Clone, Copy)]
struct Device {
    name: &'static str,
    waits: u64,
    timeouts: u64,
    gone: u64,
    failed: u64,
    slowest: &'static str,
    max: Duration,
    limit: Duration,
}

/// Print the waits, then the register traffic.
pub fn summary() {
    waits();
    registers();
}

/// Print one line per device that waited, in order of first wait, then
/// the run's lifecycle transitions and ignored failures.
fn waits() {
    let Ok(c) = METRICS.0.try_borrow() else {
        return;
    };
    let Some(c) = c.as_ref() else {
        println!("metrics: no driver waits recorded");
        return;
    };
    let mut devs: [Option<Device>; 48] = [None; 48];
    let mut extra = 0u32;
    for w in c.waits() {
        let slot = devs
            .iter_mut()
            .find(|d| d.is_none_or(|d| d.name == w.device));
        let Some(slot) = slot else {
            extra += 1;
            continue;
        };
        let d = slot.get_or_insert(Device {
            name: w.device,
            waits: 0,
            timeouts: 0,
            gone: 0,
            failed: 0,
            slowest: w.what,
            max: Duration::ZERO,
            limit: w.limit,
        });
        d.waits += w.count;
        d.timeouts += w.timeouts;
        d.gone += w.gone;
        d.failed += w.failed;
        if w.max >= d.max {
            (d.slowest, d.max, d.limit) = (w.what, w.max, w.limit);
        }
    }
    println!("metrics (driver waits over the whole run):");
    for d in devs.iter().flatten() {
        let pct = (d.max.as_nanos() * 100)
            .checked_div(d.limit.as_nanos())
            .unwrap_or(0);
        println!(
            "  {:<12} {:>6} waits, {} timed out, {} gone, {} failed; slowest {} {:?} ({}% of {:?})",
            d.name, d.waits, d.timeouts, d.gone, d.failed, d.slowest, d.max, pct, d.limit
        );
    }
    println!(
        "  lifecycle transitions {}, ignored failures {}",
        c.transitions, c.ignored
    );
    if c.waits_untracked > 0 || extra > 0 {
        println!(
            "  not shown: {} waits past the label table, {extra} labels past the device table",
            c.waits_untracked
        );
    }
}

/// Busiest registers shown per device.
const TOP: usize = 4;

/// Per device, folded from the register table at print time.
#[derive(Clone, Copy)]
struct Traffic {
    tag: &'static str,
    reads: u64,
    writes: u64,
    regs: u32,
    top: [Option<RegCount>; TOP],
}

impl Traffic {
    fn total(&self) -> u64 {
        self.reads + self.writes
    }

    /// Fold one register in, keeping the `TOP` busiest in order.
    fn add(&mut self, c: RegCount) {
        self.reads += c.reads;
        self.writes += c.writes;
        self.regs += 1;
        let mut c = Some(c);
        for t in &mut self.top {
            if c.map_or(0, |c| c.total()) > t.map_or(0, |t| t.total()) {
                core::mem::swap(t, &mut c);
            }
        }
    }
}

/// Print one line per device whose registers were counted, busiest
/// first: reads, writes, distinct registers, and its busiest registers
/// (offset in the block, or `port` and the absolute port number).
fn registers() {
    let tally = crate::mmio::REGS.tally();
    let mut devs: [Option<Traffic>; 48] = [None; 48];
    let mut extra = 0u64;
    for c in tally.iter() {
        let Some(slot) = devs.iter_mut().find(|d| d.is_none_or(|d| d.tag == c.tag)) else {
            extra += c.total();
            continue;
        };
        slot.get_or_insert(Traffic {
            tag: c.tag,
            reads: 0,
            writes: 0,
            regs: 0,
            top: [None; TOP],
        })
        .add(c);
    }
    if devs[0].is_none() {
        println!("registers: none counted");
        return;
    }
    devs.sort_unstable_by_key(|d| core::cmp::Reverse(d.map_or(0, |d| d.total())));
    println!("registers (accesses over the whole run; busiest registers as reads/writes):");
    for d in devs.iter().flatten() {
        let names = map_for(d.tag).map(probe::decode::with);
        let mut line = ArrayString::<256>::new();
        for (i, c) in d.top.iter().flatten().enumerate() {
            let sep = if i == 0 { " " } else { ", " };
            let name = names.filter(|_| !c.port).and_then(|n| n.name(c.offset));
            let _ = match name {
                Some(name) => write!(line, "{sep}{name} {}/{}", c.reads, c.writes),
                None if c.port => {
                    write!(line, "{sep}port {:#x} {}/{}", c.offset, c.reads, c.writes)
                }
                None => write!(line, "{sep}{:#x} {}/{}", c.offset, c.reads, c.writes),
            };
        }
        println!(
            "  {:<14} {:>7} reads {:>7} writes in {:>3} regs;{line}",
            d.tag, d.reads, d.writes, d.regs
        );
    }
    if tally.untracked() > 0 || extra > 0 {
        println!(
            "  not shown: {} accesses past the {}-register table, {extra} past the device table",
            tally.untracked(),
            crate::mmio::REG_SLOTS
        );
    }
}

/// The driver's register map for a counted tag, to name its busiest
/// registers (MMIO only: port tags count absolute port numbers).
fn map_for(tag: &str) -> Option<hw::regmap::RegMap> {
    match tag {
        #[cfg(feature = "nvme")]
        "nvme" => Some(halos::pure::drivers::nvme::regs::NVME),
        #[cfg(feature = "ahci")]
        "ahci" => Some(halos::pure::drivers::ahci::regs::AHCI),
        #[cfg(feature = "e1000e")]
        "e1000e" => Some(halos::pure::drivers::e1000e::regs::E1000E),
        #[cfg(feature = "igb")]
        "igb" => Some(halos::pure::drivers::igb::regs::IGB),
        #[cfg(feature = "hda")]
        "hda" => Some(halos::pure::drivers::hda::regs::HDA),
        #[cfg(feature = "ufs")]
        "ufs" => Some(halos::pure::drivers::ufs::regs::UFS),
        #[cfg(feature = "sdhci")]
        "sdhci" => Some(halos::pure::drivers::sdhci::regs::SDHCI),
        #[cfg(feature = "megaraid-sas")]
        "megaraid-sas" => Some(halos::pure::drivers::megaraid_sas::regs::MEGASAS),
        #[cfg(feature = "virtio")]
        "virtio-common" => Some(halos::pure::drivers::virtio::pci::modern::regs::VIRTIO_PCI_COMMON),
        #[cfg(feature = "virtio")]
        "virtio-isr" => Some(halos::pure::drivers::virtio::pci::modern::regs::VIRTIO_PCI_ISR_CFG),
        #[cfg(feature = "virtio")]
        "virtio-notify" => {
            Some(halos::pure::drivers::virtio::pci::modern::regs::VIRTIO_PCI_NOTIFY_CFG)
        }
        #[cfg(feature = "virtio")]
        "virtio-mmio" => Some(halos::pure::drivers::virtio::mmio::regs::VIRTIO_MMIO),
        #[cfg(feature = "bochs")]
        "bochs" => Some(halos::pure::drivers::bochs::regs::BOCHS_MMIO),
        #[cfg(target_arch = "aarch64")]
        "pl011" => Some(halos::pure::drivers::pl011::regs::PL011),
        #[cfg(feature = "pl031")]
        "pl031" => Some(halos::pure::drivers::pl031::regs::PL031),
        #[cfg(feature = "smmu-v3")]
        "smmu-v3" => Some(halos::pure::drivers::smmu_v3::regs::SMMU),
        #[cfg(feature = "intel-iommu")]
        "intel-iommu" => Some(halos::pure::drivers::intel_iommu::regs::DMAR),
        #[cfg(feature = "hpet")]
        "hpet" => Some(halos::pure::drivers::hpet::regs::HPET),
        #[cfg(feature = "apic")]
        "apic" => Some(halos::pure::drivers::apic::regs::LAPIC),
        #[cfg(feature = "apic")]
        "ioapic" => Some(halos::pure::drivers::apic::regs::IOAPIC),
        #[cfg(feature = "gic")]
        "gic-dist" => Some(halos::pure::drivers::gic::regs::gicd::GICD),
        #[cfg(feature = "gic")]
        "gic-redist" => Some(halos::pure::drivers::gic::regs::gicr::GICR),
        #[cfg(feature = "tpm")]
        "tpm" => Some(halos::pure::drivers::tpm::regs::TIS),
        _ => None,
    }
}
