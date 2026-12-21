//! Ownership and publication of the DSS header and companion allocations.
pub mod lockup;
pub mod suspend;
use crate::{
    Event, Fault, Format, Invalid, Item, Previous, Region, Result, Unsupported,
    events::Cursors,
    quick,
    wire::{self as w, Span},
};
use hw::{Barrier, Diag, DmaBuffer, Fence, Kind, dma::View, error::BusError, lifecycle::enter};
use smccc::{Monitor, Registers};

fn monitor_status(h: &(impl Barrier + ?Sized), m: &mut impl Monitor, r: Registers) -> Result<u64> {
    h.fence(Fence::DmaWrite);
    let result = m.invoke(r);
    h.fence(Fence::Full);
    let response = result.map_err(|e| match e.bus_kind() {
        Kind::Gone => crate::Error::Gone,
        k => Fault::Transport(k).into(),
    })?;
    Ok(response[0])
}

/// Sample the secure monitor's global debug flag. This query is independent
/// of the per-processor authentication status. Reject unknown return codes.
pub fn sjtag_enabled(h: &(impl Barrier + ?Sized), m: &mut impl Monitor) -> Result<bool> {
    match monitor_status(
        h,
        m,
        [u64::from(w::SJTAG_STATUS.raw()), 3, 0, 0, 0, 0, 0, 0],
    )? {
        0 => Ok(false),
        1 => Ok(true),
        other => Err(Fault::Status(other).into()),
    }
}

/// Controller lifecycle.
#[derive(Debug, Copy, Clone, PartialEq, Eq)]
pub enum State {
    /// Ready to inspect the preceding boot.
    Attached,
    /// Published and accepting records.
    Running,
    /// Reboot reason finalized, reservations still pinned.
    Sealed,
    /// Publication withdrawn after firmware isolation.
    Stopped,
}
hw::staged! {
    State {
        Attached => Attached,
        Running => Running,
        Sealed => Stopped,
        Stopped => Stopped,
    }
}
/// Effective platform dump policy.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Mode {
    /// Read-only inspection without arming a new snapshot.
    Off,
    /// Scratch latch requested.
    Full,
    /// Scratch latch and quick directory requested.
    Quick,
}

/// Kernel and firmware layout.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Config {
    /// Number of populated cores.
    pub cpus: u8,
    /// Event format when the Events region is present.
    pub events: Option<Format>,
    /// Authorized firmware policy.
    pub mode: Mode,
}

/// Reset or power-down notification.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Exit<'a> {
    /// Orderly reboot or power off.
    Normal,
    /// Warm restart.
    Warm,
    /// Emergency restart.
    Emergency,
    /// Panic, with a mask of online cores and an optional message.
    Panic {
        /// One bit per online CPU.
        online: u16,
        /// At most 1023 bytes, without embedded NUL.
        message: &'a str,
    },
}

const ROLES: usize = w::ITEMS.len() + 2;
struct Plan {
    index: [Option<u8>; ROLES],
    total: u64,
}
impl Plan {
    fn new<D: DmaBuffer>(regions: &[Region<D>], cfg: Config) -> Result<Self> {
        if cfg.cpus == 0 || usize::from(cfg.cpus) > w::CPUS {
            return Err(Invalid::Cpu.into());
        }
        if regions.len() > ROLES {
            return Err(Invalid::Region.into());
        }
        let mut list = [None; ROLES];
        let mut maps: [Option<Span>; ROLES] = [None; ROLES];
        let mut total = 0u64;
        for (i, r) in regions.iter().enumerate() {
            let j = r.item as usize;
            if list[j].replace(i as u8).is_some() {
                return Err(Invalid::Region.into());
            }
            let span = Span::new(r.memory.bus_addr(), r.virt, r.memory.len())?;
            if maps.iter().flatten().any(|old| old.overlaps(span)) {
                return Err(Invalid::Address.into());
            }
            maps[j] = Some(span);
            match r.item {
                Item::Header if span.bytes != w::HEADER => return Err(Invalid::Size.into()),
                Item::Events if span.bytes < cfg.events.ok_or(Invalid::Region)?.bytes() => {
                    return Err(Invalid::Size.into());
                }
                Item::Slc | Item::PreSlc
                    if span.phys.0 + (span.bytes as u64 - 1) > u64::from(u32::MAX) =>
                {
                    return Err(Invalid::Address.into());
                }
                Item::Itmon if span.bytes < w::ITMON_SIZE => return Err(Invalid::Size.into()),
                Item::Lockup if cfg.mode == Mode::Quick => return Err(Unsupported::Conflict.into()),
                Item::Lockup if span.phys.0 > (1u64 << 36) - lockup::BYTES as u64 => {
                    return Err(Invalid::Address.into());
                }
                Item::Quick if span.bytes < quick::SIZE => return Err(Invalid::Size.into()),
                _ => {}
            }
            if !matches!(r.item, Item::Quick | Item::Lockup) {
                total = total.checked_add(span.bytes as u64).ok_or(Invalid::Size)?;
            }
        }
        if list[Item::Header as usize].is_none()
            || list[Item::Events as usize].is_some() != cfg.events.is_some()
            || list[Item::Quick as usize].is_some() != (cfg.mode == Mode::Quick)
        {
            return Err(Invalid::Region.into());
        }
        Ok(Self { index: list, total })
    }
    fn get(&self, role: Item) -> Option<usize> {
        self.index[role as usize].map(usize::from)
    }
}
/// One controller borrows the entire set of DSS mappings. Construct a new
/// controller after each reset or after withdrawing the published header.
pub struct Controller<'a, D> {
    regions: &'a mut [Region<D>],
    cfg: Config,
    plan: Plan,
    header: usize,
    state: State,
    saved: u16,
    itmon: usize,
    cursors: Cursors,
    suspend_count: u64,
    notice: lockup::Notice,
}
fn publish(h: &(impl Barrier + ?Sized), d: &mut impl DmaBuffer, off: usize, value: u32) {
    d.write_u32_le(off, value);
    d.sync_for_device(off, 4);
    h.fence(Fence::DmaWrite);
}
impl<'a, D: DmaBuffer> Controller<'a, D> {
    /// Validate every region before reading or overwriting any retained data.
    pub fn new(regions: &'a mut [Region<D>], cfg: Config) -> Result<Self> {
        let plan = Plan::new(regions, cfg)?;
        let header = plan.get(Item::Header).ok_or(Invalid::Region)?;
        Ok(Self {
            regions,
            cfg,
            plan,
            header,
            state: State::Attached,
            saved: 0,
            itmon: 4,
            cursors: Cursors::new(),
            suspend_count: 0,
            notice: lockup::Notice::new(),
        })
    }
    /// Last completed transition.
    pub const fn state(&self) -> State {
        self.state
    }
    fn require(&self, state: State) -> Result<()> {
        if self.state == state {
            Ok(())
        } else {
            Err(Invalid::State.into())
        }
    }
    fn cpu(&self, cpu: u8) -> Result<usize> {
        if cpu < self.cfg.cpus {
            Ok(usize::from(cpu))
        } else {
            Err(Invalid::Cpu.into())
        }
    }
    /// Borrow the four-byte timer at the start of the SJTAG exchange area.
    /// Pass this word to DBGC for an AP timer query. Serialize all access to
    /// this exchange area until the IPC completes or DBGC is reset.
    pub fn sjtag_timer(&mut self) -> Result<View<'_, D>> {
        self.require(State::Running)?;
        let d = &mut self.regions[self.header].memory;
        View::aligned(d, w::SJTAG_EXCHANGE, 4, 4).ok_or(Invalid::Address.into())
    }
    /// Previous status, if the version and enable flag identify an initialized
    /// header. Uninitialized RAM may contain any bit pattern.
    pub fn previous(&self, h: &(impl Barrier + ?Sized)) -> Result<Option<Previous>> {
        self.require(State::Attached)?;
        let d = &self.regions[self.header].memory;
        d.sync_for_cpu(0, w::SYSTEM);
        if d.read_u32_le(w::VERSION) != w::REVISION || d.read_u32_le(w::ENABLED) == 0 {
            return Ok(None);
        }
        if d.read_u32_le(w::ENABLED) != 1 {
            return Err(Fault::Header.into());
        }
        h.fence(Fence::DmaRead);
        d.sync_for_cpu(w::SCRATCH, w::SYSTEM - w::SCRATCH);
        let prior = w::previous(d);
        Ok(Some(prior))
    }
    fn span(&self, item: Item) -> Option<Span> {
        let r = &self.regions[self.plan.get(item)?];
        Some(Span {
            phys: r.memory.bus_addr(),
            virt: r.virt,
            bytes: r.memory.len(),
        })
    }
    fn init_regions(&mut self) {
        for r in &mut *self.regions {
            let d = &mut r.memory;
            match r.item {
                Item::Itmon => {
                    d.write_u32_le(0, w::ITMON_READY);
                    d.sync_for_device(0, 4);
                }
                Item::Quick => {}
                item if item.persistent() => {}
                _ => {
                    d.zero(0, d.len());
                    d.sync_for_device(0, d.len());
                }
            }
        }
        if let Some(i) = self.plan.get(Item::Quick) {
            let maps = w::ITEMS.map(|k| self.span(k));
            quick::build(&mut self.regions[i].memory, &maps, self.cfg.events);
        }
    }
    /// Replace transient data and publish the new header last. The firmware
    /// and any previous host must be quiescent. Call before DBGC startup.
    /// An off policy or retained no-dump directive leaves all bytes unchanged.
    pub fn start(&mut self, h: &(impl Barrier + Diag + ?Sized)) -> Result<()> {
        self.require(State::Attached)?;
        if self.cfg.mode == Mode::Off {
            return Err(Unsupported::Disabled.into());
        }
        let header = &self.regions[self.header].memory;
        header.sync_for_cpu(w::DPM_NONE, 4);
        if w::policy(header.read_u32_le(w::DPM_NONE)).is_some_and(|v| v != 0) {
            return Err(Unsupported::Disabled.into());
        }
        h.fence(Fence::DmaRead);
        publish(h, &mut self.regions[self.header].memory, w::ENABLED, 0);
        self.init_regions();
        let slc = self.span(Item::Slc).map_or(0, |s| s.phys.0 as u32);
        let pre = self.span(Item::PreSlc).map_or(0, |s| s.phys.0 as u32);
        let qd = self.span(Item::Quick).map_or(0, |s| s.phys.0);
        let r = &mut self.regions[self.header];
        let d = &mut r.memory;
        d.zero(w::KEEP, w::HEADER - w::KEEP);
        d.write_u64_le(w::SIZE, self.plan.total);
        d.write_u64_le(w::VADDR, r.virt);
        d.write_u64_le(w::PADDR, d.bus_addr().0);
        d.write_u32_le(w::VERSION, w::REVISION);
        // Do not retain a kernel-private dss_param pointer across boots.
        d.write_u64_le(w::PARAM, 0);
        d.write_u32_le(w::SCRATCH, w::SCRATCH_SIGN);
        d.write_u32_le(w::SLC_MAGIC, if slc == 0 { 0 } else { w::SLC_SIGN });
        d.write_u32_le(w::SLC_STATUS, 0);
        d.write_u32_le(w::SLC_BASE, slc);
        d.write_u32_le(w::PRE_SLC_BASE, pre);
        d.write_u32_le(w::ABL_STATUS, 0);
        d.write_u32_le(w::REASON, w::UNKNOWN);
        d.write_u64_le(w::QD_ENTRY, qd);
        d.sync_for_device(0, w::HEADER);
        h.fence(Fence::DmaWrite);
        publish(h, d, w::ENABLED, 1);
        enter(h, &mut self.state, State::Running);
        Ok(())
    }

    /// Append one event and return its byte offset within the event allocation.
    /// The caller serializes producers and provides the local-clock timestamp.
    #[inline]
    pub fn record(
        &mut self,
        h: &(impl Barrier + ?Sized),
        cpu: u8,
        time: u64,
        event: Event<'_>,
    ) -> Result<usize> {
        self.require(State::Running)?;
        self.cpu(cpu)?;
        let f = self.cfg.events.ok_or(Unsupported::Disabled)?;
        let i = self.plan.get(Item::Events).ok_or(Invalid::Region)?;
        let at = self
            .cursors
            .append(h, &mut self.regions[i].memory, f, cpu, time, event)?;
        if matches!(event, Event::Suspend { .. }) {
            self.suspend_count = self.suspend_count.wrapping_add(1);
        }
        Ok(at)
    }
    /// Record the first system and core register images for one CPU.
    /// The host supplies ABI-ordered images. Return false on a second request.
    #[inline]
    pub fn context(
        &mut self,
        h: &(impl Barrier + ?Sized),
        cpu: u8,
        system: &[u8],
        core: &[u8],
    ) -> Result<bool> {
        self.require(State::Running)?;
        let i = self.cpu(cpu)?;
        if self.saved & (1 << cpu) != 0 {
            return Ok(false);
        }
        if system.len() > w::BLOCK || core.len() > w::BLOCK || system.is_empty() && core.is_empty()
        {
            return Err(Invalid::Record.into());
        }
        let d = &mut self.regions[self.header].memory;
        for (base, bytes) in [(w::SYSTEM, system), (w::CORE, core)] {
            if !bytes.is_empty() {
                let off = base + i * w::BLOCK;
                d.write_bytes(off, bytes);
                d.sync_for_device(off, bytes.len());
            }
        }
        h.fence(Fence::DmaWrite);
        publish(h, d, w::PANIC + 4 * i, w::SAVED);
        self.saved |= 1 << cpu;
        Ok(true)
    }
    /// Mark an ITMON interrupt and optionally append a NUL-terminated line.
    /// A full area retains every earlier record.
    #[inline]
    pub fn interconnect(&mut self, h: &(impl Barrier + ?Sized), line: &str) -> Result<()> {
        self.require(State::Running)?;
        let i = self.plan.get(Item::Itmon).ok_or(Unsupported::Disabled)?;
        if line.as_bytes().contains(&0) {
            return Err(Invalid::Record.into());
        }
        if line.len() >= w::ITMON_SIZE - self.itmon - 1 {
            return Err(Fault::Full.into());
        }
        let d = &mut self.regions[i].memory;
        if !line.is_empty() {
            d.write_bytes(self.itmon, line.as_bytes());
            d.write_u8(self.itmon + line.len(), 0);
            d.sync_for_device(self.itmon, line.len() + 1);
            h.fence(Fence::DmaWrite);
            self.itmon += line.len() + 1;
        }
        publish(h, d, 0, w::ITMON_IRQ);
        Ok(())
    }
    /// Supply the host's watchdog caller cookie, if applicable.
    pub fn watchdog(&mut self, h: &(impl Barrier + ?Sized), caller: u64) -> Result<()> {
        self.require(State::Running)?;
        let d = &mut self.regions[self.header].memory;
        d.write_u64_le(w::WDT_CALLER, caller);
        d.sync_for_device(w::WDT_CALLER, 8);
        h.fence(Fence::DmaWrite);
        Ok(())
    }
    /// Publish the final reason after quiescing producers. Normal restarts
    /// clear scratch and per-core panic marks. Panic preserves the first images.
    pub fn finish(&mut self, h: &(impl Barrier + Diag + ?Sized), exit: Exit<'_>) -> Result<()> {
        self.require(State::Running)?;
        let d = &mut self.regions[self.header].memory;
        let n = usize::from(self.cfg.cpus);
        let reason = match exit {
            Exit::Panic { online, message } => {
                if online >> n != 0
                    || message.len() >= w::MESSAGE
                    || message.as_bytes().contains(&0)
                {
                    return Err(Invalid::Record.into());
                }
                d.write_bytes(w::STRING, message.as_bytes());
                d.write_u8(w::STRING + message.len(), 0);
                d.sync_for_device(w::STRING, message.len() + 1);
                for i in 0..n {
                    d.write_u32_le(
                        w::POWER + 4 * i,
                        if online & (1 << i) == 0 {
                            w::DEAD
                        } else {
                            w::ALIVE
                        },
                    );
                }
                d.sync_for_device(w::POWER, 4 * n);
                w::SAVED
            }
            other => {
                d.write_u32_le(w::SCRATCH, 0);
                d.zero(w::PANIC, 4 * n);
                d.sync_for_device(w::SCRATCH, 4);
                d.sync_for_device(w::PANIC, 4 * n);
                if other == Exit::Warm {
                    w::WARM
                } else if other == Exit::Emergency {
                    w::EMERGENCY
                } else {
                    w::NORMAL
                }
            }
        };
        h.fence(Fence::DmaWrite);
        publish(h, d, w::REASON, reason);
        enter(h, &mut self.state, State::Sealed);
        Ok(())
    }
    /// Withdraw after all clients and firmware are isolated. Do not call
    /// this when rebooting with a completed snapshot for the bootloader.
    pub fn stop(&mut self, h: &(impl Barrier + Diag + ?Sized)) -> Result<()> {
        if !matches!(self.state, State::Running | State::Sealed) || self.monitor_held() {
            return Err(Invalid::State.into());
        }
        let d = &mut self.regions[self.header].memory;
        publish(h, d, w::ENABLED, 0);
        d.write_u64_le(w::QD_ENTRY, 0);
        d.sync_for_device(w::QD_ENTRY, 8);
        publish(h, d, w::SCRATCH, 0);
        enter(h, &mut self.state, State::Stopped);
        Ok(())
    }
    fn monitor_held(&self) -> bool {
        !matches!(
            self.registration(),
            lockup::Registration::Free | lockup::Registration::Retired
        )
    }
    /// Return the borrowed allocations for the next boot, or the controller
    /// if it is running or EL3 may still access the watchdog registration.
    /// Keep sealed reservations pinned through firmware consumption.
    #[allow(
        clippy::result_large_err,
        reason = "A failed handoff retains the full controller without allocation"
    )]
    pub fn into_buffers(self) -> core::result::Result<&'a mut [Region<D>], Self> {
        if self.state == State::Running || self.monitor_held() {
            Err(self)
        } else {
            Ok(self.regions)
        }
    }
}
