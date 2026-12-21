//! Private walker selection, context configuration and TLB synchronization.
//! linux: __sysmmu_init_config, __sysmmu_enable_vid,
//! __sysmmu_enable_nocount, samsung_sysmmu_iotlb_sync.
use crate::{
    Block, Domain, Error, Flush, Invalid, Mode, Result, Stream, Unsupported,
    regs::{
        ALL_INV_VM, ATTRIBUTE_VM, CTRL_VM, FLPT_BASE_VM, INV_END_VM, INV_START_VM, NUM_CONTEXT,
        NUM_CONTEXT_PER_VM, PMMU_INDICATOR, PMMU_INFO, STREAM_CFG, STREAM_MATCH_CFG,
        STREAM_MATCH_MASK, STREAM_MATCH_SID, SWALKER_INFO, VERSION,
    },
    regs::{checked, read, vm},
    wire,
};
use hw::{Barrier, Diag, DmaBuffer, Fence, Hal, Mmio, lifecycle::enter};
/// Maximum virtual machines in the 64 KiB register window.
pub const VIDS: usize = 8;
/// One PMMU's implemented capabilities.
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq)]
pub struct Private {
    /// VA width.
    pub bits: u8,
    /// Private TLB count.
    pub tlbs: u16,
    /// Match table capacity.
    pub streams: u16,
}

/// Unit geometry.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Detected {
    /// Version in major, minor and revision nibbles.
    pub version: u16,
    /// Number of VM windows.
    pub vms: u8,
    /// Context count per VM, only the first is programmed.
    pub contexts: [u8; VIDS],
    /// Private MMU count.
    pub pmmus: u8,
    /// Shared TLB count.
    pub tlbs: u16,
    /// PMMU capabilities.
    pub private: [Private; 8],
    /// Minimum VA width.
    pub bits: u8,
}

/// Firmware resource selection.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Config<'a> {
    /// System or PCIe integration.
    pub mode: Mode,
    /// Bitmap of owned, non-secure VM slots.
    pub vids: u8,
    /// Optional QoS override.
    pub qos: Option<u8>,
    /// Matched PMMU configuration.
    pub streams: &'a [Stream],
    /// Leave translation enabled across a retained suspend.
    pub retain: bool,
}

impl Config<'_> {
    /// Only VM zero. Preserve the firmware QoS field and stream table.
    pub const SYSTEM: Self = Self {
        mode: Mode::System,
        vids: 1,
        qos: None,
        streams: &[],
        retain: false,
    };
}
/// Controller lifecycle.
#[derive(Debug, Copy, Clone, PartialEq, Eq)]
pub enum State {
    /// Register bus untouched.
    New,
    /// Taking control of selected slots.
    Starting,
    /// Context management available.
    Ready,
    /// No MMIO until resume.
    Suspended,
    /// All owned slots disabled.
    Stopped,
    /// Drain initiators and retry stop.
    Failed,
}
hw::staged! {
    State {
        New => Attached,
        Starting => Handoff,
        Ready => Running,
        Suspended => Stopped,
        Stopped => Stopped,
        Failed => Failed,
    }
}
/// Caller-serialized control interface. Borrow a separate zero table
/// for the blocking domain so it can be shared across translation units.
#[derive(Debug)]
pub struct Controller<'a, M, D> {
    pub(crate) m: M,
    pub(crate) cfg: Config<'a>,
    block: &'a Block<D>,
    pub(crate) state: State,
    detected: Option<Detected>,
    roots: [Option<u64>; VIDS],
}
impl<'a, M: Mmio, D: DmaBuffer> Controller<'a, M, D> {
    /// Attach with the 64 KiB register aperture and an immutable faulting root.
    pub const fn new(m: M, block: &'a Block<D>, cfg: Config<'a>) -> Self {
        Self {
            m,
            cfg,
            block,
            state: State::New,
            detected: None,
            roots: [None; VIDS],
        }
    }
    /// Current stage.
    #[must_use]
    pub const fn state(&self) -> State {
        self.state
    }
    /// Geometry if known.
    #[must_use]
    pub const fn detected(&self) -> Option<Detected> {
        self.detected
    }
    pub(crate) fn ready(&self) -> Result<Detected> {
        if self.state != State::Ready {
            return Err(Invalid::State.into());
        }
        self.detected.ok_or(Error::Invalid(Invalid::State))
    }
    fn mask(&self, mask: u8) -> Result<()> {
        if mask == 0 || mask & !self.cfg.vids != 0 {
            return Err(Invalid::Vid.into());
        }
        Ok(())
    }
    /// Return an attached root, or None when the slot is blocked.
    pub fn root(&self, vid: u8) -> Result<Option<u64>> {
        self.ready()?;
        self.mask(single(vid)?)?;
        Ok(self.roots[usize::from(vid)])
    }
    /// Query hardware including every PMMU's stream table capacity.
    /// The PMMU selector is shared with stream programming.
    pub fn identify(&mut self) -> Result<Detected> {
        let m = &self.m;
        let version = (read(m, VERSION)? >> 16) as u16;
        if version >> 12 != 9 {
            return Err(Unsupported::Version(version).into());
        }
        let vms = (read(m, NUM_CONTEXT)? & 31) as u8;
        let walker = read(m, SWALKER_INFO)?;
        let n = walker as u16;
        if !(1..=8).contains(&vms) || !(1..=8).contains(&n) {
            return Err(Unsupported::Layout.into());
        }
        let mut contexts = [0; VIDS];
        for (vid, slot) in contexts.iter_mut().enumerate().take(usize::from(vms)) {
            let count = (read(m, NUM_CONTEXT_PER_VM.at(vid, 4))? & 31) as u8;
            if count == 0 && self.cfg.mode == Mode::System {
                return Err(Unsupported::Layout.into());
            }
            *slot = count;
        }
        let mut private = [Private::default(); 8];
        let mut bits = 36;
        with_selector(m, |_| {
            for (i, slot) in private.iter_mut().enumerate().take(usize::from(n)) {
                checked(m, PMMU_INDICATOR, i as u32)?;
                let raw = read(m, PMMU_INFO)?;
                let p = Private {
                    bits: if raw & 1 == 0 { 32 } else { 36 },
                    tlbs: ((raw >> 1) & 0x7fff) as u16,
                    streams: (raw >> 16) as u16,
                };
                bits = bits.min(p.bits);
                *slot = p;
            }
            Ok(())
        })?;
        Ok(Detected {
            version,
            vms,
            contexts,
            pmmus: n as u8,
            tlbs: (walker >> 16) as u16,
            private,
            bits,
        })
    }
    fn validate(&self, info: Detected) -> Result<()> {
        if self.cfg.vids == 0 || u16::from(self.cfg.vids) >> info.vms != 0 {
            return Err(Invalid::Vid.into());
        }
        if self.cfg.qos.is_some_and(|v| v >= 16) {
            return Err(Invalid::Qos.into());
        }
        for (i, s) in self.cfg.streams.iter().enumerate() {
            if s.pmmu >= info.pmmus || s.index == u8::MAX {
                return Err(Invalid::Stream.into());
            }
            let p = info.private[usize::from(s.pmmu)];
            if u16::from(s.index) >= p.streams
                || u16::from(s.tlb.private) >= p.tlbs
                || u16::from(s.tlb.shared) >= info.tlbs
                || self.cfg.streams[..i]
                    .iter()
                    .any(|prev| (prev.pmmu, prev.index) == (s.pmmu, s.index))
            {
                return Err(Invalid::Stream.into());
            }
            s.words(self.cfg.mode)?;
        }
        Ok(())
    }

    fn streams(&self) -> Result<()> {
        if self.cfg.streams.is_empty() {
            return Ok(());
        }
        let m = &self.m;
        with_selector(m, |mut current| {
            for stream in self.cfg.streams {
                let selected = u32::from(stream.pmmu);
                if current != selected {
                    checked(m, PMMU_INDICATOR, selected)?;
                    current = selected;
                }
                let [cfg, compare, id, mask] = stream.words(self.cfg.mode)?;
                let index = usize::from(stream.index);
                let match_cfg = STREAM_MATCH_CFG.at(index, 16);
                if index != 0 {
                    checked(m, match_cfg, 0)?;
                }
                checked(m, STREAM_CFG.at(index, 16), cfg)?;
                if index != 0 {
                    checked(m, STREAM_MATCH_SID.at(index, 16), id)?;
                    checked(m, STREAM_MATCH_MASK.at(index, 16), mask)?;
                    checked(m, match_cfg, compare)?;
                }
            }
            Ok(())
        })
    }
    fn attributes(&self, vid: u8) -> Result<()> {
        let reg = vm(ATTRIBUTE_VM, vid);
        let mut val = read(&self.m, reg)?;
        if let Some(q) = self.cfg.qos {
            val = (val & !(15 << 7)) | 1 << 11 | u32::from(q) << 7;
        }
        match self.cfg.mode {
            Mode::System => val = (val & !(15 << 16)) | 2 << 16 | 1 << 2,
            Mode::Pcie => val |= 1 << 27 | 1 << 2,
        }
        checked(&self.m, reg, val)
    }
    fn all(&self, h: &(impl Barrier + ?Sized), vid: u8) -> Result<()> {
        h.fence(Fence::DmaWrite);
        self.m.write(vm(ALL_INV_VM, vid), 1);
        read(&self.m, vm(CTRL_VM, vid))?;
        h.fence(Fence::Full);
        Ok(())
    }
    fn program(&self, h: &(impl Barrier + ?Sized), vid: u8, root: Option<u64>) -> Result<()> {
        let reg = vm(CTRL_VM, vid);
        let old = read(&self.m, reg)?;
        let ppn = (root.unwrap_or_else(|| self.block.base()) >> 12) as u32;
        self.attributes(vid)?;
        h.fence(Fence::DmaWrite);
        checked(&self.m, vm(FLPT_BASE_VM, vid), ppn)?;
        if self.cfg.mode == Mode::Pcie {
            self.all(h, vid)?;
        }
        checked(
            &self.m,
            reg,
            old | if self.cfg.mode == Mode::Pcie { 9 } else { 1 },
        )?;
        self.all(h, vid)
    }
    fn restore(&self, h: &(impl Barrier + ?Sized)) -> Result<()> {
        for vid in selected(self.cfg.vids) {
            self.program(h, vid, self.roots[usize::from(vid)])?;
        }
        self.streams()
    }
    fn finish<H: Diag + ?Sized>(&mut self, h: &H, r: Result<()>, state: State) -> Result<()> {
        enter(
            h,
            &mut self.state,
            if r.is_ok() { state } else { State::Failed },
        );
        r
    }
    /// Install the blocking domain for every owned VM. Other VM slots
    /// retain their firmware state. The PMMU configuration is shared.
    pub fn start<H: Barrier + Diag + ?Sized>(&mut self, h: &H) -> Result<Detected> {
        if !matches!(self.state, State::New | State::Stopped) {
            return Err(Invalid::State.into());
        }
        let info = self.identify()?;
        self.validate(info)?;
        self.detected = Some(info);
        enter(h, &mut self.state, State::Starting);
        let result = self.restore(h);
        self.finish(h, result, State::Ready)?;
        Ok(info)
    }
    fn set<H: Barrier + Diag + ?Sized>(
        &mut self,
        h: &H,
        mask: u8,
        root: Option<u64>,
    ) -> Result<()> {
        self.ready()?;
        self.mask(mask)?;
        for vid in selected(mask) {
            if let Err(e) = self.program(h, vid, root) {
                enter(h, &mut self.state, State::Failed);
                return Err(e);
            }
            self.roots[usize::from(vid)] = root;
        }
        Ok(())
    }
    /// Point one or more VIDs at a shared root. Quiesce all affected
    /// masters until this finishes. On a write failure call stop first.
    pub fn attach<H: Barrier + Diag + ?Sized, T: DmaBuffer, const N: usize>(
        &mut self,
        h: &H,
        mask: u8,
        d: &Domain<T, N>,
    ) -> Result<()> {
        let info = self.ready()?;
        if d.geometry().bits > info.bits
            || d.base() == self.block.base()
            || (self.cfg.mode == Mode::Pcie && !d.geometry().invalidate_map)
        {
            return Err(Invalid::Domain.into());
        }
        self.set(h, mask, Some(d.base()))
    }
    /// Switch each indicated VM to the zero table and flush its cache.
    pub fn block<H: Barrier + Diag + ?Sized>(&mut self, h: &H, mask: u8) -> Result<()> {
        self.set(h, mask, None)
    }
    /// Drop cached entries in the indicated VMs.
    pub fn flush_all(&mut self, h: &(impl Barrier + ?Sized), mask: u8) -> Result<()> {
        self.ready()?;
        self.mask(mask)?;
        for v in selected(mask) {
            self.all(h, v)?;
        }
        Ok(())
    }
    /// Invalidate every attached copy of the domain in this unit.
    /// v9 triggers on the end write. Read back CTRL to drain posted writes.
    pub fn sync(&mut self, h: &(impl Barrier + ?Sized), flush: &Flush) -> Result<()> {
        self.ready()?;
        let (start, end) = flush.range();
        let [first, last] = wire::invalidate(start, end);
        let mut seen = false;
        h.fence(Fence::DmaWrite);
        for vid in selected(self.cfg.vids) {
            if self.roots[usize::from(vid)] == Some(flush.root()) {
                self.m.write(vm(INV_START_VM, vid), first);
                self.m.write(vm(INV_END_VM, vid), last);
                read(&self.m, vm(CTRL_VM, vid))?;
                seen = true;
            }
        }
        if !seen {
            return Err(Invalid::Detached.into());
        }
        h.fence(Fence::Full);
        Ok(())
    }

    fn disable(&self, h: &(impl Barrier + ?Sized)) -> Result<()> {
        h.fence(Fence::DmaWrite);
        for vid in selected(self.cfg.vids) {
            let ctrl = vm(CTRL_VM, vid);
            checked(&self.m, ctrl, read(&self.m, ctrl)? & !1)?;
            checked(&self.m, vm(FLPT_BASE_VM, vid), 0)?;
            self.all(h, vid)?;
        }
        Ok(())
    }
    /// With all clients drained, enter suspend and retain software roots.
    pub fn suspend<H: Barrier + Diag + ?Sized>(&mut self, h: &H) -> Result<()> {
        self.ready()?;
        let r = if self.cfg.retain {
            Ok(())
        } else {
            self.disable(h)
        };
        self.finish(h, r, State::Suspended)
    }
    /// Restore all VM, attribute and stream registers after power-up.
    pub fn resume<H: Barrier + Diag + ?Sized>(&mut self, h: &H) -> Result<()> {
        if self.state != State::Suspended {
            return Err(Invalid::State.into());
        }
        let info = self.identify()?;
        if Some(info) != self.detected {
            return Err(Unsupported::Layout.into());
        }
        let r = self.restore(h);
        self.finish(h, r, State::Ready)
    }
    /// Disable all owned VIDs and forget bindings. Ensure clients stay
    /// quiescent while disabled. Also valid after a failed update.
    pub fn stop<H: Barrier + Diag + ?Sized>(&mut self, h: &H) -> Result<()> {
        if !matches!(self.state, State::Ready | State::Failed) {
            return Err(Invalid::State.into());
        }
        let r = self.disable(h);
        self.finish(h, r, State::Stopped)?;
        self.roots = [None; VIDS];
        Ok(())
    }
}
// The PMMU window is shared across VMs. Restore its bank even if a
// stream write fails readback. A removed controller cannot be restored.
fn with_selector(m: &impl Mmio, f: impl FnOnce(u32) -> Result<()>) -> Result<()> {
    let save = read(m, PMMU_INDICATOR)? & 15;
    let result = f(save);
    if result != Err(Error::Gone) {
        checked(m, PMMU_INDICATOR, save)?;
    }
    result
}

fn selected(mask: u8) -> impl Iterator<Item = u8> {
    (0..8).filter(move |&i| mask & (1 << i) != 0)
}
pub(crate) fn single(vid: u8) -> Result<u8> {
    1_u8.checked_shl(u32::from(vid))
        .ok_or(Error::Invalid(Invalid::Vid))
}
// The shared contract awaits completion. On v9 the MMIO readback completes it.
#[allow(clippy::unused_async_trait_impl)]
impl<M: Mmio, D: DmaBuffer, T: DmaBuffer, const N: usize> iommu::Attach<Domain<T, N>, ()>
    for Controller<'_, M, D>
{
    type Error = Error;
    type Device = u8;
    async fn attach_device<H: Hal + ?Sized>(
        &mut self,
        h: &H,
        (): &mut (),
        vid: u8,
        dom: &Domain<T, N>,
    ) -> Result<()> {
        self.attach(h, single(vid)?, dom)
    }
    async fn detach_device<H: Hal + ?Sized>(&mut self, h: &H, (): &mut (), vid: u8) -> Result<()> {
        self.block(h, single(vid)?)
    }
}
// The shared contract awaits completion. On v9 the MMIO readback completes it.
#[allow(clippy::unused_async_trait_impl)]
impl<M: Mmio, D: DmaBuffer> iommu::Invalidate<Flush> for Controller<'_, M, D> {
    type Error = Error;
    async fn invalidate<H: Hal + ?Sized>(&mut self, h: &H, flush: &Flush) -> Result<()> {
        self.sync(h, flush)
    }
}
/// Group-wide IOTLB synchronization for one root attached to several
/// units. Keep the token if any unit fails. Repeating a flush is safe.
pub fn sync_group<M: Mmio, D: DmaBuffer>(
    units: &mut [Controller<'_, M, D>],
    h: &(impl Barrier + ?Sized),
    flush: &Flush,
) -> Result<()> {
    if units.is_empty() {
        return Err(Invalid::Detached.into());
    }
    for u in units {
        u.sync(h, flush)?;
    }
    Ok(())
}
