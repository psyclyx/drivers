//! Unrolled translation units and configuration-space routing.
//! linux: `pcie-exynos-rc.c` exynos_pcie_rc_prog_viewport_cfg0,
//! exynos_pcie_rc_prog_viewport_mem_outbound and exynos_pcie_rc_set_bar,
//! `pcie-designware.c` dw_pcie_prog_outbound_atu and dw_pcie_prog_inbound_atu.
use crate::{
    Aperture, Config, Controller, Direction, Error, Fault, Invalid, Ltssm, Region, Result, State,
    Wait, Windows,
    regs::{atu as r, dbi as d, elbi},
    setup::read,
    wire::REGIONS,
};
use hw::{Diag, Mmio, PciConfig, Sleep, lifecycle::enter, wait};
use pci::{
    Bdf, ConfigSpace, bar,
    topology::Bar,
    wire::{Range, bridge},
};

/// One serialized config cycle at a time. The caller must also serialize
/// any shared references. Native sub-dword accesses avoid writing back
/// unrelated status bits, including write-one-to-clear fields.
pub struct Bus<'a, M> {
    windows: &'a Windows<M>,
    primary: u8,
    last: u8,
}

impl<'a, M: Mmio> Bus<'a, M> {
    pub(crate) const fn new(windows: &'a Windows<M>, cfg: &Config<'_>) -> Self {
        Self {
            windows,
            primary: cfg.primary,
            last: cfg.last,
        }
    }
    /// Default direct endpoint on this port.
    #[must_use]
    pub const fn endpoint(&self) -> Bdf {
        Bdf::new(self.primary + 1, 0, 0)
    }
    /// Bridge itself.
    #[must_use]
    pub const fn root(&self) -> Bdf {
        Bdf::new(self.primary, 0, 0)
    }
    fn select(&self, bdf: Bdf, offset: u16, mask: u16) -> Option<&M> {
        if offset >= 4096
            || offset & mask != 0
            || bdf.dev >= 32
            || bdf.func >= 8
            || bdf.bus < self.primary
            || bdf.bus > self.last
        {
            return None;
        }
        let w = self.windows;
        if bdf.bus == self.primary {
            return (bdf == self.root()).then_some(&w.dbi);
        }
        let direct = bdf.bus == self.primary + 1;
        if (direct && bdf.dev != 0) || !link(&w.elbi).ok()?.up() {
            return None;
        }
        // The primary viewport stays reserved across configuration cycles.
        // Program a CFG0 request to the direct endpoint and CFG1 behind it.
        let atu = w.dbi.window(crate::wire::ATU_BASE);
        let kind = r::Type(if direct { 4 } else { 5 });
        let target = u32::from(bdf.rid()) << 16;
        if read(&atu, r::CONTROL1).ok()? != kind || read(&atu, r::TARGET_LOW).ok()? != target {
            atu.write(r::CONTROL2, r::Control(0));
            atu.write(r::TARGET_LOW, target);
            atu.write(r::CONTROL1, kind);
            atu.write(r::CONTROL2, r::Control(1 << 31));
        }
        // Posted-write drain. Fail closed if the target failed to latch.
        if !read(&atu, r::CONTROL2).ok()?.is_set(r::Control::ENABLE)
            || read(&atu, r::TARGET_LOW).ok()? != target
            || read(&atu, r::CONTROL1).ok()? != kind
        {
            return None;
        }
        Some(&w.config)
    }
}

impl<M: Mmio> ConfigSpace for Bus<'_, M> {
    #[inline]
    fn read8(&self, bdf: Bdf, offset: u16) -> u8 {
        self.select(bdf, offset, 0)
            .map_or(u8::MAX, |m| m.read8(usize::from(offset)))
    }
    #[inline]
    fn read16(&self, bdf: Bdf, offset: u16) -> u16 {
        self.select(bdf, offset, 1)
            .map_or(u16::MAX, |m| m.read16(usize::from(offset)))
    }
    #[inline]
    fn read32(&self, bdf: Bdf, offset: u16) -> u32 {
        self.select(bdf, offset, 3)
            .map_or(u32::MAX, |m| m.read32(usize::from(offset)))
    }
    #[inline]
    fn write8(&self, bdf: Bdf, offset: u16, value: u8) {
        if let Some(m) = self.select(bdf, offset, 0) {
            m.write8(usize::from(offset), value);
        }
    }
    #[inline]
    fn write16(&self, bdf: Bdf, offset: u16, value: u16) {
        if let Some(m) = self.select(bdf, offset, 1) {
            m.write16(usize::from(offset), value);
        }
    }
    #[inline]
    fn write32(&self, bdf: Bdf, offset: u16, value: u32) {
        if let Some(m) = self.select(bdf, offset, 3) {
            m.write32(usize::from(offset), value);
        }
    }
}

pub(crate) fn link(m: &impl Mmio) -> Result<Ltssm> {
    Ok(Ltssm(read(m, elbi::STATE)?.get(elbi::Link::LTSSM) as u8))
}

pub(crate) struct Regions {
    outbound: [Option<Region>; REGIONS],
    inbound: [Option<Region>; REGIONS],
}
impl Regions {
    pub(crate) fn new(cfg: &Config<'_>) -> Result<Self> {
        let mut set = Self {
            outbound: [None; REGIONS],
            inbound: [None; REGIONS],
        };
        if cfg.outbound.len() >= usize::from(cfg.outbound_count)
            || cfg.inbound.len() > usize::from(cfg.inbound_count)
            || usize::from(cfg.outbound_count) > REGIONS
            || usize::from(cfg.inbound_count) > REGIONS
        {
            return Err(Invalid::Index.into());
        }
        let config = Region {
            base: cfg.config.base,
            size: cfg.config.size,
            target: u64::from(cfg.primary + 1) << 24,
        };
        if !config.valid(cfg.granularity)
            || cfg.config.size < 4096
            || cfg.config.size > 0x10000
            || !cfg.config.size.is_power_of_two()
            || !cfg.config.base.is_multiple_of(cfg.config.size)
        {
            return Err(Invalid::Region.into());
        }
        set.outbound[0] = Some(config);
        for (dir, offset, ranges) in [
            (Direction::Outbound, 1, cfg.outbound),
            (Direction::Inbound, 0, cfg.inbound),
        ] {
            for (i, &r) in ranges.iter().enumerate() {
                let index = (i + offset) as u8;
                set.check(cfg, dir, index, Some(r))?;
                set.store(dir, index, Some(r));
            }
        }
        Ok(set)
    }
    fn bank(&self, dir: Direction) -> &[Option<Region>; REGIONS] {
        match dir {
            Direction::Outbound => &self.outbound,
            Direction::Inbound => &self.inbound,
        }
    }
    fn store(&mut self, dir: Direction, index: u8, value: Option<Region>) {
        let bank = match dir {
            Direction::Outbound => &mut self.outbound,
            Direction::Inbound => &mut self.inbound,
        };
        bank[usize::from(index)] = value;
    }
    fn check(
        &self,
        cfg: &Config<'_>,
        dir: Direction,
        index: u8,
        value: Option<Region>,
    ) -> Result<()> {
        let count = match dir {
            Direction::Outbound => cfg.outbound_count,
            Direction::Inbound => cfg.inbound_count,
        };
        if (dir == Direction::Outbound && index == 0) || index >= count {
            return Err(Invalid::Index.into());
        }
        let Some(region) = value else { return Ok(()) };
        if !region.valid(cfg.granularity) {
            return Err(Invalid::Region.into());
        }
        // Avoid straddling the bridge's 32-bit and 64-bit windows.
        if dir == Direction::Outbound
            && region.target < 1 << 32
            && region.destination().end().is_some_and(|v| v >= 1 << 32)
        {
            return Err(Invalid::Region.into());
        }
        for (i, &other) in self.bank(dir).iter().enumerate() {
            let Some(old) = other else {
                continue;
            };
            if i != usize::from(index)
                && (old.source().overlaps(region.source())
                    || (dir == Direction::Outbound
                        && i != 0
                        && old.destination().overlaps(region.destination())))
            {
                return Err(Invalid::Overlap.into());
            }
        }
        Ok(())
    }
    fn bridge(&self, dbi: &impl Mmio) {
        let mut low: Option<Range> = None;
        let mut high: Option<Range> = None;
        for r in self.outbound[1..].iter().flatten() {
            let window = if r.target < 1 << 32 {
                &mut low
            } else {
                &mut high
            };
            let end = r.target + (r.size - 1);
            *window = Some(match window {
                Some(old) => Range::new(old.start.min(r.target), old.end.max(end)),
                None => Range::new(r.target, end),
            });
        }
        dbi.write(d::MEMORY, bridge::encode_mem(low));
        let (prefetch, base, limit) = bridge::encode_pref(high, true);
        dbi.write(d::PREFETCH_LIMIT, 0);
        dbi.write(d::PREFETCH, prefetch);
        dbi.write(d::PREFETCH_BASE, base);
        dbi.write(d::PREFETCH_LIMIT, limit);
    }
    pub(crate) fn memory(&self, address: u64, size: u64) -> Option<u64> {
        self.outbound[1..]
            .iter()
            .flatten()
            .find_map(|r| r.inverse().translate(address, size))
    }
}

async fn program(
    h: &(impl Sleep + Diag + ?Sized),
    dbi: &impl Mmio,
    dir: Direction,
    index: u8,
    range: Option<Region>,
    bound: wait::Bound,
) -> Result<()> {
    let m = dbi.window(dir.offset(index).ok_or(Invalid::Index)?);
    m.write(r::CONTROL2, r::Control(0));
    let Some(range) = range else {
        wait::bit(
            h,
            Wait::Atu,
            &m,
            r::CONTROL2,
            r::Control::ENABLE,
            false,
            bound,
        )
        .await?;
        return Ok(());
    };
    let limit = range.source().end().ok_or(Invalid::Region)?;
    let tlp = if dir == Direction::Outbound && index == 0 {
        4
    } else {
        0
    };
    m.write(r::BASE_LOW, range.base as u32);
    m.write(r::BASE_HIGH, (range.base >> 32) as u32);
    m.write(r::LIMIT, limit as u32);
    m.write(r::LIMIT_HIGH, (limit >> 32) as u32);
    m.write(r::TARGET_LOW, range.target as u32);
    m.write(r::TARGET_HIGH, (range.target >> 32) as u32);
    m.write(
        r::CONTROL1,
        r::Type(tlp).with(r::Type::LARGE, u32::from(range.base >> 32 != limit >> 32)),
    );
    m.write(r::CONTROL2, r::Control(1 << 31));
    wait::bit(
        h,
        Wait::Atu,
        &m,
        r::CONTROL2,
        r::Control::ENABLE,
        true,
        bound,
    )
    .await?;
    Ok(())
}

impl<M: Mmio> Controller<'_, M> {
    pub(crate) async fn program_atu(&self, h: &(impl Sleep + Diag + ?Sized)) -> Result<()> {
        for (dir, n) in [
            (Direction::Outbound, self.cfg.outbound_count),
            (Direction::Inbound, self.cfg.inbound_count),
        ] {
            for i in 0..n {
                program(
                    h,
                    &self.w.dbi,
                    dir,
                    i,
                    self.regions.bank(dir)[usize::from(i)],
                    self.cfg.timeouts.atu,
                )
                .await?;
            }
        }
        self.regions.bridge(&self.w.dbi);
        Ok(())
    }
    pub(crate) fn disable_atu(&self) {
        for (dir, n) in [
            (Direction::Outbound, self.cfg.outbound_count),
            (Direction::Inbound, self.cfg.inbound_count),
        ] {
            for i in 0..n {
                if let Some(offset) = dir.offset(i) {
                    self.w.dbi.window(offset).write(r::CONTROL2, r::Control(0));
                }
            }
        }
    }
    /// Add, replace or close a memory window. Stop all affected transfers
    /// first. Outbound region zero is reserved. Changes persist across
    /// suspend and link recovery. Above 4 GiB use prefetchable resources.
    pub async fn set_window(
        &mut self,
        h: &(impl Sleep + Diag + ?Sized),
        dir: Direction,
        index: u8,
        range: Option<Region>,
    ) -> Result<()> {
        self.running()?;
        self.regions.check(&self.cfg, dir, index, range)?;
        enter(h, &mut self.state, State::Configuring);
        let result = program(h, &self.w.dbi, dir, index, range, self.cfg.timeouts.atu).await;
        if result.is_ok() {
            self.regions.store(dir, index, range);
            if dir == Direction::Outbound {
                self.regions.bridge(&self.w.dbi);
            }
        }
        self.finish(h, result, State::Running)
    }
    /// Current memory window. Index zero outbound is the reserved configuration viewport.
    #[must_use]
    pub fn window(&self, dir: Direction, index: u8) -> Option<Region> {
        self.regions
            .bank(dir)
            .get(usize::from(index))
            .copied()
            .flatten()
    }
    /// CPU physical address of a fully mapped PCI memory interval.
    #[must_use]
    pub fn memory(&self, address: u64, size: u64) -> Option<u64> {
        self.regions.memory(address, size)
    }
    /// Exclusive access to the configuration aperture.
    pub fn bus(&mut self) -> Result<Bus<'_, M>> {
        self.running()?;
        Ok(Bus::new(&self.w, &self.cfg))
    }
    /// Size one multifunction endpoint's BARs with decoding disabled and
    /// program the selected memory BAR. The caller assigns an available
    /// PCI address. Returns the translated CPU interval for mapping.
    /// Use [`pci::Controller`] directly to allocate a complete hierarchy.
    pub fn assign_bar(&mut self, bdf: Bdf, index: u8, address: u64) -> Result<Aperture> {
        self.running()?;
        let bus = Bus::new(&self.w, &self.cfg);
        if bdf.bus != bus.endpoint().bus || bdf.dev != 0 || bdf.func >= 8 || index >= 6 {
            return Err(Invalid::Bar.into());
        }
        let cfg = bus.function(bdf);
        let header = cfg.read8(pci::regs::PCI_HEADER_TYPE);
        if header == u8::MAX {
            return Err(Error::Gone);
        }
        if header & 0x7f != pci::regs::PCI_HEADER_TYPE_NORMAL {
            return Err(Invalid::Bar.into());
        }
        let (bars, _rom) = bar::read_bases(&cfg, 6, None, false);
        if cfg.read32(0) == u32::MAX {
            return Err(Error::Gone);
        }
        let Bar::Res(res) = bars[usize::from(index)] else {
            return Err(Invalid::Bar.into());
        };
        if !res.kind.is_mem()
            || !res.size.is_power_of_two()
            || !address.is_multiple_of(res.size)
            || (address >= 1 << 32 && (!res.kind.is_64() || !res.kind.is_prefetch()))
        {
            return Err(Invalid::Bar.into());
        }
        let base = self.memory(address, res.size).ok_or(Invalid::Region)?;
        bar::program_bar(&cfg, bdf, index, res.kind, address, false).map_err(|e| match e {
            pci::Error::Gone => Error::Gone,
            _ => Error::Device(Fault::Bar { index }),
        })?;
        Ok(Aperture {
            base,
            size: res.size,
        })
    }
}
