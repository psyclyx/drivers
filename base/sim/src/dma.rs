//! Optional device-side DMA address translation.

use super::{Bus, BusAddr};
use hw::Segment;

/// Direction at the device. A read fetches bytes from host RAM.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum DmaAccess {
    /// Device reads memory.
    Read,
    /// Device writes memory.
    Write,
}

/// Why a device DMA operation could not reach its backing memory.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum DmaFault {
    /// The device range wraps past the address limit.
    Overflow(BusAddr),
    /// Translation or access control rejected this device address.
    Rejected(BusAddr),
    /// The route returned an invalid span or a page capture specified
    /// a malformed, repeated or discontinuous mapping.
    Invalid(BusAddr),
    /// A physical span is missing or crosses an allocation boundary.
    Unmapped(BusAddr),
}

/// A snapshot of device pages and permissions for a bus route.
///
/// Useful when a live IOMMU or bridge model belongs to another
/// single-threaded simulator. Capture from that model only after
/// installing all translations and completing invalidations. Clear the
/// bus route and recapture on every change of mapping or permissions.
#[derive(Debug, Clone)]
pub struct DmaPages {
    bytes: u32,
    entries: std::collections::BTreeMap<u64, [Option<BusAddr>; 2]>,
}

impl DmaPages {
    /// Start with no accessible device pages. Choose a power of two no
    /// larger than the smallest page used in any layer of translation.
    #[must_use]
    pub fn new(page_bytes: u32) -> Option<Self> {
        page_bytes.is_power_of_two().then(|| Self {
            bytes: page_bytes,
            entries: std::collections::BTreeMap::new(),
        })
    }

    /// Add one access permission to a nonempty, whole-page range.
    /// `translate` must resolve the requested direction and be linear
    /// within each page. Check the first and final byte of each page.
    /// Repeated permissions, misalignment, discontinuities, or any failed
    /// walk leave this snapshot unchanged. Do not include addresses outside
    /// the installed mappings.
    pub fn capture(
        &mut self,
        device: Segment,
        access: DmaAccess,
        mut translate: impl FnMut(BusAddr) -> Option<BusAddr>,
    ) -> Result<(), DmaFault> {
        let page = u64::from(self.bytes);
        if device.is_empty()
            || !device.addr.is_aligned(page)
            || !device.len.is_multiple_of(self.bytes)
        {
            return Err(DmaFault::Invalid(device.addr));
        }
        device
            .addr
            .0
            .checked_add(u64::from(device.len) - 1)
            .ok_or(DmaFault::Overflow(device.addr))?;
        let slot = access as usize;
        let mut staged = Vec::new();
        for index in 0..device.len / self.bytes {
            let base = device.addr.offset(u64::from(index) * page);
            if self
                .entries
                .get(&base.0)
                .is_some_and(|entry| entry[slot].is_some())
            {
                return Err(DmaFault::Invalid(base));
            }
            let end = base.offset(page - 1);
            let start = translate(base).ok_or(DmaFault::Rejected(base))?;
            let last = translate(end).ok_or(DmaFault::Rejected(end))?;
            if !start.is_aligned(page) || start.0.checked_add(page - 1) != Some(last.0) {
                return Err(DmaFault::Invalid(base));
            }
            staged.push((base.0, start));
        }
        for (base, physical) in staged {
            self.entries.entry(base).or_default()[slot] = Some(physical);
        }
        Ok(())
    }

    /// Resolve a prefix up to the next page boundary.
    #[must_use]
    pub fn lookup(&self, request: Segment, access: DmaAccess) -> Option<Segment> {
        if request.is_empty() {
            return None;
        }
        let off = request.addr.0 as u32 & (self.bytes - 1);
        let base = request.addr.0 - u64::from(off);
        let physical = self.entries.get(&base)?[access as usize]?;
        Some(Segment::new(
            physical.offset(u64::from(off)),
            request.len.min(self.bytes - off),
        ))
    }

    /// Replace the current route with this snapshot. The bus rejects
    /// every operation lacking its captured permission.
    pub fn install(self, bus: &mut Bus) {
        bus.set_dma_route(move |req, dir| self.lookup(req, dir));
    }
}

pub(super) type Route = Box<dyn Fn(Segment, DmaAccess) -> Option<Segment> + Send + Sync>;

struct Span {
    base: u64,
    offset: usize,
    bytes: usize,
}

/// Avoid allocation for a direct or single-span DMA.
#[derive(Default)]
struct Plan {
    first: Option<Span>,
    rest: Vec<Span>,
}

impl Plan {
    fn spans(self) -> impl Iterator<Item = Span> {
        self.first.into_iter().chain(self.rest)
    }
}

impl Bus {
    /// Route device DMA through a translator or permission check.
    ///
    /// Return a nonempty physical prefix of at most `request.len` bytes
    /// or `None` to deny it. Split at every page or allocation boundary.
    /// The bus translates the remainder in order before copying any data.
    /// A request larger than `u32::MAX` is split automatically.
    /// Translation itself may update page walks and fault registers,
    /// even if a later span fails.
    ///
    /// This applies to model-side reads, writes, word helpers and fallible
    /// variants. [`SimDma`](crate::SimDma), CPU traces, [`region`](Self::region)
    /// and [`region_mut`](Self::region_mut) use the physical backing.
    /// Use [`hw::dma::Remap`] to give the driver an established device
    /// address. The callback can own a permission-aware snapshot or a
    /// separate model and context. It must not re-enter this bus.
    ///
    /// ```
    /// use hw::Segment;
    /// use sim::{Bus, BusAddr, DmaAccess, DmaFault, DMA_BASE};
    /// let mut bus = Bus::new(DMA_BASE);
    /// let ram = bus.alloc(64, 64);
    /// bus.write_u32_le(ram, 42);
    /// bus.set_dma_route(move |req, access| {
    ///     let offset = req.addr.0.checked_sub(0x2000)?;
    ///     (access == DmaAccess::Read && offset < 64)
    ///         .then(|| Segment::new(ram.offset(offset), req.len.min(64 - offset as u32)))
    /// });
    /// assert_eq!(bus.read_u32_le(BusAddr(0x2000)), 42);
    /// assert_eq!(bus.try_write(BusAddr(0x2000), &[1]), Err(DmaFault::Rejected(BusAddr(0x2000))));
    /// ```
    pub fn set_dma_route(
        &mut self,
        route: impl Fn(Segment, DmaAccess) -> Option<Segment> + Send + Sync + 'static,
    ) {
        self.route = Some(Box::new(route));
    }

    /// Restore direct device access to the physical bus.
    pub fn clear_dma_route(&mut self) {
        self.route = None;
    }

    fn physical(&self, addr: BusAddr, bytes: usize) -> Result<Span, DmaFault> {
        let fault = DmaFault::Unmapped(addr);
        let (&base, region) = self.regions.range(..=addr.0).next_back().ok_or(fault)?;
        let offset = usize::try_from(addr.0 - base).map_err(|_| fault)?;
        if offset > region.len() || bytes > region.len() - offset {
            return Err(fault);
        }
        Ok(Span {
            base,
            offset,
            bytes,
        })
    }

    fn resolve(
        &self,
        mut addr: BusAddr,
        mut bytes: usize,
        access: DmaAccess,
    ) -> Result<Plan, DmaFault> {
        let mut plan = Plan::default();
        if bytes == 0 {
            return Ok(plan);
        }
        addr.0
            .checked_add(bytes as u64 - 1)
            .ok_or(DmaFault::Overflow(addr))?;
        let Some(route) = &self.route else {
            plan.first = Some(self.physical(addr, bytes)?);
            return Ok(plan);
        };
        loop {
            let req = Segment::new(addr, bytes.min(u32::MAX as usize) as u32);
            let mapped = route(req, access).ok_or(DmaFault::Rejected(addr))?;
            if mapped.len == 0
                || mapped.len > req.len
                || mapped
                    .addr
                    .0
                    .checked_add(u64::from(mapped.len) - 1)
                    .is_none()
            {
                return Err(DmaFault::Invalid(addr));
            }
            let span = self.physical(mapped.addr, mapped.len as usize)?;
            if plan.first.is_none() {
                plan.first = Some(span);
            } else {
                plan.rest.push(span);
            }
            bytes -= mapped.len as usize;
            if bytes == 0 {
                return Ok(plan);
            }
            addr = addr.offset(u64::from(mapped.len));
        }
    }

    /// Read through the current DMA route. On a fault `dst` is unchanged.
    pub fn try_read(&self, addr: BusAddr, mut dst: &mut [u8]) -> Result<(), DmaFault> {
        for span in self.resolve(addr, dst.len(), DmaAccess::Read)?.spans() {
            let (part, rest) = dst.split_at_mut(span.bytes);
            part.copy_from_slice(&self.regions[&span.base][span.offset..span.offset + span.bytes]);
            dst = rest;
        }
        Ok(())
    }

    /// Write through the current DMA route. On a fault memory is unchanged.
    pub fn try_write(&mut self, addr: BusAddr, mut src: &[u8]) -> Result<(), DmaFault> {
        for span in self.resolve(addr, src.len(), DmaAccess::Write)?.spans() {
            let (part, rest) = src.split_at(span.bytes);
            self.region_mut(BusAddr(span.base))[span.offset..span.offset + span.bytes]
                .copy_from_slice(part);
            src = rest;
        }
        Ok(())
    }
}
