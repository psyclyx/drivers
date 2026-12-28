//! What the GMU works with: its firmware, the memory the firmware asks for,
//! the message queues, the log and the power tables.
use crate::fw::{self, Block, Image, Range, Versions};
use crate::hfi::{self, Incoming, Queues};
use crate::queue::PAGE;
use crate::rpmh::Tables;
use crate::{Error, Invalid, Result};
use hw::{Barrier, BusAddr, DmaBuffer};
use iommu::prot::Prot;

/// Bytes of the firmware's log (`GMU_LOG_SIZE`).
pub const LOG_BYTES: usize = 0x1_0000;

/// The memory a [`Gmu`] lives in. Page aligned, whole pages.
///
/// Both sides write to the queues, a word at a time and next to each other.
/// Map them uncached on the host, or have the SMMU mark them coherent.
#[derive(Debug)]
pub struct GmuPages<D, const R: usize> {
    /// [`hfi::BYTES`].
    pub queues: D,
    /// [`LOG_BYTES`].
    pub log: D,
    /// One for each of [`Image::regions`], in that order.
    pub regions: [D; R],
}

/// Memory for the GMU's address space.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct Mapping {
    /// Address the GMU uses.
    pub va: u32,
    /// Where it is.
    pub pa: BusAddr,
    /// Bytes.
    pub len: usize,
    /// Who may do what there.
    pub prot: Prot,
}

/// The GMU's side of the driver.
#[derive(Debug)]
pub struct Gmu<'f, D, const R: usize> {
    image: Image<'f>,
    versions: Versions,
    pub(crate) queues: Queues<D>,
    log: D,
    regions: [D; R],
    pub(crate) tables: Tables,
}

impl<'f, D: DmaBuffer, const R: usize> Gmu<'f, D, R> {
    /// Lay out the memory. Every page is cleared: the GMU sees all of it.
    pub fn new(
        image: Image<'f>,
        tables: Tables,
        pages: GmuPages<D, R>,
    ) -> core::result::Result<Self, (Error, GmuPages<D, R>)> {
        if let Err(e) = Self::check(&image, &pages) {
            return Err((e.into(), pages));
        }
        let GmuPages {
            queues,
            mut log,
            mut regions,
        } = pages;
        let queues = match Queues::new(queues, image.free_va() + LOG_BYTES as u32) {
            Ok(q) => q,
            Err((e, queues)) => {
                let pages = GmuPages {
                    queues,
                    log,
                    regions,
                };
                return Err((e, pages));
            }
        };
        for (mem, range) in regions.iter_mut().zip(image.regions()) {
            let len = (range.len as usize).next_multiple_of(PAGE);
            mem.zero(0, len);
            mem.sync_for_device(0, len);
        }
        log.zero(0, LOG_BYTES);
        log.sync_for_device(0, LOG_BYTES);
        Ok(Self {
            versions: image.versions(),
            image,
            queues,
            log,
            regions,
            tables,
        })
    }

    fn check(image: &Image<'_>, pages: &GmuPages<D, R>) -> core::result::Result<(), Invalid> {
        let fits = |mem: &D, need: usize| {
            if mem.len() < need || !mem.bus_addr().is_aligned(PAGE as u64) {
                let have = mem.len();
                return Err(Invalid::Buffer { need, have });
            }
            Ok(())
        };
        fits(&pages.log, LOG_BYTES)?;
        let top = Range::new(image.free_va(), (LOG_BYTES + hfi::BYTES) as u32);
        if !fw::UNCACHED.contains(top) {
            return Err(Invalid::Region {
                va: top.va,
                len: top.len,
            });
        }
        let mut given = pages.regions.iter();
        for (i, r) in image.regions().enumerate() {
            let missing = Invalid::Region {
                va: r.va,
                len: r.len,
            };
            // A page can be mapped once.
            let meets = |o: Range| r.va < o.va + o.len && o.va < r.va + r.len;
            if !r.va.is_multiple_of(PAGE as u32) || image.regions().take(i).any(meets) {
                return Err(missing);
            }
            let mem = given.next().ok_or(missing)?;
            fits(mem, (r.len as usize).next_multiple_of(PAGE))?;
        }
        for block in image.blocks() {
            if let Block::Data { va, bytes } = block {
                let len = bytes.len() as u32;
                let at = Range::new(va, len);
                let own = fw::ITCM.contains(at) || fw::DTCM.contains(at);
                if !own && !image.regions().any(|r| r.contains(at)) {
                    return Err(Invalid::Region { va, len });
                }
            }
        }
        Ok(())
    }

    /// Give the memory back. The GMU must be powered down.
    #[must_use]
    pub fn into_buffers(self) -> GmuPages<D, R> {
        GmuPages {
            queues: self.queues.into_buffer(),
            log: self.log,
            regions: self.regions,
        }
    }

    /// What the GMU's own context bank has to map before it starts. It is
    /// not the one the streams use, and nothing else may be reachable
    /// through it. The firmware executes from some of these pages.
    pub fn mappings(&self) -> impl Iterator<Item = Mapping> + '_ {
        const KERNEL: Prot = Prot::RW.with(Prot::PRIV);
        let map = |va, mem: &D, len: usize| Mapping {
            va,
            pa: mem.bus_addr(),
            len: len.next_multiple_of(PAGE),
            prot: KERNEL,
        };
        let regions = self.image.regions().zip(&self.regions);
        regions
            .map(move |(r, mem)| map(r.va, mem, r.len as usize))
            .chain([
                map(self.log_va(), &self.log, LOG_BYTES),
                map(self.queues_va(), self.queues.memory(), hfi::BYTES),
            ])
    }

    pub(crate) fn log_va(&self) -> u32 {
        self.image.free_va()
    }
    pub(crate) fn queues_va(&self) -> u32 {
        self.log_va() + LOG_BYTES as u32
    }

    /// The first address behind what this has for itself.
    pub(crate) fn free_va(&self) -> u32 {
        (self.queues_va() + hfi::BYTES as u32).next_multiple_of(PAGE as u32)
    }
    /// The same in the part that the GMU caches.
    pub(crate) fn free_cached_va(&self) -> u32 {
        self.image.free_cached_va()
    }

    /// The versions the image carries.
    #[must_use]
    pub const fn versions(&self) -> &Versions {
        &self.versions
    }

    /// The firmware's log, a ring in a format of its own.
    #[must_use]
    pub const fn log(&self) -> &D {
        &self.log
    }

    /// The next message of the firmware's that nobody waits for. Call until
    /// `None` after an interrupt with
    /// [`HostIntr::DBGQ`](crate::regs::HostIntr::DBGQ).
    pub fn trace<B: Barrier + ?Sized>(&mut self, b: &B) -> Result<Option<Incoming>> {
        self.queues.trace(b)
    }

    /// Put the blocks that live in main memory there, and hand those for the
    /// GMU's own memory to `tcm`, a word at a time (`gen8_gmu_load_fw()`).
    pub(crate) fn load(&mut self, mut tcm: impl FnMut(Tcm, usize, u32)) {
        self.queues.reset();
        for block in self.image.blocks() {
            let Block::Data { va, bytes } = block else {
                continue;
            };
            let at = Range::new(va, bytes.len() as u32);
            let own = [(Tcm::Instructions, fw::ITCM), (Tcm::Data, fw::DTCM)];
            if let Some((which, range)) = own.into_iter().find(|(_, r)| r.contains(at)) {
                let first = (va - range.va) as usize / 4;
                for (i, w) in bytes.as_chunks::<4>().0.iter().enumerate() {
                    tcm(
                        which,
                        first + i,
                        u32::from_le_bytes([w[0], w[1], w[2], w[3]]),
                    );
                }
                continue;
            }
            for (r, mem) in self.image.regions().zip(&mut self.regions) {
                if r.contains(at) {
                    let offset = (va - r.va) as usize;
                    mem.write_bytes(offset, bytes);
                    mem.sync_for_device(offset, bytes.len());
                }
            }
        }
    }
}

/// The GMU's own memories.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub(crate) enum Tcm {
    Instructions,
    Data,
}
