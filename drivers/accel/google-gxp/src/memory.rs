//! Authenticated image staging, host-owned configuration and DMA grants.
use crate::{
    CORES, Invalid, Result, Unsupported,
    error::resource,
    wire::{self, Shared},
};
use gcip::image::{Config, Image, Region, Target};
use gcip_runtime::{Access, Domain, Grant, Import, Lease, Window};
use hw::{Barrier, DmaBuffer, Segment};

/// Number of mappings for an image, covering every GCIP host slot.
pub(crate) const IMAGE_GRANTS: usize = gcip::image::DYNAMIC + gcip::image::FIXED;
/// CPU views of non-overlapping contiguous allocations. The caller
/// creates separate views of the same MCU remap at the documented offsets.
pub struct Memory<D> {
    /// MCU code at the start of the physical remap.
    pub mcu: Window<D>,
    /// Writable image windows with the final DSP IOVAs.
    pub cores: [Window<D>; CORES],
    /// One 512 KiB pool inside the MCU data extent.
    pub shared: Window<D>,
    /// Last page of the MCU remap.
    pub boot: Window<D>,
}
/// Queue and telemetry arenas within the MCU data pool. Their bus
/// addresses are MCU IOVAs, independent of the host physical allocation.
pub struct Arenas<D> {
    /// Control queue including its response workspace.
    pub control: D,
    /// UCI including per-command supplementary storage.
    pub user: D,
    /// Optional dedicated inter-IP fence queue.
    pub fences: Option<D>,
    /// Optional coherent firmware log ring.
    pub log: Option<D>,
    /// Optional coherent firmware trace ring.
    pub trace: Option<D>,
}
/// All persistent CPU-side DMA views.
pub struct Buffers<D> {
    /// Image, boot and configuration views.
    pub memory: Memory<D>,
    /// Mailbox and telemetry views.
    pub arenas: Arenas<D>,
}

/// Verified header structure with separate immutable bodies. The secure
/// service performs authentication after staging and before ELF placement.
pub struct Images<'a> {
    pub(crate) mcu: Image<'a>,
    pub(crate) cores: [Image<'a>; CORES],
}
impl<'a> Images<'a> {
    /// Parse four signed-container files in loader order.
    pub fn parse(mcu: &'a [u8], cores: [&'a [u8]; CORES]) -> Result<Self> {
        let parse = |data: &'a [u8]| -> Result<Image<'a>> {
            let image = Image::parse(data, Target::Dsp).map_err(Invalid::Data)?;
            image.standard_header().map_err(|_| Unsupported::Firmware)?;
            if image.config().sanitizer().0 != 0 {
                return Err(Unsupported::Firmware.into());
            }
            Ok(image)
        };
        let mcu = parse(mcu)?;
        if !mcu.config().privilege().protected() {
            return Err(Unsupported::Firmware.into());
        }
        let [first, second, third] = cores;
        Ok(Self {
            mcu,
            cores: [parse(first)?, parse(second)?, parse(third)?],
        })
    }
    /// MCU resource declarations. Independent grants remain necessary.
    pub fn manager_config(&self) -> &Config {
        self.mcu.config()
    }
    /// Core 0 supplies the virtual-device layout.
    pub fn core_config(&self) -> &Config {
        self.cores[0].config()
    }
}

/// Writable memory granted to core logging and crash dumps. Keep
/// separately managed payloads pinned until full shutdown.
#[derive(Debug, Clone, Copy, Default, PartialEq, Eq)]
pub struct Diagnostics {
    /// Per-core logger grants, mapped into every client.
    pub logs: [Option<Grant>; CORES],
    /// Shared DSP dump storage in each client domain.
    pub core_dump: Option<Grant>,
    /// MCU dump storage inside the data remap.
    pub mcu_dump: Option<Segment>,
}
/// Boot inputs. The controller retains metadata and grants, never
/// references to the files or properties after startup returns.
pub struct Boot<'a> {
    /// Caller-owned protected image files.
    pub images: &'a Images<'a>,
    /// MCU host-owned mappings in image order.
    pub grants: &'a [Grant],
    /// Optional firmware property table.
    pub properties: Option<&'a [u8; gcip::kci::PARAMETERS]>,
    /// Identity of the externally provisioned coherent wait and signal tables.
    pub fences: Option<[Segment; 2]>,
    /// Optional core and MCU diagnostic regions.
    pub diagnostics: Diagnostics,
}
impl<'a> Boot<'a> {
    /// Default boot without extra grants or optional messages.
    pub fn new(images: &'a Images<'a>) -> Self {
        Self {
            images,
            grants: &[],
            properties: None,
            fences: None,
            diagnostics: Diagnostics::default(),
        }
    }
}
pub(crate) struct Installed {
    pub(crate) fences: Option<[Segment; 2]>,
    pub(crate) core: Config,
    pub(crate) layout: Shared,
    pub(crate) diagnostics: Diagnostics,
}
fn region(a: u64, len: u32) -> Result<Region> {
    Region::new(a, len).map_err(|_| Invalid::Memory.into())
}
fn sub(r: Region, offset: u32, len: u32) -> Result<Region> {
    r.sub(offset, len).map_err(|_| Invalid::Memory.into())
}
impl<D: DmaBuffer> Memory<D> {
    fn remap(&self) -> Result<(Region, Region)> {
        let device = region(self.mcu.device().start(), wire::REMAP)?;
        let physical = region(self.mcu.physical().start(), wire::REMAP)?;
        if device.end() > 1 << 32 || self.mcu.device().bytes() > wire::DATA_OFFSET {
            return Err(Invalid::Memory.into());
        }
        Ok((device, physical))
    }
    pub(crate) fn validate(&self, arenas: &Arenas<D>) -> Result<[Option<Region>; 5]> {
        let (device, physical) = self.remap()?;
        let data = sub(
            device,
            wire::DATA_OFFSET,
            wire::BOOT_OFFSET - wire::DATA_OFFSET,
        )?;
        let shared = self.shared.device();
        if shared.bytes() != wire::SHARED
            || !data.contains(shared)
            || self.shared.physical()
                != sub(
                    physical,
                    (shared.start() - device.start()) as u32,
                    wire::SHARED,
                )?
            || self.boot.device() != sub(device, wire::BOOT_OFFSET, 4096)?
            || self.boot.physical() != sub(physical, wire::BOOT_OFFSET, 4096)?
        {
            return Err(Invalid::Memory.into());
        }
        for (i, core) in self.cores.iter().enumerate() {
            if core.device().bytes() > wire::CORE_BYTES
                || core.device().end() > 1 << 32
                || core.device().overlaps(device)
                || core.physical().overlaps(physical)
                || self.cores[..i].iter().any(|other| other.overlaps(core))
            {
                return Err(Invalid::Memory.into());
            }
        }
        let span = |dma: &D| {
            region(
                dma.bus_addr().0,
                u32::try_from(dma.len()).map_err(|_| Invalid::Memory)?,
            )
        };
        let active = [
            Some(span(&arenas.control)?),
            Some(span(&arenas.user)?),
            arenas.fences.as_ref().map(span).transpose()?,
            arenas.log.as_ref().map(span).transpose()?,
            arenas.trace.as_ref().map(span).transpose()?,
        ];
        check_pool(data, shared, &active)?;
        Ok(active)
    }
    pub(crate) fn reserved(&self, grant: Grant) -> Result<bool> {
        Ok(grant.overlaps(self.remap()?.1)
            || self.cores.iter().any(|c| grant.overlaps(c.physical())))
    }
    pub(crate) fn install(
        &self,
        boot: &Boot<'_>,
        lease: &mut Lease<IMAGE_GRANTS>,
        pool: &[Option<Region>; 5],
    ) -> Result<Installed> {
        if let Some(seg) = boot.diagnostics.mcu_dump {
            let data = sub(
                self.remap()?.0,
                wire::DATA_OFFSET,
                wire::BOOT_OFFSET - wire::DATA_OFFSET,
            )?;
            let dump = region(seg.addr.0, seg.len)?;
            if !data.contains(dump)
                || dump.overlaps(self.shared.device())
                || pool.iter().flatten().any(|r| r.overlaps(dump))
            {
                return Err(Invalid::Memory.into());
            }
        }
        let remap = self.remap()?.0;
        if boot.grants.len() > IMAGE_GRANTS {
            return Err(Invalid::Capacity.into());
        }
        for &g in boot.grants {
            if self.reserved(g)? || remap.overlaps(region(g.device(), g.bytes())?) {
                return Err(Invalid::Memory.into());
            }
        }
        let images = boot.images;
        let core = images.core_config();
        let layout = Shared::parse(core)?;
        if images.mcu.body().len() > self.mcu.device().bytes() as usize {
            return Err(Invalid::Memory.into());
        }
        for (slot, image) in self.cores.iter().zip(&images.cores) {
            let cfg = image.config();
            if Shared::parse(cfg)? != layout || cfg.scratch_count() != core.scratch_count() {
                return Err(Unsupported::Protocol.into());
            }
            for i in 0..cfg.scratch_count() {
                if cfg.host(i).map_err(Invalid::Data)? != core.host(i).map_err(Invalid::Data)? {
                    return Err(Unsupported::Protocol.into());
                }
            }
            wire::sections(image.body(), slot.device(), |_| Ok(()))?;
        }
        let diagnostics = boot.diagnostics;
        Shared::descriptor(&diagnostics.logs, diagnostics.core_dump)?;
        let mut test = Lease::<12>::new(Target::Dsp, Domain::Firmware);
        for slot in &self.cores {
            test.add(slot.grant(Access::Read).map_err(resource)?)
                .map_err(resource)?;
        }
        layout.map(&mut test, self.shared.physical(), 0)?;
        for g in diagnostics
            .logs
            .into_iter()
            .chain([diagnostics.core_dump])
            .flatten()
        {
            if self.reserved(g)? {
                return Err(Invalid::Memory.into());
            }
            test.add(g).map_err(resource)?;
        }
        lease
            .import(images.manager_config(), Import::Host, boot.grants)
            .map_err(resource)?;
        Ok(Installed {
            fences: boot.fences,
            core: core.clone(),
            layout,
            diagnostics,
        })
    }
    pub(crate) fn stage(&mut self, h: &(impl Barrier + ?Sized), boot: &Boot<'_>) -> Result<()> {
        let images = boot.images;
        self.mcu
            .stage(
                h,
                0,
                images.mcu.body(),
                self.mcu.physical().bytes() as usize,
            )
            .map_err(resource)?;
        for (slot, image) in self.cores.iter_mut().zip(&images.cores) {
            slot.stage(h, 0, image.body(), slot.physical().bytes() as usize)
                .map_err(resource)?;
        }
        Ok(())
    }
    pub(crate) fn arrange(
        &mut self,
        h: &(impl Barrier + ?Sized),
        boot: &Boot<'_>,
        layout: Shared,
    ) -> Result<()> {
        for (slot, image) in self.cores.iter_mut().zip(&boot.images.cores) {
            wire::sections(image.body(), slot.device(), |s| {
                slot.stage(h, s.offset, s.data, s.extent).map_err(resource)
            })?;
        }
        let d = boot.diagnostics;
        let bytes = Shared::descriptor(&d.logs, d.core_dump)?;
        self.shared
            .stage(
                h,
                layout.offset() as usize,
                &bytes,
                layout.system().bytes() as usize,
            )
            .map_err(resource)
    }
    pub(crate) fn mode(
        &mut self,
        h: &(impl Barrier + ?Sized),
        recovery: bool,
        dump: Option<Segment>,
    ) -> Result<()> {
        let boot = wire::boot(recovery, dump.map(|s| region(s.addr.0, s.len)).transpose()?)?;
        self.boot.stage(h, 0, &boot, boot.len()).map_err(resource)
    }
}

pub(crate) fn check_pool(data: Region, shared: Region, active: &[Option<Region>]) -> Result<()> {
    for (i, current) in active.iter().enumerate() {
        if let Some(r) = current
            && (!data.contains(*r)
                || shared.overlaps(*r)
                || active[..i].iter().flatten().any(|a| a.overlaps(*r)))
        {
            return Err(Invalid::Memory.into());
        }
    }
    Ok(())
}
