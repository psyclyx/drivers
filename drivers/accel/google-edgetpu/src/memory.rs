//! Remap reservations, telemetry and exact signed mapping checks.
//! linux: edgetpu-firmware.c, edgetpu-mailbox.c,
//! edgetpu-telemetry.c and edgetpu-google-iommu.c.
use crate::{
    CORES, Invalid, Result, Unsupported,
    error::{queue, resource},
    regs::NUM_EXT_MAILBOXES,
    wire::{Attachment, Layout, PeerProfile, region},
};
use gcip::image::{self, Image, Region, Target};
use gcip_mailbox::Telemetry;
use gcip_runtime::{Access, Domain, Grant, Import, Lease, Window};
use hw::{Barrier, DmaBuffer, Segment};

/// Caller-approved ranges for a single signed firmware layout.
pub struct Memory<D> {
    /// Contiguous image staging window, including any reserved padding.
    pub code: Window<D>,
    /// Host-writable shared-data extent. The queue buffers are subviews.
    pub shared: Grant,
    /// Firmware-private physical reservation, if the image requires one.
    pub secure: Option<Region>,
}

/// A neighboring pair of telemetry regions.
pub struct Rings<D> {
    /// Log records with typed metadata.
    pub log: D,
    /// Raw tracing stream.
    pub trace: D,
}

/// Separate optional hardware trace allocation outside the remap.
pub struct Hardware<D> {
    /// Full-page mapping in the firmware domain.
    pub grant: Grant,
    /// Ring with its own firmware cursor.
    pub ring: D,
}

/// The two DMA views for one external mailbox.
pub struct Queues<D> {
    /// DSP command pages.
    pub command: D,
    /// TPU response pages.
    pub response: D,
    /// Element geometry and scheduling policy.
    pub profile: PeerProfile,
}
impl<D: DmaBuffer> Queues<D> {
    pub(crate) fn initialize(&mut self) {
        for d in [&mut self.command, &mut self.response] {
            d.zero(0, d.len());
            d.sync_for_device(0, d.len());
        }
    }
}
/// Memory and queue allocations retained for all processor operations.
pub struct Buffers<D> {
    /// Code and independent remap reservations.
    pub memory: Memory<D>,
    /// Kernel queue and its request scratch area.
    pub control: D,
    /// Shared virtual-interface queues.
    pub user: D,
    /// Log and trace pairs in firmware order.
    pub telemetry: [Option<Rings<D>>; CORES],
    /// Optional hardware tracing region.
    pub hardware: Option<Hardware<D>>,
    /// External queue pairs in context order.
    pub peers: [Option<Queues<D>>; NUM_EXT_MAILBOXES],
}

/// Per-boot signed image, grants and host policy.
pub struct Boot<'a> {
    /// Signed image parsed for the TPU.
    pub image: &'a Image<'a>,
    /// One grant per host-visible mapping in image order. Scratch goes
    /// into the default domain. Shared fixed entries go to each client.
    pub grants: &'a [Grant],
    /// Optional initial firmware tracing level.
    pub tracing: Option<u32>,
    /// Optional firmware properties authorized by the caller.
    pub properties: Option<&'a [u8; gcip::kci::PARAMETERS]>,
}
impl<'a> Boot<'a> {
    /// Standard startup without extra control messages or host mappings.
    pub const fn new(image: &'a Image<'a>) -> Self {
        Self {
            image,
            grants: &[],
            tracing: None,
            properties: None,
        }
    }
}

/// Tracks entire arena reservations, including tail padding.
pub(crate) struct Arenas([Option<Region>; 2 + 2 * NUM_EXT_MAILBOXES]);
pub(crate) fn span(d: &impl DmaBuffer) -> Result<Region> {
    region(
        d.bus_addr().0,
        u32::try_from(d.len()).map_err(|_| Invalid::Memory)?,
    )
}
impl Arenas {
    pub(crate) fn new<D: DmaBuffer>(buffers: &Buffers<D>) -> Result<Self> {
        let mut arenas = [None; 2 + 2 * NUM_EXT_MAILBOXES];
        arenas[0] = Some(span(&buffers.control)?);
        arenas[1] = Some(span(&buffers.user)?);
        for (i, p) in buffers.peers.iter().enumerate() {
            if let Some(q) = p {
                arenas[2 + 2 * i] = Some(span(&q.command)?);
                arenas[3 + 2 * i] = Some(span(&q.response)?);
            }
        }
        for (i, slot) in arenas.iter().enumerate() {
            if let Some(a) = slot
                && arenas[..i].iter().flatten().any(|b| b.overlaps(*a))
            {
                return Err(Invalid::Memory.into());
            }
        }
        Ok(Self(arenas))
    }
    fn validate(&self, pool: Region) -> Result<()> {
        if self.0.iter().flatten().any(|r| !pool.contains(*r)) {
            return Err(Invalid::Memory.into());
        }
        Ok(())
    }
    pub(crate) fn attachment(&self, layout: Layout, index: usize) -> Result<Attachment> {
        if index >= NUM_EXT_MAILBOXES {
            return Err(Invalid::Peer.into());
        }
        let command = self.0[2 + 2 * index].ok_or(Invalid::Peer)?;
        let response = self.0[3 + 2 * index].ok_or(Invalid::Peer)?;
        Ok(Attachment {
            command: layout.physical(command)?,
            response: layout.physical(response)?,
        })
    }
}

pub(crate) struct Monitors<D> {
    pub(crate) telemetry: [Option<Rings<Telemetry<D>>>; CORES],
    pub(crate) hardware: Option<Hardware<Telemetry<D>>>,
}
impl<D: DmaBuffer> Monitors<D> {
    pub(crate) fn new(
        telemetry: [Option<Rings<D>>; CORES],
        hardware: Option<Hardware<D>>,
    ) -> Result<Self> {
        let pair = |rings: Option<Rings<D>>| -> Result<_> {
            Ok(if let Some(r) = rings {
                Some(Rings {
                    log: Telemetry::new(r.log).map_err(queue)?,
                    trace: Telemetry::new(r.trace).map_err(queue)?,
                })
            } else {
                None
            })
        };
        let [first, second] = telemetry;
        let hardware = if let Some(hw) = hardware {
            let ring = Telemetry::new(hw.ring).map_err(queue)?;
            if hw.grant.access() != Access::ReadWrite
                || hw.grant.device() != ring.mapping().addr.0
                || hw.grant.bytes() != ring.mapping().len
            {
                return Err(Invalid::Memory.into());
            }
            Some(Hardware {
                grant: hw.grant,
                ring,
            })
        } else {
            None
        };
        Ok(Self {
            telemetry: [pair(first)?, pair(second)?],
            hardware,
        })
    }
    pub(crate) fn into_buffers(self) -> ([Option<Rings<D>>; CORES], Option<Hardware<D>>) {
        (
            self.telemetry.map(|v| {
                v.map(|r| Rings {
                    log: r.log.into_buffer(),
                    trace: r.trace.into_buffer(),
                })
            }),
            self.hardware.map(|r| Hardware {
                grant: r.grant,
                ring: r.ring.into_buffer(),
            }),
        )
    }
    pub(crate) fn initialize(&mut self, h: &(impl Barrier + ?Sized)) -> Result<()> {
        for r in self.telemetry.iter_mut().flatten() {
            r.log.initialize(h).map_err(queue)?;
            r.trace.initialize(h).map_err(queue)?;
        }
        if let Some(hw) = &mut self.hardware {
            hw.ring.initialize(h).map_err(queue)?;
        }
        Ok(())
    }
    pub(crate) fn pair(&self, index: usize) -> Result<&Rings<Telemetry<D>>> {
        self.telemetry
            .get(index)
            .and_then(Option::as_ref)
            .ok_or_else(|| Invalid::Config.into())
    }
    pub(crate) fn pair_mut(&mut self, index: usize) -> Result<&mut Rings<Telemetry<D>>> {
        self.telemetry
            .get_mut(index)
            .and_then(Option::as_mut)
            .ok_or_else(|| Invalid::Config.into())
    }
    fn validate(&self, layout: Layout) -> Result<()> {
        for (i, r) in self.telemetry.iter().enumerate() {
            let segments = r.as_ref().map(|t| [t.log.mapping(), t.trace.mapping()]);
            let requested = if i < usize::from(layout.telemetry().count) {
                Some(layout.rings(i)?)
            } else {
                None
            };
            if segments != requested {
                return Err(Invalid::Memory.into());
            }
        }
        Ok(())
    }
    pub(crate) fn persistent(&self) -> Result<[(gcip::kci::Buffer, Option<Segment>); 3]> {
        let first = self.pair(0)?;
        // Rio maps instance zero once. The remaining instances immediately
        // follow it and use the lengths in the authenticated configuration.
        Ok([
            (gcip::kci::Buffer::Log, Some(first.log.mapping())),
            (gcip::kci::Buffer::Trace, Some(first.trace.mapping())),
            (
                gcip::kci::Buffer::HardwareTrace,
                self.hardware.as_ref().map(|h| h.ring.mapping()),
            ),
        ])
    }
}

pub(crate) struct Installed {
    pub(crate) saved: crate::control::Saved,
    pub(crate) rate: Option<u32>,
    pub(crate) properties: Option<[u8; gcip::kci::PARAMETERS]>,
    pub(crate) layout: Layout,
    pub(crate) versions: [u32; 4],
    pub(crate) firmware: Lease<{ image::DYNAMIC + 1 }>,
    pub(crate) shared: [Option<Grant>; image::FIXED],
}
impl<D: DmaBuffer> Memory<D> {
    pub(crate) fn install(
        &self,
        arenas: &Arenas,
        monitors: &Monitors<D>,
        boot: &Boot<'_>,
    ) -> Result<Installed> {
        let image = boot.image;
        if image.target() != Target::Tpu || image.standard_header().is_err() {
            return Err(Unsupported::Firmware.into());
        }
        let cfg = image.config();
        let layout = Layout::parse(cfg, self.code.device().start())?;
        if self.code.physical() != layout.code()
            || self.shared != layout.shared()
            || self.secure != layout.secure()
            || image.body().len() > layout.code().bytes() as usize
        {
            return Err(Invalid::Memory.into());
        }
        arenas.validate(layout.pool())?;
        monitors.validate(layout)?;
        let mut all =
            Lease::<{ image::DYNAMIC + image::FIXED + 1 }>::new(Target::Tpu, Domain::Firmware);
        all.import(cfg, Import::Host, boot.grants)
            .map_err(resource)?;
        let mut firmware = Lease::new(Target::Tpu, Domain::Firmware);
        let (scratch, fixed) = boot
            .grants
            .split_at_checked(cfg.scratch_count())
            .ok_or(Invalid::Memory)?;
        firmware
            .import(cfg, Import::Scratch, scratch)
            .map_err(resource)?;
        if let Some(hw) = &monitors.hardware {
            all.add(hw.grant).map_err(resource)?;
            firmware.add(hw.grant).map_err(resource)?;
        }
        if all.grants().iter().any(|&g| layout.reserved(g)) {
            return Err(Invalid::Memory.into());
        }
        for &g in firmware.grants() {
            if g.conflicts(self.shared)
                || self.code.device().overlaps(region(g.device(), g.bytes())?)
            {
                return Err(Invalid::Memory.into());
            }
        }
        let mut shared = [None; image::FIXED];
        for (entry, &grant) in shared.iter_mut().zip(fixed) {
            *entry = Some(grant);
        }
        Ok(Installed {
            saved: crate::control::Saved::new(boot.tracing),
            rate: None,
            properties: boot.properties.copied(),
            layout,
            versions: cfg.versions(),
            firmware,
            shared,
        })
    }
    pub(crate) fn stage(&mut self, h: &(impl Barrier + ?Sized), image: &Image<'_>) -> Result<()> {
        self.code
            .stage(h, 0, image.body(), self.code.physical().bytes() as usize)
            .map_err(resource)
    }
}
