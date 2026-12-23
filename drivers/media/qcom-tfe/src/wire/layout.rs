//! Compute write-master arbitration, sampling and frame arena offsets.
use super::Geometry;
use crate::{
    Camif, Invalid, Outputs, Path, Paths, Pattern, Port, Result, Stream, Sync, Unsupported,
};
use csi2::Bayer;
use hw::{
    Bound,
    time::{ms, us},
};

/// Reset and delivery watchdogs.
#[derive(Debug, Clone, Copy)]
pub struct Timeouts {
    /// Top-level global reset.
    pub reset: Bound,
    /// Polling fallback for frame completion.
    pub frame: Bound,
}
impl Timeouts {
    /// Linux global reset timeout and a one-second frame watchdog for
    /// callers without interrupt delivery.
    pub const LINUX: Self = Self {
        reset: Bound::new(ms(100), us(100)),
        frame: Bound::new(ms(1000), us(250)),
    };
}

/// One frontend operating on fixed image geometries.
#[derive(Debug, Clone, Copy)]
pub struct Config {
    /// Lease count in the frame arena, 2..=8.
    pub slots: u8,
    /// Pixel timing for processing, statistics or PDAF outputs.
    pub camif: Option<Camif>,
    /// Raw input patterns in RDI order.
    pub rdi: [Pattern; 3],
    /// Enable blanking counters on the selected input.
    pub diagnostic: Option<Path>,
    /// Clear CORE_CFG_1 bit zero on Titan 540 v1.0 as in
    /// `cam_tfe_camif_resource_start`.
    pub titan_540_v100: bool,
    /// Optional revision match.
    pub expected: Option<u32>,
    /// Control watchdogs.
    pub timeouts: Timeouts,
    streams: [Option<Stream>; 10],
}
impl Config {
    /// Empty route set. Add at least one output with [`Self::output`].
    #[must_use]
    pub const fn new(slots: u8) -> Self {
        Self {
            slots,
            camif: None,
            rdi: [Pattern::Bayer(Bayer::Rggb); 3],
            diagnostic: None,
            titan_540_v100: false,
            expected: None,
            timeouts: Timeouts::LINUX,
            streams: [None; 10],
        }
    }
    /// Bind one stream to its fixed hardware write master.
    pub fn output(mut self, stream: Stream) -> Result<Self> {
        let slot = &mut self.streams[stream.port.wm()];
        if slot.is_some() {
            return Err(Invalid::Port.into());
        }
        *slot = Some(stream);
        Ok(self)
    }
    /// Retrieve the route of a specific port. Aliased ports remain distinct.
    #[must_use]
    pub fn stream(&self, port: Port) -> Option<Stream> {
        self.streams[port.wm()].filter(|s| s.port == port)
    }
    /// Input synchronization mode.
    #[must_use]
    pub const fn sync(&self) -> Sync {
        match self.camif {
            Some(camif) => camif.sync,
            None => Sync::Local,
        }
    }
    /// Validate all routes and return the contiguous frame arena layout.
    pub fn layout(&self) -> Result<Layout> {
        self.partition(false)
    }

    /// Bind every eligible output to one device-only region. Statistics
    /// and PDAF use a separate CPU-mapped allocation.
    pub fn secure_layout(&self) -> Result<Layout> {
        self.partition(true)
    }

    pub(crate) fn partition(&self, secure: bool) -> Result<Layout> {
        if !(2..=8).contains(&self.slots) {
            return Err(Invalid::Slots.into());
        }
        for b in [self.timeouts.reset, self.timeouts.frame] {
            if !b.is_paced() {
                return Err(Invalid::Timing.into());
            }
        }
        let mut layout = Layout::default();
        let mut schedules = [None; 8];
        for &s in self.streams.iter().flatten() {
            let port = s.port;
            let geometry = s.geometry()?;
            let sampling = s.sampling.words()?;
            let group = port.group() as usize;
            if schedules[group].is_some_and(|other| other != sampling) {
                return Err(Invalid::Sampling.into());
            }
            schedules[group] = Some(sampling);
            let image = secure && port.supports_protection();
            let before = layout.slot_bytes;
            let offset = if image {
                layout.image_slot
            } else {
                before - layout.image_slot
            };
            layout.planes[port.wm()] = Some(Plane {
                port,
                geometry,
                sampling,
                offset,
            });
            layout.append(geometry.bytes)?;
            if image {
                layout.image_slot += layout.slot_bytes - before;
            }
            layout.paths |= port.path().flag();
            layout.outputs |= port.flag();
            layout.groups |= 1 << group;
            layout.rup |= 1 << port.rup();
        }
        if layout.paths.is_empty()
            || layout.paths.contains(Paths::CAMIF) != self.camif.is_some()
            || self
                .diagnostic
                .is_some_and(|p| !layout.paths.contains(p.flag()))
        {
            return Err(Invalid::Paths.into());
        }
        if let Some(camif) = self.camif {
            camif.epoch()?;
            camif.core()?;
            if camif.pdaf.is_some() != layout.outputs.contains(Outputs::PDAF) {
                return Err(Invalid::Port.into());
            }
            if camif.sync != Sync::Local && layout.paths != Paths::CAMIF {
                return Err(Unsupported::Sync.into());
            }
        }
        if secure && layout.image_slot == 0 {
            return Err(Invalid::Protection.into());
        }
        layout.finish(self.slots)?;
        Ok(layout)
    }
}

/// Location of a plane within one frame lease.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct Plane {
    /// Port owning the write master.
    pub port: Port,
    /// Per-client layout.
    pub geometry: Geometry,
    /// HFR words in [`super::Sampling::words`] order.
    pub sampling: [u32; 4],
    /// Byte offset from the frame slot in this port's allocation.
    pub offset: usize,
}
/// Complete frame arena layout and active masks.
#[derive(Debug, Default, Clone, Copy)]
pub struct Layout {
    /// Capture inputs.
    pub paths: Paths,
    /// Enabled outputs.
    pub outputs: Outputs,
    /// Active composite groups.
    pub groups: u8,
    /// Register update group bits.
    pub rup: u8,
    /// Size of one complete slot in bytes.
    pub slot_bytes: usize,
    /// Total bytes across both allocations.
    pub bytes: usize,
    image_slot: usize,
    image_bytes: usize,
    pub(crate) planes: [Option<Plane>; 10],
}
impl Layout {
    pub(crate) fn append(&mut self, bytes: u32) -> Result<()> {
        self.slot_bytes = self
            .slot_bytes
            .checked_add(bytes as usize)
            .and_then(|n| n.checked_next_multiple_of(Self::ALIGN))
            .ok_or(Invalid::Buffer)?;
        Ok(())
    }
    pub(crate) fn finish(&mut self, slots: u8) -> Result<()> {
        // Slots are told apart by an address that lacks its lower bits.
        let whole = |n: usize| n.checked_next_multiple_of(Self::GRAIN);
        let other = whole(self.slot_bytes - self.image_slot).ok_or(Invalid::Buffer)?;
        self.image_slot = whole(self.image_slot).ok_or(Invalid::Buffer)?;
        self.slot_bytes = self.image_slot.checked_add(other).ok_or(Invalid::Buffer)?;
        self.image_bytes = self
            .image_slot
            .checked_mul(usize::from(slots))
            .ok_or(Invalid::Buffer)?;
        self.bytes = self
            .slot_bytes
            .checked_mul(usize::from(slots))
            .ok_or(Invalid::Buffer)?;
        if self.bytes == 0 || u32::try_from(self.bytes - 1).is_err() {
            return Err(Invalid::Buffer.into());
        }
        Ok(())
    }
    /// Plane boundary in the arena.
    pub const ALIGN: usize = 64;
    /// Resolution of the last-consumed address. The hardware reports
    /// zeros below it. Every slot is a multiple of this.
    pub const GRAIN: usize = 4096;
    /// Device-only allocation size across all slots, zero for ordinary capture.
    #[must_use]
    pub const fn protected_bytes(&self) -> usize {
        self.image_bytes
    }

    /// CPU-mapped allocation size across all slots, zero for secure images alone.
    #[must_use]
    pub const fn mapped_bytes(&self) -> usize {
        self.bytes.saturating_sub(self.image_bytes)
    }

    /// True for enabled ports assigned to device-only memory.
    #[must_use]
    pub const fn protected(&self, port: Port) -> bool {
        self.image_slot != 0 && port.supports_protection() && self.outputs.contains(port.flag())
    }

    /// Distance to the next slot for a configured port. Secure images
    /// and ordinary statistics advance through separate allocations.
    #[must_use]
    pub const fn stride(&self, port: Port) -> usize {
        if self.protected(port) {
            self.image_slot
        } else {
            self.slot_bytes.saturating_sub(self.image_slot)
        }
    }

    /// Look up a configured output.
    #[must_use]
    pub fn plane(&self, port: Port) -> Option<Plane> {
        self.planes[port.wm()].filter(|p| p.port == port)
    }
    /// All planes in write-master order.
    pub fn planes(&self) -> impl Iterator<Item = Plane> + '_ {
        self.planes.iter().flatten().copied()
    }
    /// All plane outputs for the selected inputs and their update strobe.
    #[inline]
    pub fn selection(&self, paths: Paths) -> Result<(Outputs, u32)> {
        if paths.is_empty() || !self.paths.contains(paths) {
            return Err(Invalid::Paths.into());
        }
        let mut outputs = Outputs::NONE;
        let mut update = u32::from(paths.0);
        for p in self.planes() {
            if paths.contains(p.port.path().flag()) {
                outputs |= p.port.flag();
                update |= 1 << p.port.rup();
            }
        }
        Ok((outputs, update))
    }
    /// Top frame interrupt mask used by `cam_tfe_top_start`.
    #[must_use]
    pub fn frame_mask(&self) -> u32 {
        let mut mask = 0;
        for input in Path::ALL {
            if self.paths.contains(input.flag()) {
                mask |= if input == Path::Camif {
                    7
                } else {
                    3 << (4 * input as u8)
                };
            }
        }
        mask
    }
}
