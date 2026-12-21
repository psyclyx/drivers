//! Content protection for Venus IOMMU contexts.
//!
//! Linux `techpack/video/msm/vidc/msm_smem.c` chooses both a secure
//! heap (get_secure_flag_for_buffer_type) and an IOMMU context
//! (msm_smem_get_context_bank). Encoder ports reverse the decoder's
//! input and output roles. Metadata remains in normal memory.
//!
//! The platform must assign the backing pages and map each IOVA in
//! its proper context before handing over a [`video::Protected`]
//! lease. It must also implement [`crate::Step::Protect`]. Validating
//! IOVAs does not attest the platform's page tables or page owners.

use crate::{Invalid, Nal, Result, Settings, Setup, Unsupported};
use hw::{BusAddr, Segment};
use scm::memory;
use vidc_hfi::Buffer;
use video::Arena;

/// Firmware payload class and corresponding CP context.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Class {
    /// Coded data and associated scratch.
    Bitstream,
    /// Uncompressed images, including retained decoder surfaces.
    Pixel,
    /// Protected auxiliary memory.
    NonPixel,
}

impl Class {
    /// Destination VM identifier for an SCM page assignment.
    #[must_use]
    pub const fn vmid(self) -> u8 {
        match self {
            Self::Bitstream => memory::CP_BITSTREAM,
            Self::Pixel => memory::CP_PIXEL,
            Self::NonPixel => memory::CP_NON_PIXEL,
        }
    }

    /// Input and output classes, including any secondary output.
    #[must_use]
    pub const fn ports(decode: bool) -> [Self; 2] {
        if decode {
            [Self::Bitstream, Self::Pixel]
        } else {
            [Self::Pixel, Self::Bitstream]
        }
    }

    /// Return the required class for a secure session. Extra records
    /// stay ordinary. The AR50 secure contexts have no Recon binding.
    pub const fn for_buffer(kind: Buffer, decode: bool) -> Result<Option<Self>> {
        Ok(match kind {
            Buffer::Input => Some(Self::ports(decode)[0]),
            Buffer::Output | Buffer::Output2 => Some(Self::ports(decode)[1]),
            Buffer::Scratch => Some(Self::Bitstream),
            Buffer::Persist => Some(if decode {
                Self::Bitstream
            } else {
                Self::NonPixel
            }),
            Buffer::Scratch1 | Buffer::Persist1 => Some(Self::NonPixel),
            Buffer::Scratch2 => Some(Self::Pixel),
            Buffer::ExtraInput | Buffer::ExtraOutput | Buffer::ExtraOutput2 => None,
            Buffer::Recon => return Err(crate::Error::Unsupported(Unsupported::Feature)),
        })
    }
}

/// One resource per protected context. The same shape names IOMMU
/// windows, private allocation owners and high water marks.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Work<T> {
    /// CP_BITSTREAM.
    pub bitstream: T,
    /// CP_PIXEL.
    pub pixel: T,
    /// CP_NON_PIXEL.
    pub nonpixel: T,
}
impl<T> Work<T> {
    /// Transform the resources in bitstream, pixel, nonpixel order.
    #[must_use]
    pub fn map<U>(self, mut f: impl FnMut(T) -> U) -> Work<U> {
        Work {
            bitstream: f(self.bitstream),
            pixel: f(self.pixel),
            nonpixel: f(self.nonpixel),
        }
    }
    /// Borrow a single resource.
    #[must_use]
    pub const fn get(&self, class: Class) -> &T {
        match class {
            Class::Bitstream => &self.bitstream,
            Class::Pixel => &self.pixel,
            Class::NonPixel => &self.nonpixel,
        }
    }
    pub(crate) const fn get_mut(&mut self, class: Class) -> &mut T {
        match class {
            Class::Bitstream => &mut self.bitstream,
            Class::Pixel => &mut self.pixel,
            Class::NonPixel => &mut self.nonpixel,
        }
    }
}
impl<T: video::Memory> Work<T> {
    pub(crate) fn windows(&self) -> Result<Work<Arena>> {
        if !self.bitstream.is_protected()
            || !self.pixel.is_protected()
            || !self.nonpixel.is_protected()
        {
            return Err(Invalid::Protection.into());
        }
        Ok(Work {
            bitstream: Arena::of(&self.bitstream).map_err(Invalid::Video)?,
            pixel: Arena::of(&self.pixel).map_err(Invalid::Video)?,
            nonpixel: Arena::of(&self.nonpixel).map_err(Invalid::Video)?,
        })
    }
}
impl Work<Arena> {
    pub(crate) const fn areas(self) -> [Arena; 3] {
        [self.bitstream, self.pixel, self.nonpixel]
    }
}

/// Session-private allocations used by [`crate::Memory::plan`].
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Workspace {
    /// Ordinary metadata and, in an ordinary session, private buffers.
    pub private: Arena,
    /// Private secure arenas for a protected session.
    pub protected: Option<Work<Arena>>,
}
impl From<Arena> for Workspace {
    fn from(private: Arena) -> Self {
        Self {
            private,
            protected: None,
        }
    }
}
impl Workspace {
    pub(crate) fn check(self) -> Result<()> {
        validate(
            core::iter::once(self.private).chain(self.protected.into_iter().flat_map(Work::areas)),
        )
    }
}

pub(crate) fn validate(areas: impl Iterator<Item = Arena> + Clone) -> Result<()> {
    let previous = areas.clone();
    for (i, area) in areas.enumerate() {
        if area.base() == 0 || !area.segment().addr.is_aligned(4096) {
            return Err(Invalid::Mapping.into());
        }
        if previous.clone().take(i).any(|other| area.overlaps(other)) {
            return Err(Invalid::Overlap.into());
        }
    }
    Ok(())
}

fn inside(bank: Arena, area: Arena) -> bool {
    bank.base() <= area.base() && area.segment().end() <= bank.segment().end()
}

/// Immutable context-bank apertures and cold-boot SCM arguments.
/// These are caller-supplied IOVA pools, never physical addresses.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct ContextBanks {
    ordinary: Arena,
    secure: Work<Arena>,
    protection: memory::Video,
}

impl ContextBanks {
    /// Linux `hfi_common.c::__protect_cp_mem` protects the aperture
    /// from zero up to the normal bank, with a non-pixel subrange.
    /// Require separate page-aligned pools inside that aperture.
    pub fn new(ordinary: Arena, secure: Work<Arena>) -> Result<Self> {
        let areas = secure.areas();
        if core::iter::once(ordinary)
            .chain(areas)
            .any(|v| !v.segment().addr.is_aligned(4096) || !v.bytes().is_multiple_of(4096))
            || areas
                .iter()
                .any(|v| v.segment().end() > u64::from(ordinary.base()))
        {
            return Err(Invalid::Protection.into());
        }
        for (i, v) in areas.iter().enumerate() {
            if areas[..i].iter().any(|&other| v.overlaps(other)) {
                return Err(Invalid::Overlap.into());
            }
        }
        let protection = memory::Video::new(
            Segment::new(BusAddr(0), ordinary.base()),
            Some(secure.nonpixel.segment()),
        )
        .map_err(|_| Invalid::Protection)?;
        Ok(Self {
            ordinary,
            secure,
            protection,
        })
    }
    /// IOVA bank used by HFI, metadata and unprotected sessions.
    #[must_use]
    pub const fn ordinary(self) -> Arena {
        self.ordinary
    }
    /// Secure bank for each class.
    #[must_use]
    pub const fn secure(self) -> Work<Arena> {
        self.secure
    }
    /// Typed SCM request used at processor boot.
    #[must_use]
    pub const fn protection(self) -> memory::Video {
        self.protection
    }

    pub(crate) fn ordinary_area(self, area: Arena) -> Result<()> {
        if inside(self.ordinary, area) {
            Ok(())
        } else {
            Err(Invalid::Protection.into())
        }
    }
    pub(crate) fn session(
        self,
        areas: [Arena; 3],
        work: Option<Work<Arena>>,
        decode: bool,
    ) -> Result<()> {
        self.ordinary_area(areas[0])?;
        if let Some(w) = work {
            let [input, output] = Class::ports(decode);
            if !inside(*self.secure.get(input), areas[1])
                || !inside(*self.secure.get(output), areas[2])
                || self
                    .secure
                    .areas()
                    .into_iter()
                    .zip(w.areas())
                    .any(|(bank, area)| !inside(bank, area))
            {
                return Err(Invalid::Protection.into());
            }
        } else {
            self.ordinary_area(areas[1])?;
            self.ordinary_area(areas[2])?;
        }
        Ok(())
    }
}

impl Setup {
    /// Check the AR50 Lite secure stream restrictions. Linux
    /// `msm_vidc_platform.c` caps protected bitrate at 35 Mbit/s.
    /// `msm_venc.c` uses one input plane and Annex B framing.
    pub fn check_protected(self) -> Result<()> {
        self.check()?;
        if let Settings::Encode(e) = self.settings {
            if e.bitrate > 35_000_000
                || e.nal != Nal::AnnexB
                || e.control == crate::Control::Quality
            {
                return Err(Invalid::Parameters.into());
            }
            if self.extra_bytes[0] != 0 || self.metadata.input() {
                return Err(Invalid::Metadata.into());
            }
        }
        Ok(())
    }
}
