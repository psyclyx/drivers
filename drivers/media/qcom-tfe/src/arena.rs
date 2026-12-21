//! Ordinary and protected writeback. Linux `cam_tfe_bus_can_be_secure`,
//! `cam_tfe_bus_acquire_tfe_out` and `cam_smmu_map_stage2_buffer_and_add_to_list`.
//! The secure context uses a contiguous physical range and skips normal
//! CPU synchronization. Firmware assignments, bank selection and isolation
//! must already be established by the trusted caller.

use crate::{Error, Invalid, Layout, Port, Result};
use hw::{
    DmaBuffer, Segment,
    dma::memory::{Memory, Protected, Unmapped},
};

/// A protected image lease and an optional CPU-managed area for statistics
/// and PDAF. Each allocation contains its own dense ring of frame slots.
#[derive(Debug)]
#[must_use]
pub struct Secure<L, D = Unmapped, W = Segment> {
    /// All enabled image and raw-interface outputs.
    pub images: Protected<L, W>,
    /// Ordinary memory for data explicitly permitted to leave the secure path.
    pub metadata: Option<D>,
}

impl<L, W> Secure<L, Unmapped, W> {
    /// Image-only capture. The allocation must be initialized, contiguous
    /// and accessible to the camera in its protected domain.
    pub const fn new(images: Protected<L, W>) -> Self {
        Self {
            images,
            metadata: None,
        }
    }
    /// Add exactly one ordinary allocation for the enabled metadata ports.
    pub fn with_metadata<D: DmaBuffer>(self, data: D) -> Secure<L, D, W> {
        Secure {
            images: self.images,
            metadata: Some(data),
        }
    }
}

/// A failed protected attach returns both allocations for retry or reclaim.
pub type Attach<T, A> = core::result::Result<T, (Error, A)>;

mod private {
    pub trait Sealed {}
    impl<D: hw::DmaBuffer> Sealed for D {}
    impl<L, D, W> Sealed for super::Secure<L, D, W> {}
}

/// Supported arena owners. An ordinary buffer exposes its whole ring.
/// A [`Secure`] owner exposes only the optional metadata mapping.
pub trait Arena: private::Sealed {
    /// Type of CPU-managed storage. Uninhabited for image-only protection.
    type Mapped: DmaBuffer;
    /// CPU mapping, if any, for the ordinary region.
    fn mapped(&self) -> Option<&Self::Mapped>;
    /// Exclusive access to the ordinary region.
    fn mapped_mut(&mut self) -> Option<&mut Self::Mapped>;
}
impl<D: DmaBuffer> Arena for D {
    type Mapped = D;
    fn mapped(&self) -> Option<&D> {
        Some(self)
    }
    fn mapped_mut(&mut self) -> Option<&mut D> {
        Some(self)
    }
}
impl<L, D: DmaBuffer, W> Arena for Secure<L, D, W> {
    type Mapped = D;
    fn mapped(&self) -> Option<&D> {
        self.metadata.as_ref()
    }
    fn mapped_mut(&mut self) -> Option<&mut D> {
        self.metadata.as_mut()
    }
}

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub(crate) struct Bases {
    image: u32,
    other: u32,
}

pub(crate) fn base(address: u64, capacity: usize, bytes: usize) -> Result<u32> {
    let address = u32::try_from(address).map_err(|_| Invalid::Buffer)?;
    let last =
        u32::try_from(bytes.checked_sub(1).ok_or(Invalid::Buffer)?).map_err(|_| Invalid::Buffer)?;
    if !address.is_multiple_of(Layout::ALIGN as u32)
        || capacity < bytes
        || address.checked_add(last).is_none()
    {
        return Err(Invalid::Buffer.into());
    }
    Ok(address)
}

// The two visible windows must not overlap, including unused padding.
pub(crate) const fn disjoint(a: u32, n: usize, b: u32, m: usize) -> bool {
    if a < b {
        n <= (b - a) as usize
    } else {
        m <= (a - b) as usize
    }
}

impl Bases {
    pub(crate) fn ordinary(d: &impl DmaBuffer, layout: &Layout) -> Result<Self> {
        let address = base(d.bus_addr().0, d.len(), layout.bytes)?;
        Ok(Self {
            image: address,
            other: address,
        })
    }

    #[inline]
    pub(crate) const fn at(self, port: Port) -> u32 {
        if port.supports_protection() {
            self.image
        } else {
            self.other
        }
    }
}

impl<L, D: DmaBuffer, W: Copy + Into<Segment>> Secure<L, D, W> {
    pub(crate) fn bind(&self, layout: &Layout) -> Result<Bases> {
        let image = base(
            self.images.iova().0,
            self.images.bytes(),
            layout.protected_bytes(),
        )?;
        let other = match (self.metadata.as_ref(), layout.mapped_bytes()) {
            (None, 0) => u32::MAX,
            (None, _) | (Some(_), 0) => return Err(Invalid::Protection.into()),
            (Some(d), bytes) => {
                let address = base(d.bus_addr().0, d.len(), bytes)?;
                if !disjoint(image, self.images.bytes(), address, d.len()) {
                    return Err(Invalid::Protection.into());
                }
                address
            }
        };
        Ok(Bases { image, other })
    }
}
