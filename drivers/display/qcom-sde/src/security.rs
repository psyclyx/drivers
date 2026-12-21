//! Address domain selection for SDE 6.6. The caller supplies the live
//! buffer leases for all components of a protected frame. Each component
//! must belong to exactly one mapping. Protection follows the mapping,
//! independent of the choice of pipe or allocation layout.
//!
//! linux: sde_plane.c _sde_plane_validate_fb, _sde_plane_update_secure_session,
//! sde_hw_sspp.c sde_hw_sspp_setup_secure and
//! sde_crtc.c _sde_crtc_check_secure_blend_config.
use crate::{
    Error, Frame, Invalid, Layout, Pipe, Plane, Result,
    regs::{MDP_SID_ROT_RD, MDP_SID_ROT_WR, SSPP_SRC_ADDR_SW_STATUS},
    update,
};
use hw::{Barrier, Fence, Mmio, Segment, dma::memory::Memory};
use scm::{
    display::{Phase, Purpose},
    memory::{CP_PIXEL, Region},
};

/// Secure UI layer position on the four-stage mixer with a base layer.
/// linux: sde_hw_catalog.c _sde_hardware_post_caps.
pub const UI_STAGE: u8 = crate::mixer::MAX_STAGE - 1;

/// Secure translation domain for all device-only mappings in a frame.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Domain {
    /// Protected video IOVAs in the attached secure bank.
    Pixel,
    /// Protected physical camera preview. Ordinary overlays are allowed.
    Camera,
    /// Protected physical UI. Use a single DMA plane at [`UI_STAGE`].
    Ui,
}
impl Domain {
    /// VM grant required on protected storage.
    #[must_use]
    pub const fn vmid(self) -> u8 {
        match self {
            Self::Pixel => CP_PIXEL,
            Self::Camera => Purpose::Camera.vmid(),
            Self::Ui => Purpose::Ui.vmid(),
        }
    }
    pub(crate) const fn permitted(self, phase: Option<Phase>, ui: bool) -> bool {
        match self {
            Self::Pixel => !ui && matches!(phase, None | Some(Phase::Attached)),
            Self::Camera => !ui && matches!(phase, Some(Phase::Active(Purpose::Camera))),
            Self::Ui => ui && matches!(phase, Some(Phase::Active(Purpose::Ui))),
        }
    }
}

/// Program the independent SID aperture on each normal-world MDSS power
/// enable, including firmware handoff, before releasing the R3 engine.
/// Pass the mapped SID window. Firmware receives a separate stream identifier.
/// linux: sde_kms_init_rot_sid_hw and sde_hw_top.c sde_hw_set_rotator_sid.
pub fn restore_rotator_sid(h: &impl Barrier, sid: &impl Mmio) {
    const ROT_SID_ID_VAL: u32 = 0x1c;
    sid.write(MDP_SID_ROT_RD, ROT_SID_ID_VAL);
    sid.write(MDP_SID_ROT_WR, ROT_SID_ID_VAL);
    h.fence(Fence::Full);
}

pub(crate) const DENIED: Error = Error::Invalid(Invalid::Protection);

/// Hardware interleaves addresses for a multirect pair. Single
/// rectangles control all four bits, including unused addresses.
#[inline]
pub(crate) fn status(first: bool, second: Option<bool>) -> u8 {
    (if first { 5 } else { 0 }) | (if second.unwrap_or(first) { 10 } else { 0 })
}

/// Derive one plane's protection from uniquely covering allocations.
fn coverage(data: Segment, storage: &[impl Memory], physical: Option<Region>) -> Result<bool> {
    let range = Region {
        base: data.addr.0,
        size: u64::from(data.len),
    };
    let limit = range.end().ok_or(DENIED)?;
    if limit > 1 << 32 {
        return Err(DENIED);
    }
    let mut owner = None;
    for d in storage {
        let region = Region {
            base: d.iova().0,
            size: d.bytes() as u64,
        };
        let end = region.end().ok_or(DENIED)?;
        if region.base >= limit || end <= range.base {
            continue;
        }
        if owner.is_some() || region.base > range.base || end < limit {
            return Err(DENIED);
        }
        if d.is_protected() && (region.base == 0 || physical.is_some_and(|r| r.intersects(region)))
        {
            return Err(DENIED);
        }
        owner = Some(d.is_protected());
    }
    owner.ok_or(DENIED)
}

fn protected(p: &Plane<'_>, storage: &[impl Memory], physical: Option<Region>) -> Result<bool> {
    let image = &p.layer.image;
    let count = if p.layout == Layout::Linear {
        image.format.planes()
    } else {
        1
    };
    let mut components = image.planes[..count].iter();
    let first = coverage(components.next().ok_or(DENIED)?.data, storage, physical)?;
    for component in components {
        if coverage(component.data, storage, physical)? != first {
            return Err(DENIED);
        }
    }
    Ok(first)
}

/// Live and pending content. A transition blank is an opaque full-screen
/// dim layer with no source DMA, including during video scanout.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub(crate) enum Content {
    Ordinary,
    Blank,
    Protected([u8; 2]),
}
impl Content {
    /// All components belong to ordinary live mappings on takeover.
    pub(crate) fn ordinary(frame: &Frame<'_>, storage: &[impl Memory]) -> Result<()> {
        for plane in frame.planes {
            if protected(plane, storage, None)? {
                return Err(DENIED);
            }
        }
        Ok(())
    }
    pub(crate) fn classify(
        frame: &Frame<'_>,
        storage: &[impl Memory],
        domain: Domain,
        descriptor: Option<Region>,
    ) -> Result<Self> {
        if domain == Domain::Ui
            && (!matches!(frame.planes,[p] if p.pipe==Pipe::Dma && p.stage==UI_STAGE)
                || frame.fills.len() > 1)
        {
            return Err(DENIED);
        }
        let physical = if domain == Domain::Pixel {
            None
        } else {
            descriptor
        };
        let mut first = [None; 2];
        let mut masks = [0; 2];
        for plane in frame.planes {
            let secure = protected(plane, storage, physical)?;
            let i = plane.pipe as usize;
            masks[i] = if let Some(other) = first[i] {
                status(other, Some(secure))
            } else {
                first[i] = Some(secure);
                status(secure, None)
            };
        }
        if masks == [0, 0] {
            return Err(DENIED);
        }
        Ok(Self::Protected(masks))
    }
    pub(crate) const fn sensitive(self) -> bool {
        matches!(self, Self::Protected(_))
    }
    const fn masks(self) -> [u8; 2] {
        match self {
            Self::Protected(m) => m,
            _ => [0; 2],
        }
    }
    /// Program both rectangle selectors in one write per active pipe.
    /// Clear selectors when retiring the last protected layer on a pipe.
    pub(crate) fn program(
        self,
        previous: Self,
        h: &impl Barrier,
        m: &impl Mmio,
        frame: &Frame<'_>,
    ) -> Result<u32> {
        let mut flush = 0;
        for (i, pipe) in [Pipe::Vig, Pipe::Dma].into_iter().enumerate() {
            if previous.masks()[i] != 0 || frame.planes.iter().any(|p| p.pipe == pipe) {
                update(
                    m,
                    SSPP_SRC_ADDR_SW_STATUS.at(i, 0x20000),
                    0xf,
                    u32::from(self.masks()[i]),
                )?;
                flush |= if i == 0 { 1 } else { 1 << 11 };
            }
        }
        if flush != 0 {
            h.fence(Fence::DmaWrite);
        }
        Ok(flush)
    }
}
