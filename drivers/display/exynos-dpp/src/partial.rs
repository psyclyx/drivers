//! Partial refresh. linux: is_partial_supported, exynos_partial_check,
//! exynos_partial_reconfig_coords in exynos_drm_partial.c.
use crate::{Channel, Error, Frame, Invalid, Plan, Result, Unsupported};
use scanout::{Layer, Rect};

/// One clipped source and the corresponding localized mixer destination.
/// The original image, layout and color tables remain in use.
#[derive(Clone, Copy, Debug)]
pub struct Partial<'a> {
    source: Frame<'a>,
    layer: Layer,
}
impl Partial<'_> {
    /// Pass this frame to [crate::Controller::submit]. Use `layer.dst`
    /// for the window in the partial DECON transaction.
    #[must_use]
    pub const fn frame(&self) -> Frame<'_> {
        Frame {
            layer: &self.layer,
            ..self.source
        }
    }
}

/// All endpoints have been checked against the original layer.
pub(crate) const fn inset(outer: [i32; 2], inner: [i32; 2], reverse: bool) -> i32 {
    if reverse {
        outer[1] - inner[1]
    } else {
        inner[0] - outer[0]
    }
}

impl<'a> Frame<'a> {
    /// Prepare a plane for a prevalidated command update area in display
    /// coordinates. The returned destination is relative to that area.
    /// Omit this plane for `Ok(None)`. On any rejection, preflight all
    /// planes again as a full-screen transaction before programming.
    ///
    /// Quarter turns and scaling need a full refresh. For reflections,
    /// trimming the leading edge of the destination trims the trailing
    /// edge of the source. Preserve occlusion only for usable block sizes.
    pub fn partial(self, channel: Channel, region: Rect) -> Result<Option<Partial<'a>>> {
        if channel.bank().is_none()
            || region.intersect(&Rect::from_size(8190, 8190)) != Some(region)
        {
            return Err(Error::Invalid(Invalid::Config));
        }
        let mut layer = *self.layer;
        let dst = layer.dst;
        let Some(visible) = dst.intersect(&region) else {
            return Ok(None);
        };
        let src = layer.src;
        let tr = layer.transform;
        if tr.rotate || src.width() != dst.width() || src.height() != dst.height() {
            return Err(Error::Unsupported(Unsupported::Transform));
        }
        Plan::calculate(channel, &self)?;
        let x = inset([dst.x1, dst.x2], [visible.x1, visible.x2], tr.reflect_x);
        let y = inset([dst.y1, dst.y2], [visible.y1, visible.y2], tr.reflect_y);
        let window = Rect::new(x, y, visible.width(), visible.height());
        layer.src = window.translate(src.x1, src.y1);
        layer.dst = visible.translate(-region.x1, -region.y1);
        let block = self
            .block
            .and_then(|b| b.intersect(&window))
            .filter(|r| r.width() >= 4 && r.height() >= 4)
            .map(|r| r.translate(-x, -y));
        let part = Partial {
            layer,
            source: Frame { block, ..self },
        };
        Plan::calculate(channel, &part.frame())?;
        Ok(Some(part))
    }
}
