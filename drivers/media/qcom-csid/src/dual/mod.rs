//! Paired IPP routing for two TFE decoders.
//!
//! Linux `cam_tfe_hw_mgr.c` starts the right split first, reads SOF
//! timestamps from the left, and stops the left split first. Both
//! devices receive the same CSI packets. Each emits its own cropped
//! pixel region. Extra border pixels are for downstream processing and
//! must be excluded from the final writeback geometry.
//!
//! Construct [Controller] with two register windows in left, right order.
//! Both must have an IPP path. Set up the sensor link and arm both TFE
//! write buses before [Controller::start]. Serialize both physical IRQs
//! onto the same handle. Drain that handle before halt, resume or reset.
//! A fatal error on either receiver or IPP path disables both. Keep
//! downstream mappings pinned and quiesce the producer before [Controller::stop].
//! After an interrupted transition, stop both and restart.
//!
//! An additional independent RDI uses [crate::Controller] and a route
//! with one startup frame skipped. The paired owner reserves two
//! dedicated IPP receivers and never configures another writer.

mod ctrl;
mod irq;
#[cfg(kani)]
mod proofs;
use crate::{Config, Crop, Invalid, Mode, Output, Path, Result, Route};
use csi2::PacketId;
pub use ctrl::Controller;
pub use irq::{Irq, IrqHandle};

/// Source coordinates for two overlapping decoder crops. All units are
/// samples. Each crop must remain inside the original active rectangle.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct Split {
    /// Inclusive origin and total active image dimensions.
    pub crop: Crop,
    /// Output samples assigned to the left side before any border.
    pub left: u16,
    /// Additional input samples for each stripe. The left stripe extends
    /// to the right by `border[0]`, the right extends left by `border[1]`.
    pub border: [u16; 2],
}
impl Split {
    /// Validate nonempty stripes and derive both inclusive-coordinate
    /// IPP regions without losing or duplicating active output samples.
    pub fn crops(self) -> Result<[Crop; 2]> {
        self.crop.words()?;
        let w = self.crop.width;
        let x = self.left;
        let [a, b] = self.border;
        if x == 0 || x >= w || a > w - x || b > x {
            return Err(Invalid::Crop.into());
        }
        let left = Crop {
            width: x + a,
            ..self.crop
        };
        let right = Crop {
            left: self.crop.left + (x - b),
            width: w - x + b,
            ..self.crop
        };
        Ok([left, right])
    }

    /// Generate both pixel routes for one unrouted receiver definition.
    /// Clocks, PHY selection, revision checks and diagnostics come from
    /// `source`. Use one common virtual channel and data type.
    pub fn routes(self, source: &Config, packet: PacketId) -> Result<[Config; 2]> {
        if source.routes.iter().any(Option::is_some) {
            return Err(Invalid::Pair.into());
        }
        let [l, r] = self.crops()?;
        let path = |crop, mode| {
            source.route(
                Path::Ipp,
                Route::new(
                    packet,
                    Output::Pixels {
                        crop: Some(crop),
                        mode,
                    },
                ),
            )
        };
        let cfg = [path(l, Mode::Master), path(r, Mode::Slave)];
        for c in &cfg {
            c.plan()?;
        }
        Ok(cfg)
    }
}
