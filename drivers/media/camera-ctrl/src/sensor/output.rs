//! Delivered image geometry and simultaneous packet streams.
//!
//! Linux zumapro-ispfe.c, ispfe_link_up and ispfe_combo_up. The
//! receiver may see margins outside the active array, a separate RAW10
//! virtual channel and embedded data on the primary virtual channel.
//!
//! linux: frame_desc_prev, frame_desc_vid, frame_desc_cus1 and
//! frame_desc_cus2 in imx858mipiraw_Sensor.c. The caller supplies the
//! channel assignments and confirms the selected table emits these
//! packet types. The owner never chooses an optical crop or VC mapping.
use super::{Chip, Mode, Sensor};
use crate::{Invalid, Result, Unsupported};
use csi2::{
    DataType, Raw,
    frame::{Layout, Multiplex},
};

/// Second packet stream accompanying IMX858 RAW10.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum Imx858Output {
    /// Same-sized short integration on another virtual channel.
    Short {
        /// Virtual channel programmed for the short exposure.
        vc: u8,
    },
    /// Phase pixels, full width and one quarter of active rows.
    PhaseRows,
    /// Phase pixels, half width and half height.
    PhaseGrid,
}

impl Mode {
    /// Validate the complete packet budget at minimum frame length.
    /// The first layout must deliver at least the active image, at the
    /// configured depth. Supply its full dimensions including transmitted
    /// margins. Supply each additional RAW or opaque stream separately.
    ///
    /// The result can be routed directly to packet filters. This checks
    /// wire geometry and capacity only. The caller verifies the selected
    /// table emits exactly these packets, establishes the active crop and
    /// budgets additional PHY timing. For a known two-exposure readout
    /// prefer [Sensor::imx858_outputs] to check both active control banks.
    pub fn outputs<const N: usize>(self, chip: Chip, streams: [Layout; N]) -> Result<Multiplex<N>> {
        self.validate(chip)?;
        let primary = streams.first().ok_or(Invalid::Mode)?;
        if !self.covers(*primary)
            || streams.iter().skip(1).any(|s| {
                s.id.dt()
                    .raw()
                    .is_some_and(|r| r.pixels(s.word_count).is_none())
            })
        {
            return Err(Invalid::Mode.into());
        }
        let plan = Multiplex::new(streams).map_err(|_| Invalid::Mode)?;
        let cycles = u64::from(self.line_clocks) * u64::from(self.minimum_frame);
        if plan
            .payload_rate(self.clock_hz, cycles)
            .is_none_or(|n| n > self.link.bits_per_second())
        {
            return Err(Invalid::Mode.into());
        }
        Ok(plan)
    }

    /// Preflight both streams and their complete packet budget including
    /// line markers if enabled. Phase pixels share the primary channel's
    /// frame markers and use type 0x30 with RAW10 sample packing.
    pub fn imx858_outputs(
        self,
        vc: u8,
        extra: Imx858Output,
        markers: bool,
    ) -> Result<Multiplex<2>> {
        if self.depth != Raw::Bits10 {
            return Err(Invalid::Mode.into());
        }
        let primary = self.layout(vc, markers)?;
        let secondary = match extra {
            Imx858Output::Short { vc: short } => {
                if self.height > self.minimum_frame / 2 {
                    return Err(Invalid::Mode.into());
                }
                self.layout(short, markers)?
            }
            Imx858Output::PhaseRows | Imx858Output::PhaseGrid => {
                let (x, y) = if extra == Imx858Output::PhaseRows {
                    (1, 4)
                } else {
                    (2, 2)
                };
                if !self.width.is_multiple_of(x) || !self.height.is_multiple_of(y) {
                    return Err(Invalid::Mode.into());
                }
                let id = primary
                    .id
                    .with_type(DataType::user(0).ok_or(Invalid::Mode)?);
                let bytes = Raw::Bits10
                    .word_count(u32::from(self.width / x))
                    .ok_or(Invalid::Mode)?;
                Layout {
                    id,
                    rows: self.height / y,
                    word_count: bytes,
                    markers: false,
                    ..primary
                }
            }
        };
        self.outputs(Chip::Imx858, [primary, secondary])
    }
}

impl Sensor {
    /// Derive both receiver layouts for an installed IMX858 mode and
    /// ensure the readout selection matches the active exposure banks.
    /// The caller confirms phase-pixel geometry from the mode table.
    pub fn imx858_outputs(
        &self,
        vc: u8,
        extra: Imx858Output,
        markers: bool,
    ) -> Result<Multiplex<2>> {
        self.device.usable()?;
        if self.chip != Chip::Imx858 {
            return Err(Unsupported::Control.into());
        }
        let mode = self.mode().ok_or(Invalid::State)?;
        let applied = self.applied().ok_or(Invalid::State)?;
        if matches!(extra, Imx858Output::Short { .. }) != applied.staggered() {
            return Err(Invalid::Mode.into());
        }
        mode.imx858_outputs(vc, extra, markers)
    }
}
