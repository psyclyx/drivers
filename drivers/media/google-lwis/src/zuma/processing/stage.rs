//! The event contract of one caller-programmed frame.
//!
//! linux: `isp_fe.h`, `gse.h` and `gtnr_{align,merge}.h` publish
//! per-device bit positions. The one-shot completion policy is local
//! to this driver. Configure the selected paths to signal every required
//! end marker once before issuing another frame.

use super::super::map::{Pdma, Queue, Region};
use crate::{Bank, Invalid, Result};

hw::flags! {
    /// Required LMP Bayer results in addition to the frame ends.
    pub struct Bayer(u32) {
        /// Primary contrast autofocus result.
        CDAF_PRIMARY=4,"CDAF_PRIMARY";
        /// Contrast autofocus windows.
        CDAF_WINDOWS=5,"CDAF_WINDOWS";
        /// Exposure statistics before lens shading.
        PRE_LSC_AE_STATS=6,"PRE_LSC_AE_STATS";
        /// White balance statistics.
        AWB_STATS=7,"AWB_STATS";
        /// Lens shading statistics.
        LSC_STATS=8,"LSC_STATS";
        /// Flicker measurement.
        FLICKER_STATS=9,"FLICKER_STATS";
        /// First histogram.
        HISTOGRAM0=10,"HISTOGRAM0";
        /// Second histogram.
        HISTOGRAM1=11,"HISTOGRAM1";
        /// Third histogram.
        HISTOGRAM2=12,"HISTOGRAM2";
        /// Exposure statistics after lens shading.
        POST_LSC_AE_STATS=13,"POST_LSC_AE_STATS";
        /// Motion metering result.
        MOTION_METERING=14,"MOTION_METERING";
        /// First Bayer writeback.
        BAYER0_WDMA=15,"BAYER0_WDMA";
        /// Second Bayer writeback.
        BAYER1_WDMA=16,"BAYER1_WDMA";
        /// Linear RGB output.
        LINEAR_RGB_OUTPUT=17,"LINEAR_RGB_OUTPUT";
        /// First machine-learning output.
        ML_OUTPUT0=18,"ML_OUTPUT0";
        /// Second machine-learning output.
        ML_OUTPUT1=19,"ML_OUTPUT1";
        /// Third machine-learning output.
        ML_OUTPUT2=20,"ML_OUTPUT2";
        /// Temporal pyramid output.
        TNR_PYRAMID=21,"TNR_PYRAMID";
        /// First merge input.
        MERGE1=22,"MERGE1";
        /// Second merge input.
        MERGE2=23,"MERGE2";
        /// Third merge input.
        MERGE3=24,"MERGE3";
        /// Fourth merge input.
        MERGE4=25,"MERGE4";
        /// Fifth merge input.
        MERGE5=26,"MERGE5";
        /// Sixth merge input.
        MERGE6=27,"MERGE6";
    }
}

hw::flags! {
    /// Required GSE results in addition to ALL_FRAME_DONE.
    pub struct Scale(u32) {
        /// Image core.
        CORE=0,"CORE_FINISH";
        /// First scaler.
        SCALER0=1,"SCALER0_FINISH";
        /// Second scaler.
        SCALER1=2,"SCALER1_FINISH";
        /// RAISR enhancement.
        RAISR=3,"RAISR_FINISH";
        /// First writeback channel.
        WDMA0=4,"WDMA0_FINISH";
        /// Second writeback channel.
        WDMA1=5,"WDMA1_FINISH";
    }
}

hw::flags! {
    /// Required GTNR alignment indications.
    pub struct Alignment(u32) {
        /// MSA frame completion.
        MSA=0,"MSA_FRAME_DONE";
        /// NM frame completion.
        NM=1,"NM_FRAME_DONE";
        /// Frame-rate optimization completion.
        FRO=2,"FRO_DONE";
    }
}

/// Controller and LMP context. Packet DMA can use an independent index.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct Front {
    /// Front-end aperture.
    pub core: Region,
    /// One context among five Bayer or four phase-detection contexts.
    pub context: u8,
    /// Optional PDMA program with a terminal IRQ command.
    pub command: Option<Pdma>,
    /// Include the shared diagnostic bank. Only one owner may do so.
    pub diagnostics: bool,
    /// Require the end-of-batch marker in addition to end of frame.
    pub batch: bool,
}

/// Hardware and completion agreement for one processing worker.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum Stage {
    /// Front-end Bayer frame and selected statistics or surfaces.
    Bayer {
        /// Frame controller, metrics and optional command context.
        front: Front,
        /// Every requested output adds a mandatory completion.
        outputs: Bayer,
    },
    /// Phase-detection statistics and focus result.
    Phase(Front),
    /// Google scaling engine.
    Gse {
        /// Register aperture.
        core: Region,
        /// Required stage and output completions.
        outputs: Scale,
        /// The frame also reads a PDMA packet ending in a terminal IRQ command.
        command: bool,
    },
    /// Temporal alignment.
    Align {
        /// Register aperture.
        core: Region,
        /// Expected engine and frame completions.
        outputs: Alignment,
    },
    /// Temporal merge.
    Merge {
        /// Register aperture.
        core: Region,
        /// The frame also requires a C-loader end indication.
        loader: bool,
    },
}

/// Space sufficient for any supported worker's bank table.
pub const MAX: usize = 7;

impl Stage {
    /// Number of exclusive regular interrupt banks for this stage.
    #[must_use]
    pub const fn count(self) -> usize {
        match self {
            Self::Bayer { front, .. } | Self::Phase(front) => {
                2 + 3 * (front.command.is_some() as usize) + front.diagnostics as usize
            }
            Self::Gse { .. } => 7,
            Self::Align { .. } | Self::Merge { .. } => 3,
        }
    }

    /// Whether this stage requires one bound command packet.
    #[must_use]
    pub const fn command(self) -> bool {
        match self {
            Self::Bayer { front, .. } | Self::Phase(front) => front.command.is_some(),
            Self::Gse { command, .. } => command,
            Self::Merge { loader, .. } => loader,
            Self::Align { .. } => false,
        }
    }

    /// True when the published events allow explicit abort or flush
    /// acknowledgements. Other stages require an external reset.
    #[must_use]
    pub const fn can_abort(self) -> bool {
        matches!(self, Self::Bayer { .. } | Self::Phase(_) | Self::Gse { .. })
    }

    /// Fill a controller's complete bank table. Front-end bank order
    /// is FC, LMP, optional three PDMA banks and optional LMP debug.
    /// Other stages use their native group order.
    pub fn banks<'a>(self, out: &'a mut [Bank<'static>]) -> Result<&'a mut [Bank<'static>]> {
        let banks = out.get_mut(..self.count()).ok_or(Invalid::Storage)?;
        match self {
            Self::Bayer { front, .. } | Self::Phase(front) => {
                let pair = if let Self::Bayer { outputs, .. } = self {
                    if outputs.0 & !0x0fff_fff0 != 0 {
                        return Err(Invalid::Pipeline.into());
                    }
                    front.core.bayer(front.context)?
                } else {
                    front.core.phase(front.context)?
                };
                banks[..2].copy_from_slice(&pair);
                if let Some(p) = front.command {
                    banks[2..5].copy_from_slice(&p.banks()?);
                }
                if front.diagnostics {
                    banks[self.count() - 1] = front.core.debug()?;
                }
            }
            Self::Gse { core, outputs, .. } => {
                if outputs.0 & !0x3f != 0 {
                    return Err(Invalid::Pipeline.into());
                }
                banks.copy_from_slice(&core.gse()?);
            }
            Self::Align { core, outputs } => {
                if outputs.0 & !7 != 0 || outputs.is_empty() {
                    return Err(Invalid::Pipeline.into());
                }
                banks.copy_from_slice(&core.align()?);
            }
            Self::Merge { core, .. } => banks.copy_from_slice(&core.queue(Queue::Merge)?),
        }
        Ok(banks)
    }
}
