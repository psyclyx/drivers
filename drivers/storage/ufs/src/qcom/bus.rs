//! Linux `drivers/scsi/ufs/ufs-qcom.c` maps negotiated link modes
//! to named bandwidth vectors. Routes and rates are platform data.
use crate::{Invalid, Result, platform::Series, wire::uic::PaLayerAttr};
use interconnect::{Bandwidth, Table};

/// A discrete bandwidth row. Sort first by kind, then HS series
/// (when present), gear and lane count. Each row must match exactly.
#[derive(Debug, Clone, Copy, PartialEq, Eq, PartialOrd, Ord)]
pub enum Speed {
    /// MIN for an uninitialized power mode.
    Min,
    /// PWM_Gx_Ly.
    Pwm {
        /// Maximum gear in use.
        gear: u32,
        /// Maximum active lanes in either direction.
        lanes: u32,
    },
    /// HS_Rz_Gx_Ly.
    Hs {
        /// High-speed rate series.
        series: Series,
        /// Maximum gear in use.
        gear: u32,
        /// Maximum active lanes in either direction.
        lanes: u32,
    },
    /// MAX for a caller's initial vote before host register access, or
    /// for a deliberate maximum bandwidth override.
    Max,
}

impl Speed {
    /// Resolve both directions, including PWM defaults during startup.
    /// linux: `ufs_qcom_get_speed_mode`.
    #[must_use]
    pub fn from_mode(p: PaLayerAttr) -> Self {
        let gear = p.gear_rx.max(p.gear_tx).max(1);
        let lanes = p.lane_rx.max(p.lane_tx).max(1);
        if p.pwr_rx == 0 && p.pwr_tx == 0 {
            Self::Min
        } else if p.any_fast() {
            let series = if p.hs_rate == Series::B as u32 {
                Series::B
            } else {
                Series::A
            };
            Self::Hs {
                series,
                gear,
                lanes,
            }
        } else {
            Self::Pwm { gear, lanes }
        }
    }
}

/// Resolve [`super::Action::Bandwidth`] into host-to-memory and
/// CPU-to-host requests, in that order. Missing modes fail before I/O.
/// Submit the pair together via [`interconnect::Path`]. `None` always
/// withdraws both requests. A live `Min` row may retain a nonzero floor.
/// linux: `ufs_qcom_get_ib_ab` and `ufs_qcom_set_bus_vote`.
pub fn bandwidth(table: Table<'_, Speed, 2>, mode: Option<PaLayerAttr>) -> Result<[Bandwidth; 2]> {
    match mode {
        None => Ok([Bandwidth::ZERO; 2]),
        Some(p) => table
            .exact(Speed::from_mode(p))
            .ok_or_else(|| Invalid::Bandwidth.into()),
    }
}
