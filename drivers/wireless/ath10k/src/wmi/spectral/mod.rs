//! On-channel spectral measurements and DFS notifications.
//!
//! linux: ath10k/spectral.c, wmi.h and wmi-tlv.c. The WCN3990 path
//! uses the normal spectral mode, one byte per bin and no prefix or
//! suffix in the FFT array. Regulatory channel selection stays with
//! the host. The driver never retunes to a user-specified frequency.
mod report;
use super::{
    PARAM, checked_vdev,
    ids::{cmd, tag},
    single,
};
use crate::{Result, error::STATE};
pub use report::{Batch, Dfs, Entry, Fft, Reason, Report};

hw::flags! {
    /// Independent spectral controls.
    pub struct Options(u8){
        /// Prioritize spectral measurements.
        PRIORITY=0,"WMI_SPECTRAL_PRIORITY";
        /// Enable gain control.
        GAIN=1,"WMI_SPECTRAL_GC_ENA";
        /// Restart after gain changes.
        RESTART=2,"WMI_SPECTRAL_RESTART_ENA";
        /// Wide-band report mode.
        WIDE=3,"WMI_SPECTRAL_WB_RPT_MODE";
        /// RSSI threshold reporting.
        RSSI=4,"WMI_SPECTRAL_RSSI_RPT_MODE";
        /// Logarithmic power.
        LOG=5,"WMI_SPECTRAL_PWR_FORMAT";
        /// Apply dBm adjustment.
        ADJUST=6,"WMI_SPECTRAL_DBM_ADJ";
    }
}
/// On-channel FFT measurement setup.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct Config {
    /// Number of captures. Zero requests background measurements.
    pub count: u8,
    /// Firmware measurement period.
    pub period: u16,
    /// 64, 128 or 256 bins. A measurement on an 80 MHz channel
    /// requires at least 128.
    pub bins: u16,
    /// Control flags.
    pub options: Options,
    /// Reference noise floor in dBm.
    pub noise: i8,
    /// Initial delay.
    pub delay: u16,
    /// Narrow-band tone threshold.
    pub tone: u8,
    /// Strong-bin threshold.
    pub strong: u8,
    /// RSSI threshold.
    pub threshold: i8,
    /// Receive chain mask.
    pub chains: u8,
}
impl Config {
    /// linux: WMI_SPECTRAL_*_DEFAULT and ath10k_spectral_scan_config.
    pub const LINUX: Self = Self {
        count: 0,
        period: 35,
        bins: 64,
        options: Options::PRIORITY.with(Options::GAIN).with(Options::ADJUST),
        noise: -96,
        delay: 80,
        tone: 12,
        strong: 8,
        threshold: -16,
        chains: 1,
    };
    /// Configure then trigger. The first operation always clears any
    /// previous scan. The last two can retrigger an existing setup.
    #[must_use]
    pub const fn sequence(self) -> [Operation; 4] {
        [
            Operation::Disable,
            Operation::Configure(self),
            Operation::Arm,
            Operation::Trigger,
        ]
    }
    fn encode(self, out: &mut [u8], vdev: u32) -> Result<usize> {
        if !matches!(self.bins, 64 | 128 | 256)
            || self.period == 0
            || self.chains == 0
            || self.chains & !7 != 0
            || self.options.0 & 0x80 != 0
        {
            return Err(PARAM);
        }
        let bit = |v| u32::from(self.options.contains(v));
        single(
            out,
            cmd::SPECTRAL_SCAN_CONF,
            tag::VDEV_SPECTRAL_CONFIGURE_CMD,
            &[
                vdev,
                u32::from(self.count),
                u32::from(self.period),
                bit(Options::PRIORITY),
                self.bins.ilog2() + 1,
                bit(Options::GAIN),
                bit(Options::RESTART),
                i32::from(self.noise).cast_unsigned(),
                u32::from(self.delay),
                u32::from(self.tone),
                u32::from(self.strong),
                bit(Options::WIDE),
                bit(Options::RSSI),
                u32::from(self.threshold.cast_unsigned()),
                bit(Options::LOG),
                2,
                1,
                bit(Options::ADJUST),
                u32::from(self.chains),
            ],
        )
    }
}
/// One spectral command in [`Config::sequence`].
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum Operation {
    /// Clear trigger and disable. Releases the selected interface.
    Disable,
    /// Set the measurement parameters.
    Configure(Config),
    /// Clear trigger and enable.
    Arm,
    /// Start the measurement.
    Trigger,
}
/// Host-side ownership of the selected interface. An active reservation
/// survives the end of a finite measurement until explicitly disabled.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum Stage {
    /// Configured, disabled.
    Configured,
    /// Armed, trigger clear.
    Armed,
    /// Trigger sent.
    Triggered,
}
impl Operation {
    /// Encode the WMI-TLV command for one interface.
    pub fn encode(self, out: &mut [u8], id: u8) -> Result<usize> {
        let vdev = checked_vdev(id)?;
        let (trigger, enable) = match self {
            Self::Configure(cfg) => return cfg.encode(out, vdev),
            Self::Disable => (2, 2),
            Self::Arm => (2, 1),
            Self::Trigger => (1, 1),
        };
        single(
            out,
            cmd::SPECTRAL_SCAN_ENABLE,
            tag::VDEV_SPECTRAL_ENABLE_CMD,
            &[vdev, trigger, enable],
        )
    }
    pub(super) fn transition(
        self,
        id: u8,
        current: Option<(u8, Stage)>,
    ) -> Result<Option<(u8, Stage)>> {
        if current.is_some_and(|(i, _)| i != id) {
            return Err(STATE);
        }
        let stage = match (self, current.map(|(_, stage)| stage)) {
            (Self::Disable, _) => return Ok(None),
            (Self::Configure(_), None | Some(Stage::Configured)) => Stage::Configured,
            (Self::Arm, Some(_)) => Stage::Armed,
            (Self::Trigger, Some(Stage::Armed)) => Stage::Triggered,
            _ => return Err(STATE),
        };
        Ok(Some((id, stage)))
    }
}
