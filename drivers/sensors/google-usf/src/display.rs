//! Display telemetry for sensor timing and light compensation.
//! Panel identity, calibration and any leakage model are host inputs.
use crate::Binary32;
use flatbuffers::{Builder, Field as F, Offset};
/// Backlight state.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
#[repr(u8)]
pub enum DisplayState {
    /// Display off.
    Off = 0,
    /// Normal scanout.
    On = 1,
    /// Low-power scanout.
    Doze = 2,
    /// High brightness.
    High = 3,
    /// Local high brightness.
    Local = 4,
}

/// DisplayInfo event sent by the host.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct DisplayInfo {
    /// Panel brightness register value.
    pub brightness: u32,
    /// Backlight state.
    pub state: DisplayState,
    /// Current refresh rate.
    pub refresh_hz: u32,
    /// Display index.
    pub display: u8,
    /// Estimated display light reaching the sensor.
    pub leakage: Binary32,
    /// Weighted mean histogram bin.
    pub luma: Binary32,
    /// Panel operation rate.
    pub operation_hz: u32,
    /// Secondary tearing effect rate.
    pub te2_hz: u32,
}

impl DisplayInfo {
    pub(crate) fn build(self, b: &mut Builder<'_>) -> flatbuffers::Result<Offset> {
        let word = |v| F::U32(v).when(v != 0);
        let byte = |v| F::U8(v).when(v != 0);
        b.table(&[
            word(self.brightness),
            byte(self.state as u8),
            word(self.refresh_hz),
            byte(self.display),
            word(self.leakage.to_bits()),
            word(self.luma.to_bits()),
            word(self.operation_hz),
            word(self.te2_hz),
        ])
    }
}
