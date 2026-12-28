//! Runtime controls and firmware reports.
//! linux: synaptics_touchcom_core_dev.h dynamic_tcm_config_id,
//! syna_tcm2.c syna_set_gesture_type, syna_dev_restore_feature_setting,
//! syna_notify_fw_status. Values and units depend on firmware.
use crate::{Controller, Endpoint, Event, Fault, Result, Setting};
use hw::{Diag, Sleep};

/// Documented dynamic parameters. Use [`Setting::Value`] to write a
/// value and [`Controller::parameter`] to read it back.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
#[repr(u8)]
pub enum Field {
    /// Disable automatic doze.
    DisableDoze = 1,
    /// Disable noise mitigation.
    DisableNoise = 2,
    /// Disable frequency shifting.
    DisableShift = 3,
    /// Select a frequency index.
    Frequency = 4,
    /// Disable horizontal sync.
    DisableHsync = 5,
    /// Automatic rezero on deep sleep exit.
    Rezero = 6,
    /// Connected to a charger.
    Charging = 7,
    /// Disable baseline relaxation.
    DisableRelaxation = 8,
    /// Low power wake gestures.
    Gestures = 9,
    /// Grip suppression.
    Grip = 0x0b,
    /// Thick glove mode.
    ThickGlove = 0x0c,
    /// Glove mode.
    Glove = 0x0d,
    /// Face detection.
    Face = 0x0e,
    /// Inhibit active gesture.
    InhibitGesture = 0x0f,
    /// Disable proximity.
    DisableProximity = 0x10,
    /// Contacts from the host or the firmware, see
    /// [`crate::gesture::Processing`]. S3910 only.
    Processing = 0x11,
    /// Single-tap position jitter.
    TapJitter = 0xc2,
    /// Single-tap maximum contact size.
    TapSize = 0xc3,
    /// Single-tap minimum frames.
    TapMin = 0xc5,
    /// Single-tap maximum frames.
    TapMax = 0xc6,
    /// Single-tap left boundary.
    TapMinX = 0xc7,
    /// Single-tap right boundary.
    TapMaxX = 0xc8,
    /// Single-tap top boundary.
    TapMinY = 0xc9,
    /// Single-tap bottom boundary.
    TapMaxY = 0xca,
    /// High sensitivity.
    Sensitivity = 0xcb,
    /// Fixed sensing frequency. S3910 only.
    Hopping = 0xd2,
    /// Fingerprint presses, see [`crate::gesture::fingerprint`]. S3910 only.
    TouchHold = 0xd4,
    /// Long-press left boundary.
    HoldMinX = 0xd7,
    /// Long-press right boundary.
    HoldMaxX = 0xd8,
    /// Long-press top boundary.
    HoldMinY = 0xd9,
    /// Long-press bottom boundary.
    HoldMaxY = 0xda,
    /// Long-press minimum frames.
    HoldMin = 0xdb,
    /// Long-press position jitter.
    HoldJitter = 0xdc,
    /// Long-press maximum contact size.
    HoldSize = 0xdd,
    /// Long-press outer left boundary.
    MarginMinX = 0xde,
    /// Long-press outer right boundary.
    MarginMaxX = 0xdf,
    /// Long-press outer top boundary.
    MarginMinY = 0xe0,
    /// Long-press outer bottom boundary.
    MarginMaxY = 0xe1,
    /// First monitored transmitter.
    MonitorMinTx = 0xe2,
    /// Last monitored transmitter.
    MonitorMaxTx = 0xe3,
    /// First monitored receiver.
    MonitorMinRx = 0xe4,
    /// Last monitored receiver.
    MonitorMaxRx = 0xe5,
    /// Report rate selector.
    Rate = 0xe6,
    /// Minimum touched nodes.
    HoldNodes = 0xe7,
    /// Long-press motion boundary.
    HoldMotion = 0xe8,
    /// Force doze.
    ForceDoze = 0xf0,
    /// Heatmap compression threshold.
    Compression = 0xf1,
    /// Current scan mode.
    Scan = 0xf2,
    /// Palm rejection.
    Palm = 0xf3,
    /// Continuous report.
    Continuous = 0xf5,
    /// Grip delta threshold.
    GripDelta = 0xf6,
    /// Grip border threshold.
    GripBorder = 0xf7,
    /// On-device coordinate filter.
    CoordinateFilter = 0xf8,
    /// Combined heatmap selector.
    Heatmap = 0xfc,
    /// Low temperature mode. S3910 only.
    LowTemperature = 0xfd,
    /// Single tap, long press or both. The S3910 uses the bits
    /// [`crate::gesture::DOUBLE_TAP`] and [`crate::gesture::SINGLE_TAP`].
    GestureType = 0xfe,
}

/// Active scan policy. Deep sleep uses the sleep command instead.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
#[repr(u8)]
pub enum Scan {
    /// Normal, idle.
    NormalIdle = 0,
    /// Normal, active.
    NormalActive = 1,
    /// Low-power gestures, idle.
    GestureIdle = 2,
    /// Low-power gestures, active.
    GestureActive = 3,
}
impl Scan {
    /// Ordered writes for a requested scan policy.
    pub const fn settings(self) -> [Setting; 3] {
        let active = matches!(self, Self::NormalActive | Self::GestureActive);
        [
            Setting::Gestures(matches!(self, Self::GestureIdle | Self::GestureActive)),
            Setting::Value(Field::DisableDoze, active as u16),
            Setting::Value(Field::ForceDoze, !active as u16),
        ]
    }
}
/// Google wake gesture selection.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
#[repr(u8)]
pub enum Wake {
    /// Single tap.
    Tap = 1,
    /// Long press.
    Hold = 2,
    /// Either.
    Both = 3,
}
impl Wake {
    /// Enter low power gesture sensing with coordinate-only reporting.
    pub const fn settings(self) -> [Setting; 3] {
        [
            Setting::Gestures(true),
            Setting::Value(Field::GestureType, self as u16),
            Setting::Value(Field::Heatmap, 1),
        ]
    }
    /// Leave gesture mode and return to combined reports.
    pub const DISABLE: [Setting; 2] = [Setting::Gestures(false), Setting::Value(Field::Heatmap, 4)];
}

/// Firmware reports enabled or disabled with a single command.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
#[repr(u8)]
pub enum Report {
    /// Contact coordinates.
    Touch = 0x11,
    /// Mutual and self delta.
    Delta = 0x12,
    /// Raw sensor data.
    Raw = 0x13,
    /// Baseline sensor data.
    Baseline = 0x14,
    /// Sensor frame for host processing. S3910 only.
    Frame = 0x23,
    /// Firmware log. S3910 only.
    Log = 0x9f,
    /// Firmware status change.
    Status = 0xc2,
    /// Compressed heatmap.
    Heatmap = 0xc3,
    /// Touch plus heatmap.
    Combined = 0xc5,
}
hw::flags! {
    /// Google custom firmware status, including reserved bits.
    pub struct Status(u16){
        /// Moisture detected.
        MOISTURE=0,"moisture";
        /// Active noise state.
        NOISE=1,"noise";
        /// Frequency hopping.
        HOPPING=2,"hopping";
        /// Grip suppression.
        GRIP=3,"grip";
        /// Palm rejection.
        PALM=4,"palm";
        /// Fast relaxation.
        FAST=5,"fast";
    }
}
impl Event<'_> {
    /// Decode a complete firmware status report. Preserve unknown
    /// reports for other consumers of [`Event::Other`].
    pub fn status(&self) -> Result<Option<Status>> {
        let Self::Other(0xc2, data) = self else {
            return Ok(None);
        };
        let value = data.first_chunk::<2>().ok_or(Fault::Report)?;
        Ok(Some(Status(u16::from_le_bytes(*value))))
    }
}

impl<E> Controller<E> {
    /// Read one dynamic parameter.
    pub async fn parameter<B: ?Sized, H: Sleep + Diag + ?Sized>(
        &mut self,
        b: &mut B,
        h: &H,
        buf: &mut [u8],
        field: Field,
    ) -> Result<u16>
    where
        E: Endpoint<B>,
    {
        if self.change(b, h, buf, 0x23, &[field as u8]).await? < 2 {
            return Err(Fault::Packet.into());
        }
        Ok(u16::from_le_bytes([buf[0], buf[1]]))
    }
    /// Restore an ordered set of active parameters. Quiesce the report
    /// worker for the whole batch. An interrupted batch may be partial.
    pub async fn restore<B: ?Sized, H: Sleep + Diag + ?Sized>(
        &mut self,
        b: &mut B,
        h: &H,
        buf: &mut [u8],
        settings: &[Setting],
    ) -> Result<()>
    where
        E: Endpoint<B>,
    {
        if self.state() != crate::State::Running {
            return Err(crate::Invalid::State.into());
        }
        for &setting in settings {
            self.configure(b, h, buf, setting).await?;
        }
        Ok(())
    }
    /// Request or stop an asynchronous report.
    pub async fn reporting<B: ?Sized, H: Sleep + Diag + ?Sized>(
        &mut self,
        b: &mut B,
        h: &H,
        buf: &mut [u8],
        report: Report,
        enable: bool,
    ) -> Result<()>
    where
        E: Endpoint<B>,
    {
        self.change(b, h, buf, if enable { 5 } else { 6 }, &[report as u8])
            .await?;
        Ok(())
    }
}
