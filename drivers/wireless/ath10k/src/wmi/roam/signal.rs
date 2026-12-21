//! Roam scan RSSI and independent signal monitoring.
//! linux: wmi_unified_roam_tlv.c send_set_rssi_monitoring_cmd_tlv and
//! send_roam_scan_offload_rssi_thresh_cmd_tlv.
use super::{ByteSource, Command, MacAddr, Message, PARAM, PROTOCOL, Result, cmd, single, tag};
use crate::wmi::{event::vdev, mac};
fn signal(value: i8) -> u32 {
    i32::from(value).cast_unsigned()
}

/// A threshold, linear multiplier and magnitude limit.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct Adjustment {
    /// Signal level in target units.
    pub level: i8,
    /// Scale factor.
    pub slope: u8,
    /// Limit on the adjustment.
    pub maximum: u8,
}
/// Scan triggers. Supply values in firmware units. The target reports
/// [`crate::wmi::Feature::Dbm`] when it expects absolute dBm in place
/// of offsets from the firmware noise floor.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct Threshold {
    /// Low signal trigger.
    pub low: i8,
    /// Difference between RSSI interrupts.
    pub difference: u8,
    /// Maximum high signal scans.
    pub high_count: u8,
    /// High signal change in dB.
    pub high_delta: u8,
    /// Upper bound for high signal scans.
    pub high_limit: i8,
    /// Offset from the 2.4 GHz threshold.
    pub offset_5g: i8,
    /// Linear 5 GHz boost and penalty.
    pub adjustments: [Adjustment; 2],
    /// Good signal threshold.
    pub good: i8,
    /// Early stop minimum and maximum.
    pub early: [i8; 2],
    /// Dense environment offset, minimum AP count, current state and traffic threshold.
    pub dense: (i8, u8, bool, u32),
    /// Bad signal threshold, background client bitmap and low-band adjustment.
    pub background: (i8, u32, i8),
    /// Data trigger mask, threshold and inactivity in milliseconds.
    pub data: (u8, i8, u32),
}
impl Threshold {
    pub(super) fn encode(self, out: &mut [u8], id: u32) -> Result<usize> {
        if self.early[0] > self.early[1] || self.data.0 > 3 {
            return Err(PARAM);
        }
        let mut w = Command::new(out, cmd::ROAM_SCAN_RSSI_THRESHOLD)?;
        let [add, sub] = self.adjustments;
        w.words(
            tag::ROAM_SCAN_RSSI_THRESHOLD,
            &[
                id,
                signal(self.low),
                u32::from(self.difference),
                u32::from(self.high_count),
                u32::from(self.high_delta),
                signal(self.high_limit),
                signal(self.offset_5g),
                0,
                0,
                0,
            ],
        )?;
        let (offset, count, active, traffic) = self.dense;
        let (bad, clients, adjust) = self.background;
        let (mask, data, idle) = self.data;
        for (number, values) in [
            (
                tag::ROAM_SCAN_EXTENDED_THRESHOLD_PARAM,
                &[
                    signal(add.level),
                    signal(sub.level),
                    1,
                    u32::from(add.slope),
                    1,
                    u32::from(sub.slope),
                    u32::from(add.maximum),
                    u32::from(sub.maximum),
                    signal(self.good),
                ][..],
            ),
            (
                tag::ROAM_EARLYSTOP_RSSI_THRES_PARAM,
                &self.early.map(signal),
            ),
            (
                tag::ROAM_DENSE_THRES_PARAM,
                &[signal(offset), u32::from(count), u32::from(active), traffic],
            ),
            (
                tag::ROAM_BG_SCAN_ROAMING_PARAM,
                &[signal(bad), clients, signal(adjust), u32::from(adjust != 0)],
            ),
            (
                tag::ROAM_DATA_RSSI_ROAMING_PARAM,
                &[u32::from(mask), signal(data), idle],
            ),
        ] {
            w.array(4 + 4 * values.len())?.words(number, values)?;
        }
        Ok(w.finish())
    }
}
/// Up to three low and three high RSSI crossings. Empty slices stop
/// monitoring. Configure thresholds in the same units as [`Threshold`].
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct Monitor<'a> {
    /// Host token echoed by the target.
    pub token: u32,
    /// Strictly decreasing low levels.
    pub low: &'a [i8],
    /// Strictly increasing high levels.
    pub high: &'a [i8],
    /// Hysteresis in dB for low and high thresholds.
    pub hysteresis: [u8; 2],
    /// Minimum firmware report interval.
    pub interval: u32,
    /// Maximum number of reports.
    pub count: u32,
}
impl Monitor<'_> {
    pub(crate) fn words(self, id: u32) -> Result<[u32; 13]> {
        if self.low.len() > 3
            || self.high.len() > 3
            || self.low.windows(2).any(|v| v[0] <= v[1])
            || self.high.windows(2).any(|v| v[0] >= v[1])
            || matches!((self.low.first(),self.high.first()),(Some(lo),Some(hi)) if lo>=hi)
        {
            return Err(PARAM);
        }
        let mut words = [0u32; 13];
        words[0] = id;
        words[1] = self.token;
        for (start, levels) in [(0, self.low), (3, self.high)] {
            for (i, &value) in levels.iter().enumerate() {
                words[2] |= 1 << (start + i);
                words[3 + start + i] = signal(value);
            }
        }
        words[9..11].copy_from_slice(&self.hysteresis.map(u32::from));
        words[11] = self.interval;
        words[12] = self.count;
        Ok(words)
    }
    pub(super) fn encode(self, out: &mut [u8], id: u32) -> Result<usize> {
        let words = self.words(id)?;
        single(
            out,
            cmd::RSSI_BREACH_MONITOR_CONFIG,
            tag::RSSI_BREACH_MONITOR_CONFIG,
            &words,
        )
    }
}
/// A group of signal threshold crossings.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct Breach {
    /// Station vdev.
    pub vdev: u8,
    /// Monitor request token.
    pub token: u32,
    /// Bits 0..2 for low levels and 3..5 for high levels.
    pub mask: u8,
    /// Signal in target units at trigger time.
    pub signal: i32,
    /// AP under observation.
    pub bssid: MacAddr,
}
impl Breach {
    pub(in crate::wmi) fn parse(m: Message<'_>) -> Result<Self> {
        let v = m.value(tag::RSSI_BREACH_EVENT, 24)?;
        if v.u32_at(8) > 0x3f {
            return Err(PROTOCOL);
        }
        Ok(Self {
            vdev: vdev(v)?,
            token: v.u32_at(4),
            mask: v[8],
            signal: v.u32_at(12).cast_signed(),
            bssid: mac(&v[16..]),
        })
    }
}
