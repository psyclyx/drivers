//! Host-managed roaming on the dual-band scan engine.
//!
//! Configure the associated network, candidate filters, eligible channels,
//! signal triggers and timers before submitting a [`Plan`]. The host
//! receives the candidates and owns association and key transitions.
//! Disable the scan mode before deactivating a station. [`Operation::Abort`]
//! cancels only a current scan.
//!
//! linux: qcacld-3.0/components/wmi/src/wmi_unified_roam_tlv.c,
//! send_roam_scan_offload_*_cmd_tlv and wmi_fill_rso_start_scan_tlv.
use super::{
    Command, Message, PARAM, checked_vdev,
    ids::{cmd, tag},
    scan::Timing,
    single,
};
use crate::{Result, error::PROTOCOL};
use eth::MacAddr;
use hw::ByteSource;
use qca_fw::wmi::tag::{ARRAY_BYTE, ARRAY_FIXED_STRUCT, ARRAY_STRUCT, ARRAY_UINT32};
use wlan::{Band, Channel};
mod history;
mod network;
mod signal;
pub use history::{Candidate, Entry, History};
pub use network::{Btm, Filter, Neighbor, Profile, Security};
pub use signal::{Adjustment, Breach, Monitor, Threshold};

/// Roam scan activation. No mode here delegates reassociation or
/// authentication to the target.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
#[repr(u32)]
pub enum Mode {
    /// No background scans.
    Off = 0,
    /// Periodic timer.
    Periodic = 1,
    /// Signal change.
    Change = 2,
    /// Timer or signal change.
    Both = 3,
}
/// Background scan request.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct Plan {
    /// Mode selection.
    pub mode: Mode,
    /// Dwell and rest intervals in milliseconds.
    pub timing: Timing,
    /// Request WMI_ROAM_REASON_RSO_STATUS on targets supporting it.
    pub confirm: bool,
    /// Suppress all probes.
    pub passive: bool,
    /// Minimum milliseconds between selected triggers.
    pub holdoff: u32,
    /// Trigger bitmap for the holdoff.
    pub triggers: u32,
}
impl Plan {
    /// Linux dwell settings. Use passive scans until the host has checked
    /// the complete channel list against its current regulatory policy.
    #[must_use]
    pub const fn passive(mode: Mode) -> Self {
        Self {
            mode,
            timing: Timing::LINUX,
            confirm: false,
            passive: true,
            holdoff: 0,
            triggers: 0,
        }
    }
    fn encode(self, out: &mut [u8], id: u32) -> Result<usize> {
        let t = self.timing;
        if t.active == 0 || t.passive == 0 || t.maximum == 0 || t.rest[0] > t.rest[1] {
            return Err(PARAM);
        }
        let mut w = Command::new(out, cmd::ROAM_SCAN_MODE)?;
        w.words(
            tag::ROAM_SCAN_MODE,
            &[
                self.mode as u32,
                id,
                u32::from(self.confirm),
                self.holdoff,
                self.triggers,
            ],
        )?;
        // wmi_start_scan_cmd_fixed_param is embedded without any of its
        // ordinary channel, SSID or IE array payloads.
        let mut scan = [0; 42];
        scan[5..16].copy_from_slice(&[
            t.active,
            t.passive,
            t.rest[0],
            t.rest[1],
            0,
            0,
            t.rest[0],
            t.maximum,
            t.probe_delay,
            0x80c | u32::from(self.passive),
            t.burst,
        ]);
        scan[20] = if self.passive { 0 } else { 3 };
        w.words(tag::START_SCAN_CMD, &scan)?;
        // No autonomous handoff, credentials or association information.
        for _ in 0..5 {
            w.bytes(ARRAY_STRUCT, &[])?;
        }
        w.bytes(ARRAY_BYTE, &[])?;
        Ok(w.finish())
    }
}
/// Timing of regular and low-traffic scans.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct Period {
    /// Regular scan period, milliseconds.
    pub interval: u32,
    /// Age after which to discard scan results, milliseconds.
    pub age: u32,
    /// Inactivity observation window, milliseconds.
    pub inactive: u32,
    /// Maximum packets during the observation window.
    pub packets: u32,
    /// Scan period during inactivity, milliseconds.
    pub quiet: u32,
    /// Full-scan period, milliseconds.
    pub full: u32,
    /// Timer for partial scans after a low signal trigger, seconds.
    pub partial: u32,
}
/// The channel cache to update.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
#[repr(u32)]
pub enum Cache {
    /// Host-provided fixed frequencies.
    Static = 2,
    /// Learned frequencies.
    Dynamic = 3,
    /// Frequencies learned via neighbor reports.
    Neighbor = 4,
}
impl Cache {
    fn encode(self, out: &mut [u8], id: u32, channels: &[Channel]) -> Result<usize> {
        if channels.len() > 80 || channels.iter().any(|c| c.band() == Band::Ghz6) {
            return Err(PARAM);
        }
        let flags = if channels.is_empty() {
            match self {
                Self::Static => 1,
                Self::Dynamic => 2,
                Self::Neighbor => return Err(PARAM),
            }
        } else {
            0
        };
        let mut w = Command::new(out, cmd::ROAM_CHAN_LIST)?;
        w.words(
            tag::ROAM_CHAN_LIST,
            &[id, self as u32, channels.len() as u32, flags],
        )?;
        let values = w.reserve(ARRAY_UINT32, 4 * channels.len())?;
        for (v, c) in values.as_chunks_mut::<4>().0.iter_mut().zip(channels) {
            *v = u32::from(c.mhz()).to_le_bytes();
        }
        Ok(w.finish())
    }
}
/// Station-side roam scan operation.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum Operation<'a> {
    /// Set roam scan mode.
    Plan(Plan),
    /// Abort the current scan without changing scan policy.
    Abort,
    /// RSSI thresholds and per-band behavior.
    Threshold(Threshold),
    /// Signal change in dB, beacon RSSI weight, minimum high-RSSI delay.
    Delta(u8, u8, u32),
    /// Scan periods and result aging.
    Period(Period),
    /// Connected AP and candidate matching.
    Profile(Profile<'a>),
    /// Update SSID and BSSID candidate tables.
    Filter(Filter<'a>),
    /// Replace the indicated channel list or flush it by passing an empty slice.
    Channels(Cache, &'a [Channel]),
    /// Request a channel report. Unsolicited disconnect reports do not
    /// resolve this request.
    Current,
    /// Query the most recent five scans.
    Statistics,
    /// Report RSSI threshold crossings.
    Monitor(Monitor<'a>),
    /// Configure IEEE 802.11k neighbor report requests.
    Neighbor(Option<Neighbor<'a>>),
    /// Issue an IEEE 802.11k request and forward the response to the host.
    Request(&'a [u8]),
    /// BSS transition management policy.
    Transition(Btm),
}
impl Operation<'_> {
    /// Encode for an associated station.
    pub fn encode(self, out: &mut [u8], vdev: u8) -> Result<usize> {
        let id = checked_vdev(vdev)?;
        match self {
            Self::Plan(v) => v.encode(out, id),
            Self::Abort => single(out, cmd::ROAM_SCAN_CMD, tag::ROAM_SCAN_CMD, &[id, 1]),
            Self::Threshold(v) => v.encode(out, id),
            Self::Delta(delta, weight, delay) => single(
                out,
                cmd::ROAM_SCAN_RSSI_CHANGE_THRESHOLD,
                tag::ROAM_SCAN_RSSI_CHANGE_THRESHOLD,
                &[id, u32::from(delta), u32::from(weight), delay],
            ),
            Self::Period(p) => single(
                out,
                cmd::ROAM_SCAN_PERIOD,
                tag::ROAM_SCAN_PERIOD,
                &[
                    id, p.interval, p.age, p.inactive, p.packets, p.quiet, p.full, p.partial,
                ],
            ),
            Self::Profile(p) => p.encode(out, id),
            Self::Filter(f) => f.encode(out, id),
            Self::Channels(cache, channels) => cache.encode(out, id, channels),
            Self::Current => single(
                out,
                cmd::ROAM_GET_SCAN_CHANNEL_LIST,
                tag::ROAM_GET_SCAN_CHANNEL_LIST_CMD,
                &[id],
            ),
            Self::Statistics => single(
                out,
                cmd::REQUEST_ROAM_SCAN_STATS,
                tag::REQUEST_ROAM_SCAN_STATS_CMD,
                &[id],
            ),
            Self::Monitor(m) => m.encode(out, id),
            Self::Neighbor(n) => Neighbor::encode(n, out, id),
            Self::Request(ssid) => network::request(ssid, out, id),
            Self::Transition(cfg) => cfg.encode(out, id),
        }
    }
}
/// A current or recently disconnected station's frequency cache.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct Report<'a> {
    /// Station vdev.
    pub vdev: u8,
    /// Associated network.
    pub ssid: &'a [u8],
    /// A solicited report.
    pub response: bool,
    channels: &'a [u8],
}
impl<'a> Report<'a> {
    pub(super) fn parse(m: Message<'a>) -> Result<Self> {
        let v = m.value(tag::ROAM_SCAN_CHANNEL_LIST_EVENT, 44)?;
        let n = v.u32_at(4) as usize;
        let channels = m.value(ARRAY_UINT32, 0)?;
        if n > 32 || v.u32_at(40) > 1 || !channels.len().is_multiple_of(4) {
            return Err(PROTOCOL);
        }
        Ok(Self {
            vdev: super::event::vdev(v)?,
            ssid: &v[8..8 + n],
            response: v[40] != 0,
            channels,
        })
    }
    /// Frequencies in MHz.
    pub fn frequencies(self) -> impl ExactSizeIterator<Item = u32> + 'a {
        self.channels
            .as_chunks::<4>()
            .0
            .iter()
            .copied()
            .map(u32::from_le_bytes)
    }
}
/// Vendor notification fields following a standard roam event.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct Notification<'a> {
    /// Station vdev.
    pub vdev: u8,
    /// WMI_ROAM_REASON_*.
    pub reason: u32,
    /// Signal value in firmware units.
    pub signal: i32,
    /// WMI_ROAM_NOTIF_*.
    pub kind: u32,
    /// Optional notification parameters, zero when absent.
    pub parameters: [u32; 2],
    /// Deauthentication or disassociation frame forwarded by firmware.
    pub frame: &'a [u8],
}
impl<'a> Notification<'a> {
    pub(super) fn parse(m: Message<'a>, v: &[u8]) -> Result<Self> {
        let vdev = super::event::vdev(v)?;
        let kind = v.u32_at(12);
        let parameters =
            core::array::from_fn(|i| v.get(16 + i * 4..20 + i * 4).map_or(0, |s| s.u32_at(0)));
        let frame = if matches!(kind, 9 | 10) && parameters[1] != 0 {
            let len = parameters[1] as usize;
            &m.value(ARRAY_BYTE, len)?[..len]
        } else {
            &[]
        };
        Ok(Self {
            vdev,
            reason: v.u32_at(4),
            signal: v.u32_at(8).cast_signed(),
            kind,
            parameters,
            frame,
        })
    }
}
