//! Signal monitoring and beacon timing for a station interface.
//! linux: `dhd_linux.c` dhd_dev_set_rssi_monitor_cfg,
//! `include/wlioctl.h` wl_rssi_monitor_cfg_t and wl_rssi_monitor_evt_t,
//! `wl_cfg80211.c` wl_handle_rssi_monitor_event, wl_get_suspend_bcn_li_dtim,
//! wl_get_dtim_settings and wl_cfg80211_set_suspend_bcn_li_dtim.
use super::{
    event::{Event, Kind},
    scan::Bss,
};
use crate::{Invalid, Result};

/// RSSI thresholds in dBm on an associated station.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Window {
    /// Low threshold.
    pub low: i8,
    /// High threshold, strictly greater than the low threshold.
    pub high: i8,
}
impl Window {
    /// Stop threshold notifications.
    pub const STOP: [u8; 4] = [1, 1, 0, 0];

    /// The v1 iovar stores the upper threshold first.
    pub fn encode(self) -> Result<[u8; 4]> {
        if self.high <= self.low {
            return Err(Invalid::Command.into());
        }
        Ok([1, 0, self.high.cast_unsigned(), self.low.cast_unsigned()])
    }
}

impl Kind {
    /// Firmware RSSI monitor notification, WLC_E_RSSI_LQM.
    pub const RSSI_LQM: Self = Self(133);
}

impl Event<'_> {
    /// Read a v1 threshold notification in dBm. Match the interface
    /// and peer against the current association before acting on it.
    pub fn rssi(self) -> Result<i8> {
        if self.kind != Kind::RSSI_LQM || self.status != 0 || !self.peer.is_valid() {
            return Err(Invalid::Event.into());
        }
        match self.data {
            [1, level, _, _] => Ok(level.cast_signed()),
            _ => Err(Invalid::Event.into()),
        }
    }
}

/// Beacon timing of the associated network. One time unit is 1024 μs.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct Timing {
    /// Beacon interval in time units.
    pub period: u16,
    /// Delivery traffic indication message interval in beacons.
    pub dtim: u8,
}

impl From<Bss<'_>> for Timing {
    fn from(bss: Bss<'_>) -> Self {
        Self {
            period: bss.period,
            dtim: bss.dtim,
        }
    }
}

/// How frequently the firmware should wake during station sleep.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum Interval {
    /// Longest interval fitting the supplied time limit. Only use
    /// when permitted independently of the association listen interval.
    Longest,
    /// A requested interval bounded by the negotiated listen interval.
    Requested {
        /// Desired number of DTIM periods. One wakes on every DTIM.
        dtims: u32,
        /// Negotiated listen interval in beacons.
        listen: u16,
    },
}

/// Optional `bcn_li_bcn` control when DTIM skipping is disabled.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum Wake {
    /// Primary or sole station. Wake on every beacon.
    EveryBeacon,
    /// Concurrent secondary station. Leave every-beacon wake disabled.
    Concurrent,
    /// Firmware without this optional control. Omit the command.
    Firmware,
}

/// Per-interface low-power beacon and roam settings.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct Listen {
    dtims: u32,
    extended: bool,
    wake: Option<bool>,
}
impl Listen {
    /// Clear the DTIM override and both roam extensions, including when
    /// the host wants no DTIM override in system suspend.
    pub const fn awake(wake: Wake) -> Self {
        Self {
            dtims: 0,
            extended: false,
            wake: match wake {
                Wake::EveryBeacon => Some(true),
                Wake::Concurrent => Some(false),
                Wake::Firmware => None,
            },
        }
    }
    /// Number of DTIM periods between wakeups, or zero when leaving
    /// the interval under ordinary firmware control.
    pub const fn dtims(self) -> u32 {
        self.dtims
    }
    /// Whether to request low-power scanning and delay beacon timeouts
    /// during an in-progress roam.
    pub const fn extended(self) -> bool {
        self.extended
    }
    /// Value of `bcn_li_bcn`, if configured by the host.
    pub const fn every_beacon(self) -> Option<bool> {
        self.wake
    }
}

impl Timing {
    /// Plan station sleep. `maximum_tu` bounds beacon wake spacing and
    /// `extend_tu` selects the threshold for extending roaming timers.
    /// Both limits and the requested interval must be nonzero.
    ///
    /// Even when a single DTIM exceeds either listen limit the firmware
    /// must still listen on every DTIM. Skipping may lose multicast or
    /// broadcast frames. Recompute after a change of association.
    pub fn sleep(
        self,
        interval: Interval,
        maximum_tu: u32,
        extend_tu: u32,
        wake: Wake,
    ) -> Result<Listen> {
        let period = u32::from(self.period) * u32::from(self.dtim);
        if period == 0 || maximum_tu == 0 || extend_tu == 0 {
            return Err(Invalid::Command.into());
        }
        // Bound before multiplying. In particular the requested count
        // can be larger than the number of TUs representable by u32.
        let ceiling = maximum_tu / period;
        let count = match interval {
            Interval::Longest => ceiling,
            Interval::Requested { dtims, listen } => {
                if dtims == 0 || listen == 0 {
                    return Err(Invalid::Command.into());
                }
                ceiling
                    .min(dtims)
                    .min(u32::from(listen) / u32::from(self.dtim))
            }
        }
        .max(1);
        Ok(Listen {
            dtims: count,
            extended: u64::from(period) * u64::from(count) >= u64::from(extend_tu),
            wake: (!matches!(wake, Wake::Firmware)).then_some(false),
        })
    }
}
