//! Single-burst IEEE 802.11mc fine timing measurements.
//!
//! linux: dhd_rtt.c rtt_alloc_getset_buf, dhd_rtt_config_sta_rtt,
//! dhd_rtt_mc_az_config_sta_rtt and dhd_rtt_start_ranging.
//! include/{wlioctl.h,ftm_ioctl.h,802.11az.h}. The two APIs share
//! a 12-byte header. Version four widened the session flags.
use super::{
    Request, channel,
    scan::{Bss, half},
    xtlv::Writer,
};
use crate::{Invalid, Result};
use eth::MacAddr;

mod event;
pub use event::{Burst, Interval, Notice, Report, Sample, Status};

/// Host-allocated slots follow the RRM, NAN and CHRE blocks.
const HOST_START: u16 = 0x7c00;
const METHOD: u16 = 4;
pub(crate) const REQUEST_BYTES: usize = 104;

/// PROXD firmware ABI. Choose using the firmware WLC major revision.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
#[repr(u16)]
pub enum Api {
    /// WLC 12–15. Firmware obtains its own local address.
    V3 = 0x0300,
    /// WLC 16 and later, FTM type MC.
    V4 = 0x0400,
}

impl Api {
    /// Firmware older than WLC 12 requires an explicit local address.
    pub const fn for_major(major: u16) -> Option<Self> {
        match major {
            0..=11 => None,
            12..=15 => Some(Self::V3),
            _ => Some(Self::V4),
        }
    }

    fn header(self, data: &mut [u8], cmd: u16, sid: u16) {
        data[..12].fill(0);
        half(data, 0, self as u16);
        half(data, 2, 12);
        half(data, 4, cmd);
        half(data, 6, METHOD);
        half(data, 8, sid);
    }

    pub(crate) fn version(self, data: &mut [u8; 12]) -> Request<'_> {
        self.header(data, 1, 0);
        Request::get("proxd", data)
    }
}

/// One host slot for a burst with the connected access point. Do not
/// reuse a slot until outstanding replies and notifications have drained.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct Config {
    /// Firmware ABI.
    pub api: Api,
    /// Index in the host's 256 session IDs.
    pub slot: u8,
    /// Expected BSSID. Checked against the current association.
    pub peer: MacAddr,
    /// FTMs per burst, 2 through 31.
    pub frames: u8,
}

impl Config {
    /// Firmware session ID, in the host allocation only.
    pub const fn id(self) -> u16 {
        HOST_START + self.slot as u16
    }

    /// Largest supported notification payload, excluding the outer
    /// firmware event header. Includes an average, all per-frame
    /// records and a session status.
    pub const fn event_bytes(self) -> u16 {
        12 + 4 + 44 + 56 * (1 + self.frames as u16) + 16
    }

    pub(crate) fn check(self) -> Result<()> {
        if self.peer.is_multicast() || self.peer.is_zero() || !(2..=31).contains(&self.frames) {
            return Err(Invalid::Command.into());
        }
        Ok(())
    }

    pub(crate) fn association(self, bss: Bss<'_>) -> Result<u16> {
        if self.peer != bss.bssid || !responder(bss.ies)? {
            return Err(Invalid::State.into());
        }
        channel::encode(bss.channel)
    }
}

// DOT11_EXT_CAP_FTM_RESPONDER is bit 70 in the extended capabilities IE.
fn responder(mut ies: &[u8]) -> Result<bool> {
    let mut support = None;
    while !ies.is_empty() {
        let [id, len, body @ ..] = ies else {
            return Err(Invalid::Event.into());
        };
        let (v, rest) = body
            .split_at_checked(usize::from(*len))
            .ok_or(Invalid::Event)?;
        if *id == 127 {
            if support.is_some() {
                return Err(Invalid::Event.into());
            }
            support = Some(v.get(8).is_some_and(|b| b & 0x40 != 0));
        }
        ies = rest;
    }
    Ok(support.unwrap_or(false))
}

#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub(crate) enum Command {
    Enable,
    Disable,
    Configure(u16),
    Delete,
    Start,
    Stop,
}
impl Command {
    pub(crate) fn request(self, c: Config, data: &mut [u8; REQUEST_BYTES]) -> Result<Request<'_>> {
        let (command, sid) = match self {
            Self::Enable => (2, 0),
            Self::Disable => (3, 0),
            Self::Configure(_) => (4, c.id()),
            Self::Delete => (8, c.id()),
            Self::Start => (18, 0),
            Self::Stop => (19, 0),
        };
        c.api.header(data, command, sid);
        if matches!(self, Self::Configure(_)) && c.api == Api::V4 {
            data[10] = 1;
        }
        let mut w = Writer {
            out: Some(data),
            at: 12,
        };
        match self {
            Self::Configure(channel) => {
                // Initiator with firmware-managed address randomization.
                let flags = 0x1001u64.to_le_bytes();
                let flags = if c.api == Api::V3 {
                    &flags[..4]
                } else {
                    &flags[..]
                };
                w.option(26, flags)?;
                w.option(25, flags)?;
                w.option(18, &c.peer.0)?;
                w.option(3, &u32::from(channel).to_le_bytes())?;
                let mask = 0x60u32.to_le_bytes(); // BURST_END, SESSION_END
                if c.api == Api::V4 {
                    w.option(16, &mask)?;
                }
                let count = u16::from(c.frames).to_le_bytes();
                if c.api == Api::V3 {
                    w.option(10, &1u16.to_le_bytes())?;
                }
                w.option(9, &count)?;
                if c.api == Api::V4 {
                    w.option(10, &1u16.to_le_bytes())?;
                }
                // A single bounded burst, duration and timeout in ms.
                let interval = [128, 0, 0, 0, 2, 0, 0, 0];
                w.option(6, &interval)?;
                w.option(15, &interval)?;
                if c.api == Api::V3 {
                    w.option(16, &mask)?;
                }
            }
            Self::Start => {
                // DEL_SESSIONS_ON_STOP and one previously configured ID.
                w.option(29, &1u16.to_le_bytes())?;
                w.option(30, &u16::MAX.to_le_bytes())?;
                let [lo, hi] = c.id().to_le_bytes();
                w.option(519, &[1, 0, lo, hi])?;
            }
            _ => {}
        }
        let n = w.at;
        half(data, 2, n as u16);
        Ok(Request::set("proxd", &data[..n]))
    }
}
