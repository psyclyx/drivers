//! Wi-Fi Direct discovery BSS, group interfaces and management events.
//! linux: `wl_cfgp2p.c` wl_cfgp2p_set_p2p_mode, wl_cfgp2p_escan,
//! wl_cfgp2p_ifadd, wl_cfgp2p_ifchange, `include/wlioctl.h`
//! wl_p2p_disc_st_t, wl_p2p_scan_t, wl_p2p_if_t and vndr_ie_setbuf_t.
pub mod action;
use super::{
    channel,
    event::{Event, Interface, Kind, Mask},
    scan::{self, Dwell},
};
use crate::{Invalid, Result};
use eth::MacAddr;
use hw::ByteSource;
use wlan::{Definition, Width};

/// Active discovery mode before issuing `p2p_scan`.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
#[repr(u8)]
pub enum Phase {
    /// Scan for groups using the `DIRECT-` prefix.
    Scan = 0,
    /// Search for peers with an empty SSID.
    Search = 2,
}

/// Discovery state selected on the firmware's discovery BSS.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Mode {
    /// Set scan or search mode, including leaving listen mode.
    Discovery(Phase),
    /// Listen on one primary channel until expiry or an explicit mode change.
    Listen {
        /// Twenty MHz channel.
        channel: Definition,
        /// Nonzero dwell time in milliseconds.
        dwell_ms: u16,
    },
}
impl Mode {
    /// Build `p2p_state`.
    pub fn encode(self) -> Result<[u8; 6]> {
        let mut out = [0; 6];
        match self {
            Self::Discovery(phase) => out[0] = phase as u8,
            Self::Listen { channel, dwell_ms } => {
                if channel.width() != Width::Mhz20 || dwell_ms == 0 {
                    return Err(Invalid::Command.into());
                }
                out[0] = 1;
                scan::half(&mut out, 2, channel::encode(channel)?);
                scan::half(&mut out, 4, dwell_ms);
            }
        }
        Ok(out)
    }
}

/// One extended discovery scan. The host chooses permitted channels
/// and schedules, including any social channel rotation.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Search<'a> {
    /// Initial discovery state and wildcard.
    pub phase: Phase,
    /// Scan ABI version advertised by firmware.
    pub version: u16,
    /// Start, continue or cancel.
    pub action: scan::Action,
    /// Match `ESCAN_RESULT` events against this identifier.
    pub sync: u16,
    /// Suppress active probes.
    pub passive: bool,
    /// Probe count and dwell times.
    pub dwell: Dwell,
    /// Twenty MHz channels for the operation.
    pub channels: &'a [Definition],
}
impl Search<'_> {
    /// Encode a `wl_p2p_scan` followed by the unpadded extended scan request.
    pub fn encode(self, out: &mut [u8]) -> Result<usize> {
        let (header, body) = out.split_at_mut_checked(4).ok_or(Invalid::Command)?;
        let scan = scan::Scan {
            version: self.version,
            sync: self.sync,
            action: self.action,
            dwell: self.dwell,
            passive: self.passive,
            channels: self.channels,
            neighbors: false,
            ssids: &[],
        };
        let name: &[u8] = match self.phase {
            Phase::Scan => b"DIRECT-",
            Phase::Search => b"",
        };
        let n = scan.encode_inner(body, Some(name))?;
        if n > usize::from(u16::MAX) - 4 {
            return Err(Invalid::Command.into());
        }
        header.copy_from_slice(&[b'E', 0, 0, 0]);
        Ok(n + 4)
    }
}

/// Firmware group roles in `wl_p2p_if_t`. These differ from the
/// `interface_create` roles and the event values.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
#[repr(u8)]
pub enum Role {
    /// Group client.
    Client = 0,
    /// Group owner.
    Owner = 1,
    /// Group owner with dynamic beaconing.
    DynamicOwner = 2,
}
impl Role {
    /// Expected `WLC_E_IF_ROLE_*`.
    #[must_use]
    pub const fn event(self) -> u8 {
        match self {
            Self::Client => 4,
            Self::Owner | Self::DynamicOwner => 3,
        }
    }
}

/// Group BSS configuration.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct GroupConfig {
    /// Interface role.
    pub role: Role,
    /// Operating channel.
    pub channel: Definition,
}
impl GroupConfig {
    /// Build `p2p_ifadd` or `p2p_ifupd`. Only updates carry full bandwidth.
    pub fn encode(self, address: MacAddr, change: bool) -> Result<[u8; 10]> {
        if !address.is_valid() {
            return Err(Invalid::Command.into());
        }
        let primary = self.channel.primary();
        let selected = if change {
            self.channel
        } else {
            Definition::single(primary).ok_or(Invalid::Channel)?
        };
        let mut out = [0; 10];
        out[..6].copy_from_slice(&address.0);
        out[6] = self.role as u8;
        scan::half(&mut out, 8, channel::encode(selected)?);
        Ok(out)
    }
}

/// Frame selection for an individual vendor information element.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
#[repr(u32)]
pub enum Target {
    /// Beacon.
    Beacon = 1,
    /// Probe response.
    ProbeResponse = 2,
    /// Association response.
    AssociationResponse = 4,
    /// Probe request.
    ProbeRequest = 16,
    /// Association request.
    AssociationRequest = 32,
}

/// A complete P2P, WPS or Wi-Fi Display information element. Its
/// application attributes are supplied and interpreted by the host.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Element<'a> {
    /// Management frames to update.
    pub target: Target,
    /// Element ID, length, OUI, OUI type and payload.
    pub bytes: &'a [u8],
}
impl Element<'_> {
    /// Encode a single `vndr_ie` addition or deletion.
    pub fn encode(self, out: &mut [u8], add: bool) -> Result<usize> {
        let b = self.bytes;
        if b.len() < 6
            || b[0] != 221
            || usize::from(b[1]) != b.len() - 2
            || !matches!(&b[2..6], [0x50, 0x6f, 0x9a, 9 | 10] | [0, 0x50, 0xf2, 4])
        {
            return Err(Invalid::Command.into());
        }
        let out = out.get_mut(..12 + b.len()).ok_or(Invalid::Command)?;
        out[..4].copy_from_slice(if add { b"add\0" } else { b"del\0" });
        scan::word(out, 4, 1);
        scan::word(out, 8, self.target as u32);
        out[12..].copy_from_slice(b);
        Ok(out.len())
    }
}

impl Kind {
    /// Discovery listen dwell expired.
    pub const P2P_LISTEN_COMPLETE: Self = Self(55);
    /// P2P probe request including RX metadata.
    pub const P2P_PROBE: Self = Self(72);
    /// Unicast action transmit status.
    pub const ACTION_COMPLETE: Self = Self(60);
    /// Off-channel radio dwell has ended.
    pub const ACTION_RELEASED: Self = Self(70);
    /// Received action frame including RX metadata.
    pub const ACTION_RX: Self = Self(75);
}
impl Mask {
    /// Discovery and group transition notifications. Use SET_BIT
    /// to retain existing event subscriptions.
    #[must_use]
    pub fn p2p() -> Self {
        let mut mask = Self::EMPTY;
        for kind in [
            Kind::LINK,
            Kind::IF,
            Kind::P2P_LISTEN_COMPLETE,
            Kind::ESCAN_RESULT,
            Kind::P2P_PROBE,
            Kind::ACTION_RX,
            Kind::ACTION_COMPLETE,
            Kind::ACTION_RELEASED,
        ] {
            mask.0[kind.0 as usize / 8] |= 1 << (kind.0 % 8);
        }
        mask
    }
}

/// Validated group interface notification.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Notice {
    address: MacAddr,
    change: Interface,
}
impl Notice {
    /// Extract a successful group event requiring a host interface.
    /// Metadata sent over the primary interface can have zero indices.
    pub fn parse(event: Event<'_>) -> Result<Option<Self>> {
        if event.kind != Kind::IF {
            return Ok(None);
        }
        let change = event.interface_change()?;
        if !matches!(change.role, 3 | 4) || change.flags & 1 != 0 {
            return Ok(None);
        }
        if event.status != 0
            || !event.peer.is_valid()
            || !matches!(change.operation, 1..=3)
            || change.interface == 0
            || change.bss == 0
            || (event.interface != 0 && event.interface != change.interface)
            || (event.bss != 0 && event.bss != change.bss)
        {
            return Err(Invalid::Event.into());
        }
        Ok(Some(Self {
            address: event.peer,
            change,
        }))
    }
    /// Group MAC.
    #[must_use]
    pub const fn address(self) -> MacAddr {
        self.address
    }
    /// Event operation, role and indices.
    #[must_use]
    pub const fn change(self) -> Interface {
        self.change
    }
}

/// Received management frame with network order RX metadata decoded.
// linux: wl_cfg80211.c wl_notify_rx_mgmt_frame and bcmevent.h
// wl_event_rx_frame_data_v1_t through wl_event_rx_frame_data_v3_t.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Frame<'a> {
    /// Operating channel.
    pub channel: Definition,
    /// RSSI in dBm.
    pub rssi: i32,
    /// Device MAC time.
    pub time: u32,
    /// Firmware receive rate.
    pub rate: u32,
    /// RSSI values per core on newer firmware.
    pub cores: Option<[i8; 4]>,
    /// Destination and BSSID for v3 metadata.
    pub addresses: Option<(MacAddr, MacAddr)>,
    /// Firmware-provided probe or action frame bytes.
    pub body: &'a [u8],
}
impl<'a> Frame<'a> {
    /// Return `None` for other event kinds. DHD uses the known
    /// version-specific header size independently of the length hint.
    pub fn parse(event: Event<'a>) -> Result<Option<Self>> {
        if !matches!(event.kind, Kind::P2P_PROBE | Kind::ACTION_RX) {
            return Ok(None);
        }
        let data = event.data;
        if event.status != 0 || data.len() < 2 {
            return Err(Invalid::Event.into());
        }
        let (len, ch, base) = match data.u16_at(0).swap_bytes() {
            1 => (16, 2, 4),
            2 => (24, 4, 8),
            3 => (36, 4, 8),
            _ => return Err(Invalid::Event.into()),
        };
        if data.len() <= len {
            return Err(Invalid::Event.into());
        }
        let word = |i: usize| data.u32_at(base + i).swap_bytes();
        Ok(Some(Self {
            channel: channel::decode(data.u16_at(ch).swap_bytes())?,
            rssi: word(0).cast_signed(),
            time: word(4),
            rate: word(8),
            cores: (len >= 24).then(|| data.array_at::<4>(20).map(u8::cast_signed)),
            addresses: (len == 36)
                .then(|| (MacAddr(data.array_at(24)), MacAddr(data.array_at(30)))),
            body: &data[len..],
        }))
    }
}

/// Events used to complete group changes and negotiation.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Signal {
    /// Added, updated or deleted.
    Interface(Notice),
    /// Action TX or channel release from the discovery BSS.
    Delivery(action::Delivery),
    /// GO negotiation arriving while the action is still pending.
    Incoming(action::Incoming),
    /// Group owner BSS disabled.
    Down {
        /// Firmware interface index.
        interface: u8,
        /// Firmware BSS index.
        bss: u8,
    },
}
impl Signal {
    /// Discard unrelated events and tolerate firmware link-down reasons.
    pub fn parse(event: Event<'_>) -> Result<Option<Self>> {
        if event.kind == Kind::LINK
            && event.flags & 1 == 0
            && event.interface != 0
            && event.bss != 0
        {
            return Ok(Some(Self::Down {
                interface: event.interface,
                bss: event.bss,
            }));
        }
        if let Some(event) = action::Delivery::parse(event) {
            return Ok(Some(Self::Delivery(event)));
        }
        if event.kind == Kind::ACTION_RX {
            return Ok(action::Incoming::parse(event)?.map(Self::Incoming));
        }
        Ok(Notice::parse(event)?.map(Self::Interface))
    }
}

/// Group-owner notice of absence. All absolute times and intervals
/// use microseconds. The host chooses the schedule.
// linux: wl_cfgp2p_set_p2p_noa, wl_p2p_sched_t.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Absence {
    /// Cancel any previous schedule.
    Reset,
    /// Stop beaconing during a finite number of absences.
    Requested {
        /// Start offset from the current TSF.
        offset: u32,
        /// Repetition interval.
        interval: u32,
        /// Duration of each absence.
        duration: u32,
        /// Number of absences, from 1 through 254.
        count: u8,
    },
    /// Doze on a continuous absolute schedule.
    Repeating {
        /// Initial TSF.
        start: u32,
        /// Repetition interval.
        interval: u32,
        /// Duration of each absence.
        duration: u32,
    },
    /// Doze for a percentage of each beacon interval.
    Beacon {
        /// Beacon interval in microseconds.
        interval: u32,
        /// Percentage of the interval spent absent, from 1 through 99.
        absent: u8,
    },
}
impl Absence {
    /// Build a `p2p_noa` request. Reset omits the schedule descriptor.
    pub fn encode(self, out: &mut [u8; 20]) -> Result<usize> {
        let (header, start, interval, duration, count) = match self {
            Self::Reset => {
                out[..4].copy_from_slice(&[0, 255, 0, 0]);
                return Ok(4);
            }
            Self::Requested {
                offset,
                interval,
                duration,
                count: count @ 1..=254,
            } => ([1, 2, 2, 0], offset, interval, duration, count),
            Self::Repeating {
                start,
                interval,
                duration,
            } => ([0, 1, 0, 0], start, interval, duration, 255),
            Self::Beacon {
                interval,
                absent: absent @ 1..=99,
            } => (
                [0, 1, 1, 0],
                u32::from(100 - absent),
                interval,
                u32::from(absent),
                255,
            ),
            _ => return Err(Invalid::Command.into()),
        };
        if interval == 0 || duration == 0 || (header[2] != 1 && duration >= interval) {
            return Err(Invalid::Command.into());
        }
        out[..4].copy_from_slice(&header);
        for (i, v) in [start, interval, duration, u32::from(count)]
            .into_iter()
            .enumerate()
        {
            scan::word(out, 4 + i * 4, v);
        }
        Ok(out.len())
    }
}

/// Opportunistic power saving and client traffic window, in time
/// units. Use `None` to disable.
// linux: wl_cfgp2p_set_p2p_ps, wl_p2p_ops_t.
pub fn opportunistic(window: Option<u8>) -> Result<[u8; 2]> {
    match window {
        None => Ok([0, 0]),
        Some(t @ 10..=127) => Ok([1, t]),
        _ => Err(Invalid::Command.into()),
    }
}
