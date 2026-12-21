//! Ethernet-framed Broadcom events.
//! linux: `bcmevent.c` is_wlc_event_frame and `include/bcmevent.h`.
//! The envelope uses network byte order. Event-specific records such
//! as `wl_escan_result` use little endian.
use super::scan::Results;
use crate::{Invalid, Result};
use eth::MacAddr;
use hw::ByteSource;

/// Event type. Unknown codes are preserved for firmware extensions.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Hash)]
pub struct Kind(pub u32);
impl Kind {
    /// FTM timing notification from the PROXD firmware service.
    pub const PROXD: Self = Self(109);
    /// Join completion.
    pub const SET_SSID: Self = Self(0);
    /// Authentication status.
    pub const AUTH: Self = Self(3);
    /// Local deauthentication.
    pub const DEAUTH: Self = Self(5);
    /// Remote deauthentication.
    pub const DEAUTH_IND: Self = Self(6);
    /// Association status.
    pub const ASSOC: Self = Self(7);
    /// Client association at an access point.
    pub const ASSOC_IND: Self = Self(8);
    /// Reassociation status.
    pub const REASSOC: Self = Self(9);
    /// Client reassociation at an access point.
    pub const REASSOC_IND: Self = Self(10);
    /// Locally initiated disconnect.
    pub const DISASSOC: Self = Self(11);
    /// Remote disconnect.
    pub const DISASSOC_IND: Self = Self(12);
    /// Link up or down.
    pub const LINK: Self = Self(16);
    /// Roam result.
    pub const ROAM: Self = Self(19);
    /// Firmware supplicant.
    pub const PSK_SUP: Self = Self(46);
    /// Virtual interface event.
    pub const IF: Self = Self(54);
    /// Extended scan event.
    pub const ESCAN_RESULT: Self = Self(69);
    /// Association request information elements.
    pub const ASSOC_REQ_IE: Self = Self(87);
    /// Association response information elements.
    pub const ASSOC_RESP_IE: Self = Self(88);
    /// Controlled port event.
    pub const AUTHORIZED: Self = Self(136);
    /// MLO link change.
    pub const MLO_LINK_INFO: Self = Self(203);
}
/// Bit mask for extended `event_msgs_ext` subscriptions, through
/// firmware event 223 (WLC_E_LAST is 218 for this family).
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct Mask(pub [u8; 28]);
impl Mask {
    /// No events.
    pub const EMPTY: Self = Self([0; 28]);
    /// Station association, scanning, power and authentication events.
    pub fn station() -> Self {
        let mut mask = Self::EMPTY;
        for event in [
            Kind::SET_SSID,
            Kind::AUTH,
            Kind::DEAUTH,
            Kind::DEAUTH_IND,
            Kind::ASSOC,
            Kind::REASSOC,
            Kind::DISASSOC,
            Kind::DISASSOC_IND,
            Kind::LINK,
            Kind::ROAM,
            Kind::PSK_SUP,
            Kind::IF,
            Kind::ESCAN_RESULT,
            Kind::ASSOC_REQ_IE,
            Kind::ASSOC_RESP_IE,
            Kind::AUTHORIZED,
            Kind::MLO_LINK_INFO,
        ] {
            mask.0[event.0 as usize / 8] |= 1 << (event.0 % 8);
        }
        mask
    }
    /// Enable or disable one bit.
    pub fn set(&mut self, event: Kind, enabled: bool) -> Result<()> {
        let byte = self.0.get_mut(event.0 as usize / 8).ok_or(Invalid::Event)?;
        let bit = 1 << (event.0 % 8);
        *byte = (*byte & !bit) | (u8::from(enabled) * bit);
        Ok(())
    }
    /// Encode EVENTMSGS_SET_BIT or EVENTMSGS_RESET_BIT. This preserves
    /// subscriptions outside the requested set.
    pub fn encode(self, enable: bool) -> [u8; 32] {
        let mut out = [0; 32];
        out[..4].copy_from_slice(&[1, if enable { 1 } else { 2 }, 28, 0]);
        out[4..].copy_from_slice(&self.0);
        out
    }
}

/// Unpacked `wl_event_msg_t`.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct Event<'a> {
    /// WLC_EVENT_MSG flags.
    pub flags: u16,
    /// Firmware event type.
    pub kind: Kind,
    /// WLC_E_STATUS or event-specific status.
    pub status: u32,
    /// Protocol or firmware reason.
    pub reason: u32,
    /// Authentication algorithm.
    pub auth: u32,
    /// Associated peer address.
    pub peer: MacAddr,
    /// Firmware interface name, trimmed at the first NUL.
    pub name: &'a [u8],
    /// Interface index.
    pub interface: u8,
    /// Configuration index.
    pub bss: u8,
    /// Event-specific data.
    pub data: &'a [u8],
}
impl<'a> Event<'a> {
    /// Parse an event completion after removing PCIe RX headroom.
    /// As in BCMDONGLEHOST, the message data length takes precedence
    /// over the unreliable vendor-extension length. Accept both a
    /// two-byte vendor trailer and a frame stripped of that trailer.
    pub fn parse(bytes: &'a [u8]) -> Result<Self> {
        if bytes.len() < 72
            || bytes.len() > usize::from(u16::MAX)
            || bytes[12..16] != [0x88, 0x6c, 0x80, 1]
            || bytes[18..24] != [0, 0, 0x10, 0x18, 0, 1]
            || bytes[24..26] != [0, 2]
        {
            return Err(Invalid::Event.into());
        }
        let m = &bytes[24..];
        let word = |i| m.u32_at(i).swap_bytes();
        let len = word(20) as usize;
        let (data, pad) = m[48..].split_at_checked(len).ok_or(Invalid::Event)?;
        if !matches!(pad.len(), 0 | 2) {
            return Err(Invalid::Event.into());
        }
        let name = &m[30..46];
        Ok(Self {
            flags: m.u16_at(2).swap_bytes(),
            kind: Kind(word(4)),
            status: word(8),
            reason: word(12),
            auth: word(16),
            peer: MacAddr(m.array_at(24)),
            name: &name[..name.iter().position(|&b| b == 0).unwrap_or(name.len())],
            interface: m[46],
            bss: m[47],
            data,
        })
    }
    /// Decode an IF event.
    pub fn interface_change(self) -> Result<Interface> {
        if self.kind != Kind::IF || self.data.len() < 5 {
            return Err(Invalid::Event.into());
        }
        let d = self.data;
        Ok(Interface {
            interface: d[0],
            operation: d[1],
            flags: d[2],
            bss: d[3],
            role: d[4],
        })
    }
    /// Return partial results or a final scan status. Older firmware
    /// omits the scan identifier from certain terminal events.
    pub fn scan(self) -> Result<ScanEvent<'a>> {
        if self.kind != Kind::ESCAN_RESULT {
            return Err(Invalid::Event.into());
        }
        if self.status == 8 {
            let results = Results::parse(self.data)?;
            if results.len() == 0 {
                return Err(Invalid::Event.into());
            }
            return Ok(ScanEvent::Partial(results));
        }
        let sync = if self.data.is_empty() {
            None
        } else {
            Some(Results::parse(self.data)?.sync)
        };
        Ok(ScanEvent::Done {
            sync,
            status: self.status,
        })
    }
}
/// Virtual interface control event.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct Interface {
    /// Device interface index.
    pub interface: u8,
    /// Add, delete or change (1, 2 or 3).
    pub operation: u8,
    /// WLC_E_IF_FLAGS.
    pub flags: u8,
    /// BSS configuration index.
    pub bss: u8,
    /// WLC_E_IF_ROLE.
    pub role: u8,
}
/// Events completing [`super::scan::Scan`].
#[derive(Debug, Clone, PartialEq, Eq)]
pub enum ScanEvent<'a> {
    /// One or more BSS records.
    Partial(Results<'a>),
    /// Terminal scan status.
    Done {
        /// Matching ID, if sent.
        sync: Option<u16>,
        /// Zero on success, four for an aborted scan.
        status: u32,
    },
}
/// Link state reported by firmware. Authorization of the network port
/// remains a separate decision by the supplicant.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct Link {
    interface: u8,
    bss: u8,
    peer: Option<MacAddr>,
    keyed: bool,
}
impl Link {
    /// Disconnected station on this firmware interface.
    pub const fn new(interface: u8, bss: u8) -> Self {
        Self {
            interface,
            bss,
            peer: None,
            keyed: false,
        }
    }
    /// Current peer, if associated.
    pub const fn peer(&self) -> Option<MacAddr> {
        self.peer
    }
    /// Firmware has explicitly reported key establishment.
    pub const fn keyed(&self) -> bool {
        self.keyed
    }
    /// Fold a firmware event, ignoring unrelated stations. Return
    /// whether the reported state changed.
    /// linux: `wl_cfg80211.c` wl_is_linkup and wl_is_linkdown.
    pub fn apply(&mut self, event: Event<'_>) -> bool {
        if self.interface != event.interface || self.bss != event.bss {
            return false;
        }
        let before = *self;
        let active = event.status == 0;
        match event.kind {
            Kind::LINK if event.flags & 1 == 0 => {
                self.peer = None;
                self.keyed = false;
            }
            Kind::DEAUTH | Kind::DEAUTH_IND | Kind::DISASSOC | Kind::DISASSOC_IND
                if self.peer == Some(event.peer) || !event.peer.is_valid() =>
            {
                self.peer = None;
                self.keyed = false;
            }
            Kind::LINK | Kind::ROAM | Kind::SET_SSID
                if active && event.peer.is_valid() && self.peer != Some(event.peer) =>
            {
                self.peer = Some(event.peer);
                self.keyed = false;
            }
            Kind::PSK_SUP if self.peer == Some(event.peer) => self.keyed = event.status == 6,
            _ => {}
        }
        *self != before
    }
}
