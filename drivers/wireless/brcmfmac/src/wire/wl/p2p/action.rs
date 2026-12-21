//! Group Owner negotiation over the Discovery BSS.
//!
//! linux: `include/wlioctl.h` wl_af_params_v1_t, wl_af_params_v2_t,
//! `wl_cfgp2p.c` wl_cfgp2p_tx_action_frame, wl_cfgp2p_action_tx_complete,
//! `wl_cfg80211.c` wl_cfg80211_actframe_fillup_v2.
//! DHD uses the discovery device address already programmed on this BSS.
use super::{
    Event, Frame, Invalid, Kind, MacAddr, Result, channel,
    scan::{half, word},
};
use wlan::{
    Band, Definition, Width,
    p2p::{self, Action, Message},
};

/// Fixed storage used by the original actframe interface, including
/// the 1800-byte inline action record.
pub const V1_BYTES: usize = 1828;
/// Sufficient for any supported negotiation in the variable format.
pub const V2_BYTES: usize = 52 + 192;

/// Firmware envelope and channel encoding. Query on the primary
/// interface after every firmware boot.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Format {
    variable: bool,
    chanspec: bool,
}
impl Format {
    /// Use the WLC interface major version and the actframe major
    /// version. Supply `None` only for BCME_UNSUPPORTED on actframe_ver.
    pub fn new(wlc: u16, action: Option<u16>) -> Result<Self> {
        if wlc == 0 || !matches!(action, None | Some(2)) {
            return Err(crate::Unsupported::Direct.into());
        }
        Ok(Self {
            variable: action.is_some(),
            chanspec: wlc >= 14,
        })
    }
    pub(crate) const fn extent(self, n: usize) -> Option<usize> {
        if n == 0 || n > 1800 {
            return None;
        }
        Some(if self.variable { 52 + n } else { V1_BYTES })
    }
    /// Encode one typed negotiation step. The controller allocates a
    /// nonzero packet ID and awaits both TX and dwell completion.
    /// `channel` is the approved exchange channel, independent of
    /// the eventual group channel.
    pub fn encode(
        self,
        message: &Action,
        channel: Definition,
        packet: u32,
        out: &mut [u8],
    ) -> Result<usize> {
        if packet == 0 || channel.width() != Width::Mhz20 || channel.primary().band() == Band::Ghz6
        {
            return Err(Invalid::Command.into());
        }
        let ch = if self.chanspec {
            channel::encode(channel)?
        } else {
            u16::from(channel.primary().number())
        };
        // wl_cfgp2p_configure_action_frame, WL_MED_DWELL_TIME and
        // WL_MIN_DWELL_TIME in wl_cfg80211.h. The radio may return early.
        let dwell = match message.kind() {
            p2p::Kind::Request => 400,
            p2p::Kind::Response => 500,
            p2p::Kind::Confirmation => 100,
        };
        let mut body = [0; 192];
        let n = message.encode(&mut body).map_err(|_| Invalid::Command)?;
        let total = self.extent(n).ok_or(Invalid::Command)?;
        let dst = out.get_mut(..total).ok_or(Invalid::Command)?;
        dst.fill(0);
        let offset = if self.variable {
            half(dst, 0, 2);
            half(dst, 2, total as u16);
            4
        } else {
            0
        };
        word(dst, offset, u32::from(ch));
        word(dst, offset + 4, dwell);
        dst[offset + 8..offset + 14].copy_from_slice(&message.bssid());
        let tx = &mut dst[offset + 16..];
        let at = if self.variable {
            // DHD leaves the inner version, random MAC and flags zero.
            half(tx, 2, (32 + n) as u16);
            half(tx, 4, 32);
            tx[6..12].copy_from_slice(&message.peer());
            word(tx, 12, packet);
            half(tx, 30, n as u16);
            32
        } else {
            tx[..6].copy_from_slice(&message.peer());
            half(tx, 6, n as u16);
            word(tx, 8, packet);
            12
        };
        tx[at..at + n].copy_from_slice(&body[..n]);
        Ok(total)
    }
}

/// A previously agreed device seen during the current discovery.
/// This only checks the advertised identity and method. The host is
/// responsible for authorization, choosing fresh scan IDs and checking
/// scan completion. The controller verifies the current scan and BSS.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Candidate {
    pub(crate) bss: u8,
    pub(crate) sync: u16,
    peer: MacAddr,
    channel: Definition,
}
impl Candidate {
    /// Require the known peer to advertise a new P2P device, with a
    /// discovery SSID and push-button support, on its current channel.
    pub fn approved(event: Event<'_>, peer: MacAddr) -> Result<Self> {
        if event.interface != 0 || event.bss == 0 || !peer.is_valid() {
            return Err(Invalid::Event.into());
        }
        let crate::wire::wl::event::ScanEvent::Partial(results) = event.scan()? else {
            return Err(Invalid::Event.into());
        };
        let sync = results.sync;
        let mut matches = results.filter(|v| v.bssid == peer);
        let bss = matches.next().ok_or(Invalid::Event)?;
        if matches.next().is_some()
            || bss.ssid != b"DIRECT-"
            || p2p::discovery(bss.ies).map_err(|_| Invalid::Event)? != Some(peer.0)
        {
            return Err(Invalid::Event.into());
        }
        let channel = Definition::single(bss.channel.primary()).ok_or(Invalid::Channel)?;
        Ok(Self {
            peer,
            channel,
            sync,
            bss: event.bss,
        })
    }
    /// Approved device address.
    pub const fn peer(self) -> MacAddr {
        self.peer
    }
    /// Exchange channel. Apply local radio and regulatory restrictions.
    pub const fn channel(self) -> Definition {
        self.channel
    }
}

/// An incoming GO negotiation step, copied out of the event buffer.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Incoming {
    bss: u8,
    addresses: Option<(MacAddr, MacAddr)>,
    peer: MacAddr,
    channel: Definition,
    message: Message,
}
impl Incoming {
    /// Ignore other management operations. Validate every field needed
    /// to act on a successful message before handing it to the caller.
    pub fn parse(event: Event<'_>) -> Result<Option<Self>> {
        if event.kind != Kind::ACTION_RX || event.interface != 0 || event.bss == 0 {
            return Ok(None);
        }
        let frame = Frame::parse(event)?.ok_or(Invalid::Event)?;
        let Some(message) = Message::parse(frame.body).map_err(|_| Invalid::Event)? else {
            return Ok(None);
        };
        if !event.peer.is_valid() || message.device().is_some_and(|d| d != event.peer.0) {
            return Err(Invalid::Event.into());
        }
        Ok(Some(Self {
            bss: event.bss,
            addresses: frame.addresses,
            peer: event.peer,
            channel: Definition::single(frame.channel.primary()).ok_or(Invalid::Channel)?,
            message,
        }))
    }
    /// Source address.
    pub const fn peer(&self) -> MacAddr {
        self.peer
    }
    /// Exchange channel.
    pub const fn channel(&self) -> Definition {
        self.channel
    }
    /// Validated protocol body.
    pub const fn message(&self) -> Message {
        self.message
    }
    /// Check the discovery BSS and approved sender. Older firmware
    /// omits the destination and BSSID. Version 3 reports both.
    pub fn matches(&self, bss: u8, local: MacAddr, peer: MacAddr) -> bool {
        let bssid = if self.message.kind() == p2p::Kind::Response {
            peer
        } else {
            local
        };
        self.peer == peer
            && self.bss == bss
            && peer != local
            && self.addresses.is_none_or(|pair| pair == (local, bssid))
    }
}

/// Transmit acknowledgement and separate channel-release notification.
/// The public driver ABI has no guaranteed host cookie in these events.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Delivery {
    pub(crate) bss: u8,
    pub(crate) peer: MacAddr,
    pub(crate) status: Option<u32>,
}
impl Delivery {
    pub(super) fn parse(event: Event<'_>) -> Option<Self> {
        if event.interface != 0 || event.bss == 0 {
            return None;
        }
        let status = match event.kind {
            Kind::ACTION_COMPLETE => Some(event.status),
            Kind::ACTION_RELEASED => None,
            _ => return None,
        };
        Some(Self {
            bss: event.bss,
            peer: event.peer,
            status,
        })
    }
}
