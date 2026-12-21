//! Wi-Fi Direct Group Owner negotiation. Only the three addressed
//! Public Action bodies for a mutually approved push-button method are
//! encoded here. Device approval, allowed channels, discovery, timers
//! and provisioning belong to the caller.
//!
//! AOSP: external/wpa_supplicant_8/src/p2p/p2p_go_neg.c p2p_go_det,
//! p2p_build_go_neg_req, p2p_build_go_neg_resp, p2p_build_go_neg_conf
//! and p2p_build.c p2p_buf_add_* and p2p_build_wps_ie.
mod decode;
mod encode;
#[cfg(kani)]
mod proofs;
pub use decode::{Message, discovery};

use crate::{Band, Channel, Error, Result};

const PREFIX: [u8; 6] = [4, 9, 0x50, 0x6f, 0x9a, 9];
const WPS: [u8; 4] = [0x00, 0x50, 0xf2, 4];
const STATUS: u8 = 0;
const CAPABILITY: u8 = 2;
const INTENT: u8 = 4;
const TIMEOUT: u8 = 5;
const LISTEN: u8 = 6;
const INTENDED: u8 = 9;
const CHANNELS: u8 = 11;
const DEVICE: u8 = 13;
const GROUP: u8 = 15;
const OPERATING: u8 = 17;

/// Group Owner negotiation message.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
#[repr(u8)]
pub enum Kind {
    /// Propose a group and a preferred owner.
    Request,
    /// Answer the requesting device using its dialog token.
    Response,
    /// Confirm the chosen owner and operating channel.
    Confirmation,
}

/// Parameters for one approved negotiation. Both peers must support
/// push-button provisioning. No persistent group or cross-connection
/// capability is advertised.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Profile<'a> {
    /// Local P2P device address.
    pub device: [u8; 6],
    /// Intended local group interface address.
    pub interface: [u8; 6],
    /// WPS device category and subcategory.
    pub device_type: [u16; 2],
    /// UTF-8 device name, one to 32 octets.
    pub name: &'a str,
    /// Host-selected DIRECT-xx SSID to use if elected group owner.
    pub ssid: &'a [u8],
    /// Preference to be group owner in the interval 0 to 15.
    pub intent: u8,
    /// Configuration timeouts for owner and client in 10 ms units.
    pub timeout: [u8; 2],
    /// Two-letter country code. Global operating classes are used.
    pub country: [u8; 2],
    /// Device's listen channel, 1, 6 or 11 in the 2.4 GHz band.
    pub listen: Channel,
    /// Host-approved 20 MHz channel for the group.
    pub operating: Channel,
}

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
struct Name {
    bytes: [u8; 32],
    len: u8,
}
impl Name {
    fn new(value: &[u8]) -> Result<Self> {
        let mut bytes = [0; 32];
        bytes
            .get_mut(..value.len())
            .ok_or(Error::Malformed)?
            .copy_from_slice(value);
        Ok(Self {
            bytes,
            len: value.len() as u8,
        })
    }
    fn group(value: &[u8]) -> Result<Self> {
        if !value.starts_with(b"DIRECT-")
            || !value
                .get(7..9)
                .is_some_and(|s| s.iter().all(u8::is_ascii_alphanumeric))
        {
            return Err(Error::Malformed);
        }
        Self::new(value)
    }
    fn as_bytes(&self) -> &[u8] {
        &self.bytes[..usize::from(self.len)]
    }
}

fn valid(address: [u8; 6]) -> bool {
    address[0] & 1 == 0 && address != [0; 6]
}

// Global 20 MHz operating classes, including the overlap of 124 and
// 125. One bit per (class, channel), independent of list order.
const fn slot(class: u8, channel: u8) -> Option<u8> {
    match (class, channel) {
        (81, 1..=13) => Some(channel - 1),
        (115, 36..=48) if channel.is_multiple_of(4) => Some(13 + (channel - 36) / 4),
        (118, 52..=64) if channel.is_multiple_of(4) => Some(17 + (channel - 52) / 4),
        (121, 100..=144) if channel.is_multiple_of(4) => Some(21 + (channel - 100) / 4),
        (124, 149..=161) if channel % 4 == 1 => Some(33 + (channel - 149) / 4),
        (125, 149..=177) if channel % 4 == 1 => Some(37 + (channel - 149) / 4),
        _ => None,
    }
}
fn class(channel: Channel) -> Result<u8> {
    let n = channel.number();
    let code = match (channel.band(), n) {
        (Band::Ghz2, _) => 81,
        (Band::Ghz5, 36..=48) => 115,
        (Band::Ghz5, 52..=64) => 118,
        (Band::Ghz5, 100..=144) => 121,
        (Band::Ghz5, 149..=161) => 124,
        (Band::Ghz5, 165..=177) => 125,
        _ => return Err(Error::Unsupported),
    };
    slot(code, n).ok_or(Error::Unsupported)?;
    Ok(code)
}
fn choose(own: u8, peer: u8) -> Result<bool> {
    let other = peer >> 1;
    if own > 15 || other > 15 || (own == 15 && other == 15) {
        return Err(Error::Malformed);
    }
    Ok(own > other || (own == other && peer & 1 == 0))
}

/// Result after both parties agree. Provisioning is still required.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Group {
    owner: [u8; 6],
    peer_interface: [u8; 6],
    channel: Channel,
    ssid: Name,
}
impl Group {
    /// Elected owner's device address.
    pub const fn owner(&self) -> [u8; 6] {
        self.owner
    }
    /// Peer address on the agreed group.
    pub const fn peer_interface(&self) -> [u8; 6] {
        self.peer_interface
    }
    /// Selected operating channel.
    pub const fn channel(&self) -> Channel {
        self.channel
    }
    /// Group SSID selected by the elected owner.
    pub fn ssid(&self) -> &[u8] {
        self.ssid.as_bytes()
    }
}

/// An encoded or encodable step of one negotiation. The receiver
/// checks the source address, destination, BSSID and conversation
/// channel in the surrounding transport before processing any reply.
/// Only advance after successful delivery of the previous message.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Action {
    device: [u8; 6],
    interface: [u8; 6],
    device_type: [u16; 2],
    name: Name,
    timeout: [u8; 2],
    country: [u8; 2],
    listen: u8,
    class: u8,
    token: u8,
    intent: u8,
    peer: [u8; 6],
    kind: Kind,
    group: Group,
}

impl Action {
    /// Construct a request for a previously discovered, consenting peer.
    /// Select a fresh nonzero token and alternate the tie breaker on
    /// subsequent requests to that peer.
    pub fn request(profile: Profile<'_>, peer: [u8; 6], token: u8, tie: bool) -> Result<Self> {
        let p = profile;
        if !valid(peer)
            || !valid(p.device)
            || !valid(p.interface)
            || [p.device, p.interface].contains(&peer)
            || p.name.is_empty()
            || p.name.contains('\0')
            || p.device_type.contains(&0)
            || p.intent > 15
            || token == 0
            || !p.country.iter().all(u8::is_ascii_uppercase)
            || p.listen.band() != Band::Ghz2
            || !matches!(p.listen.number(), 1 | 6 | 11)
        {
            return Err(Error::Malformed);
        }
        Ok(Self {
            device: p.device,
            interface: p.interface,
            device_type: p.device_type,
            name: Name::new(p.name.as_bytes())?,
            timeout: p.timeout,
            country: p.country,
            listen: p.listen.number(),
            class: class(p.operating)?,
            token,
            intent: (p.intent << 1) | u8::from(tie),
            peer,
            kind: Kind::Request,
            group: Group {
                owner: p.device,
                peer_interface: [0; 6],
                channel: p.operating,
                ssid: Name::group(p.ssid)?,
            },
        })
    }
    /// Respond to an approved request. Both parties must offer a common
    /// channel and compatible intents.
    pub fn response(profile: Profile<'_>, peer: [u8; 6], request: Message) -> Result<Self> {
        if request.kind != Kind::Request || request.group.is_some() {
            return Err(Error::Malformed);
        }
        let mut tx = Self::request(profile, peer, request.token, request.intent & 1 == 0)?;
        tx.elect(request)?;
        tx.kind = Kind::Response;
        Ok(tx)
    }
    /// Confirm a successful response to this request, checking the peer,
    /// tie breaker, token, operating channel and owner's group ID.
    pub fn confirm(mut self, response: Message) -> Result<Self> {
        if self.kind != Kind::Request
            || response.kind != Kind::Response
            || self.token != response.token
            || (self.intent ^ response.intent) & 1 == 0
        {
            return Err(Error::Malformed);
        }
        self.elect(response)?;
        self.check_group(response)?;
        self.kind = Kind::Confirmation;
        Ok(self)
    }
    /// Responder's group after receiving the matching confirmation.
    pub fn accepted(mut self, confirmation: Message) -> Result<Group> {
        if self.kind != Kind::Response
            || confirmation.kind != Kind::Confirmation
            || self.token != confirmation.token
            || !self.common(confirmation)
            || confirmation.operating.is_none()
        {
            return Err(Error::Malformed);
        }
        self.check_group(confirmation)?;
        Ok(self.group)
    }
    /// Initiator's group. Use only after the confirmation was delivered.
    pub fn confirmed(&self) -> Option<Group> {
        (self.kind == Kind::Confirmation).then_some(self.group)
    }
    fn elect(&mut self, offer: Message) -> Result<()> {
        if !self.common(offer)
            || self.peer != offer.device
            || [self.device, self.interface].contains(&offer.interface)
        {
            return Err(Error::Malformed);
        }
        self.group.peer_interface = offer.interface;
        if !choose(self.intent >> 1, offer.intent)? {
            self.group.owner = self.peer;
        }
        Ok(())
    }
    fn common(&self, message: Message) -> bool {
        message.status == 0
            && slot(self.class, self.group.channel.number())
                .is_some_and(|i| message.channels & (1u64 << i) != 0)
    }
    fn check_group(&mut self, answer: Message) -> Result<()> {
        let selected = [self.class, self.group.channel.number()];
        if self.group.owner == self.peer {
            let Some((owner, ssid)) = answer.group else {
                return Err(Error::Malformed);
            };
            if self.peer != owner || answer.operating != Some(selected) {
                return Err(Error::Malformed);
            }
            self.group.ssid = ssid;
        } else if answer.group.is_some()
            || (answer.kind == Kind::Confirmation && answer.operating != Some(selected))
        {
            return Err(Error::Malformed);
        }
        Ok(())
    }
    /// Message being transmitted.
    pub const fn kind(&self) -> Kind {
        self.kind
    }
    /// Dialog token used by all three messages.
    pub const fn token(&self) -> u8 {
        self.token
    }
    /// Device P2P address.
    pub const fn device(&self) -> [u8; 6] {
        self.device
    }
    /// Local group interface address.
    pub const fn interface(&self) -> [u8; 6] {
        self.interface
    }
    /// Destination P2P address.
    pub const fn peer(&self) -> [u8; 6] {
        self.peer
    }
    /// BSSID field of the Action management frame.
    pub fn bssid(&self) -> [u8; 6] {
        if self.kind == Kind::Response {
            self.device
        } else {
            self.peer
        }
    }
}
