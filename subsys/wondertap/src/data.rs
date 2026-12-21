//! IBSS QoS data submission and receive filtering.
//!
//! linux: `wonder/mac80211.c` wonder_tx, wonder_wake_tx_queue,
//! wonder_rx_adhoc_handler and wonder_80211_common_filter.
//! `bcm4390/dhd_linux_rx.c` dhd_rx_mon_pkt.
use crate::{Binding, Controller, Fault, Features, Invalid, Profile, Result, Unsupported};
use core::time::Duration;
use eth::{MacAddr, crc};
use hw::time::us;
use wlan::{
    frame::{Aggregate, Data},
    radiotap::{Flags, Packet, Status},
};

/// Three-address QoS header, excluding the radiotap envelope.
pub const QOS: usize = 26;
/// Maximum unfragmented MSDU.
pub const MSDU: usize = 2304;
/// Maximum MPDU minus the QoS header and FCS.
pub const AGGREGATE: usize = 11_454 - QOS - 4;

/// Host A-MSDU batching policy.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct Batch {
    /// Above this byte count submit immediately.
    pub threshold: usize,
    /// Maximum delay from the first packet on an empty queue.
    pub delay: Duration,
}
impl Batch {
    /// wonder_mac80211_init defaults.
    pub const LINUX: Self = Self {
        threshold: 8000,
        delay: us(3000),
    };
    /// Time until the queue should be flushed.
    #[must_use]
    pub fn remaining(self, profile: Profile, queued: usize, elapsed: Duration) -> Duration {
        if queued > self.threshold || !profile.features.contains(Features::AMSDU) {
            Duration::ZERO
        } else {
            self.delay.saturating_sub(elapsed)
        }
    }
}
/// Checked header paired with the bytes that must be mapped as payload.
/// The provider must use this exact binding for transmission.
#[derive(Debug)]
pub struct Tx<'a> {
    binding: Binding,
    header: [u8; QOS],
    body: &'a [u8],
    destination: MacAddr,
}
impl<'a> Tx<'a> {
    /// Virtual interface generation.
    #[must_use]
    pub const fn binding(&self) -> Binding {
        self.binding
    }
    /// Checked QoS data header for native provider descriptors.
    #[must_use]
    pub const fn header(&self) -> &[u8; QOS] {
        &self.header
    }
    /// LLC or A-MSDU data, immediately following the QoS header on air.
    #[must_use]
    pub const fn body(&self) -> &'a [u8] {
        self.body
    }
    /// Peer or group address.
    #[must_use]
    pub const fn destination(&self) -> MacAddr {
        self.destination
    }
    /// Traffic identifier, zero through fifteen.
    #[must_use]
    pub const fn tid(&self) -> u8 {
        self.header[24] & 15
    }
    /// A-MSDU presence bit.
    #[must_use]
    pub const fn aggregated(&self) -> bool {
        self.header[24] & 0x80 != 0
    }
    /// ABI of `wonder_txd`, stored separately from the packet.
    #[must_use]
    pub const fn metadata(&self) -> [u8; 4] {
        [!self.destination.is_multicast() as u8, 8, self.tid(), 0]
    }
    /// Nine-byte radiotap envelope used by providers taking the whole
    /// packet. The flags byte, present words and padding are initialized.
    #[must_use]
    pub fn prefix(&self) -> [u8; 9 + QOS] {
        let mut bytes = [0; 9 + QOS];
        bytes[2] = 9;
        bytes[4] = 2;
        bytes[9..].copy_from_slice(&self.header);
        bytes
    }
}

pub(crate) fn next_sequence(prev: u16) -> u16 {
    prev.wrapping_add(1) & 0xfff
}
fn aggregate(body: &[u8], destination: MacAddr, source: MacAddr) -> bool {
    body.len() <= AGGREGATE
        && Aggregate::new(body).is_ok_and(|mut parts| {
            parts.all(|m| {
                m.destination == destination.0 && m.source == source.0 && m.body.len() <= MSDU
            })
        })
}
impl Controller {
    /// Prepare local QoS data and advance the selected sequence counter.
    /// Each aggregate subframe must name the same sender and peer.
    /// For an aggregate, the host additionally enforces negotiated peer
    /// limits and the provider's DMA size.
    pub fn transmit<'a>(
        &mut self,
        destination: MacAddr,
        tid: u8,
        body: &'a [u8],
        aggregated: bool,
    ) -> Result<Tx<'a>> {
        let (binding, profile) = self.active()?;
        if destination.is_zero() || destination == profile.mac || destination == profile.bssid {
            return Err(Invalid::Address.into());
        }
        if aggregated {
            if !profile.features.contains(Features::AMSDU) {
                return Err(Unsupported::Feature.into());
            }
            if destination.is_multicast() || !aggregate(body, destination, profile.mac) {
                return Err(Invalid::Aggregate.into());
            }
        } else if body.is_empty() || body.len() > MSDU {
            return Err(Invalid::Length.into());
        }
        let sequence = self
            .sequences
            .get_mut(usize::from(tid))
            .ok_or(Invalid::Tid)?;
        let mut header = [0; QOS];
        header[0] = 0x88;
        header[4..10].copy_from_slice(&destination.0);
        header[10..16].copy_from_slice(&profile.mac.0);
        header[16..22].copy_from_slice(&profile.bssid.0);
        header[22..24].copy_from_slice(&(*sequence << 4).to_le_bytes());
        header[24] = tid | (u8::from(aggregated) << 7);
        *sequence = next_sequence(*sequence);
        Ok(Tx {
            binding,
            header,
            body,
            destination,
        })
    }
}

/// Firmware packet split across consecutive receive buffers. These are
/// independent of the MAC fragmentation mechanism.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
#[repr(u8)]
pub enum Fragment {
    /// Whole packet.
    Single = 0,
    /// Start of a chain, replacing any incomplete chain.
    First = 1,
    /// Continuation.
    Middle = 2,
    /// Final portion.
    Last = 3,
}
/// Filtered clear data or a protected MPDU awaiting host verification.
#[derive(Debug, Clone, Copy)]
pub struct Received<'a> {
    packet: Packet<'a>,
    source: MacAddr,
    destination: MacAddr,
    profile: Profile,
}
impl<'a> Received<'a> {
    /// Receive metadata, header, on-air body and optional FCS.
    #[must_use]
    pub const fn packet(&self) -> Packet<'a> {
        self.packet
    }
    /// IBSS sender to authorize.
    #[must_use]
    pub const fn source(&self) -> MacAddr {
        self.source
    }
    /// Local or group address.
    #[must_use]
    pub const fn destination(&self) -> MacAddr {
        self.destination
    }
    /// Obtain unprotected data. For a protected MPDU, first verify
    /// keys, replay protection and integrity, then call
    /// [`Self::authenticated`] with the resulting plaintext.
    pub fn clear(&self) -> Result<Data<'a>> {
        if self.packet.frame.control().protected() || self.packet.status.flags.contains(Flags::WEP)
        {
            return Err(Fault::Integrity.into());
        }
        self.authenticated(self.packet.frame.payload())
    }
    /// Decode host-verified plaintext using the received QoS flags.
    /// Validate all inner addresses and lengths before delivery.
    pub fn authenticated<'b>(&self, body: &'b [u8]) -> Result<Data<'b>> {
        if self.packet.frame.qos().is_some_and(|q| q & 0x80 != 0) {
            if !self.profile.features.contains(Features::AMSDU)
                || self.destination.is_multicast()
                || !aggregate(body, self.destination, self.source)
            {
                return Err(Fault::Packet.into());
            }
            return Ok(Data::Aggregate(
                Aggregate::new(body).map_err(|_| Fault::Packet)?,
            ));
        }
        if body.is_empty() || body.len() > MSDU {
            return Err(Fault::Packet.into());
        }
        Ok(Data::Single(wlan::frame::Msdu {
            destination: self.destination.0,
            source: self.source.0,
            body,
        }))
    }
}

fn parse(profile: Profile, bytes: &[u8], fcs: bool) -> Result<Received<'_>> {
    let (mut status, body) = Status::parse(bytes).map_err(|_| Fault::Packet)?;
    if fcs {
        status.flags |= Flags::FCS;
    }
    if status.corrupt() {
        return Err(Fault::Integrity.into());
    }
    if status
        .frequency
        .is_some_and(|mhz| mhz != profile.channel.primary().mhz())
    {
        return Err(Fault::Filtered.into());
    }
    let packet = Packet::from_status(status, body).map_err(|_| Fault::Packet)?;
    let frame = packet.frame;
    let fc = frame.control();
    if fc.kind() != 2
        || !matches!(fc.subtype(), 0 | 8)
        || fc.distribution() != 0
        || frame.bssid() != Some(profile.bssid.0)
    {
        return Err(Fault::Filtered.into());
    }
    if fc.0 & 0x400 != 0
        || frame.sequence().is_none_or(|(_, frag)| frag != 0)
        || frame.payload().is_empty()
        || frame.payload().len() > 11_454 - 4 - frame.header().len()
    {
        return Err(Fault::Packet.into());
    }
    let (dst, src) = frame.addresses().ok_or(Fault::Packet)?;
    let (source, destination) = (MacAddr(src), MacAddr(dst));
    if !source.is_valid()
        || source == profile.mac
        || source == profile.bssid
        || (destination != profile.mac && !destination.is_multicast())
    {
        return Err(Fault::Filtered.into());
    }
    if let Some(expected) = packet.fcs {
        let actual = !crc::crc32_le(crc::ether_crc_le(frame.header()), frame.payload());
        if expected != actual {
            return Err(Fault::Integrity.into());
        }
    }
    let rx = Received {
        packet,
        source,
        destination,
        profile,
    };
    if !fc.protected() && !status.flags.contains(Flags::WEP) {
        rx.clear()?;
    }
    Ok(rx)
}
/// Ordered receive reassembly in caller storage. A complete single
/// packet is decoded in place without touching scratch space.
#[derive(Debug)]
pub struct Receiver<'a> {
    scratch: &'a mut [u8],
    used: usize,
    binding: Option<Binding>,
    fcs: bool,
}
impl<'a> Receiver<'a> {
    /// Trust radiotap flags to indicate a trailing FCS.
    pub const fn new(scratch: &'a mut [u8]) -> Self {
        Self {
            scratch,
            used: 0,
            binding: None,
            fcs: false,
        }
    }
    /// Also require FCS on firmware that omits the flag. Set this for
    /// providers guaranteeing RX_INCLUDES_FCS.
    #[must_use]
    pub const fn with_fcs(mut self) -> Self {
        self.fcs = true;
        self
    }
    /// Discard any incomplete MPDU following loss or reset.
    pub fn discard(&mut self) {
        self.used = 0;
        self.binding = None;
    }
    /// Number of bytes retained from the previous segments.
    #[must_use]
    pub const fn buffered(&self) -> usize {
        self.used
    }
    /// Process one ordered completion. The input binding is captured
    /// at queue ownership transfer. A stale generation cannot complete
    /// a packet on a reopened interface.
    pub fn push<'b>(
        &'b mut self,
        tap: &Controller,
        binding: Binding,
        part: Fragment,
        bytes: &'b [u8],
    ) -> Result<Option<Received<'b>>> {
        let (active, profile) = tap.active()?;
        if active != binding {
            return Err(Invalid::Binding.into());
        }
        if matches!(part, Fragment::Single | Fragment::First) {
            self.discard();
        }
        if bytes.is_empty() {
            self.discard();
            return Err(Fault::Fragment.into());
        }
        if part == Fragment::Single {
            return parse(profile, bytes, self.fcs).map(Some);
        }
        if part == Fragment::First {
            self.binding = Some(binding);
        } else if self.binding != Some(binding) {
            self.discard();
            return Err(Fault::Fragment.into());
        }
        if bytes.len() > self.scratch.len() - self.used {
            self.discard();
            return Err(Invalid::Length.into());
        }
        let end = self.used + bytes.len();
        self.scratch[self.used..end].copy_from_slice(bytes);
        if part == Fragment::Last {
            self.discard();
            return parse(profile, &self.scratch[..end], self.fcs).map(Some);
        }
        self.used = end;
        Ok(None)
    }
}
