//! Asynchronous NAN events. linux: `wl_cfgnan.c`
//! wl_cfgnan_notify_nan_status, wl_cfgnan_parse_sd_attr_data and
//! wl_nan_dp_cmn_event_data. The WLC event reason selects the subtype.
mod message;
use super::{Instance, xtlv};
use crate::{
    Invalid, Result,
    wire::wl::event::{Event, Kind, Mask},
};
use eth::MacAddr;
use hw::ByteSource;
pub use message::{Attribute, Attributes, Descriptor, Message};

impl Kind {
    /// Legacy NAN notification.
    pub const NAN: Self = Self(100);
    /// Critical NAN notification.
    pub const NAN_CRITICAL: Self = Self(158);
    /// Non-critical NAN notification.
    pub const NAN_NON_CRITICAL: Self = Self(159);
}
impl Mask {
    /// Outer WLC events for NAN. The inner [`Events`] mask selects
    /// individual notifications.
    pub fn nan() -> Self {
        let mut mask = Self::EMPTY;
        for event in [Kind::NAN, Kind::NAN_CRITICAL, Kind::NAN_NON_CRITICAL] {
            mask.0[event.0 as usize / 8] |= 1 << (event.0 % 8);
        }
        mask
    }
}

/// Version 1 extended mask. Event numbers are one-based.
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq)]
pub struct Events(pub [u8; 16]);
impl Events {
    /// Subscribe to cluster status, discovery, follow-ups, data path
    /// establishment and teardown, expiry and suspension.
    pub fn discovery() -> Self {
        let mut mask = Self::default();
        for index in [0, 2, 4, 6, 7, 9, 10, 19, 20, 22, 30, 45, 55] {
            mask.0[index / 8] |= 1 << (index % 8);
        }
        mask
    }
    /// Update one reason, numbered 1 through 128.
    pub fn set(&mut self, reason: u32, enabled: bool) -> Result<()> {
        let bit = reason.checked_sub(1).ok_or(Invalid::Event)?;
        let v = self.0.get_mut(bit as usize / 8).ok_or(Invalid::Event)?;
        if enabled {
            *v |= 1 << (bit % 8);
        } else {
            *v &= !(1 << (bit % 8));
        }
        Ok(())
    }
    /// Is the given reason enabled?
    #[must_use]
    pub fn contains(self, reason: u32) -> bool {
        (1..=128).contains(&reason)
            && self.0[(reason - 1) as usize / 8] & (1 << ((reason - 1) % 8)) != 0
    }
}

fn mac(data: &[u8], at: usize) -> Result<MacAddr> {
    Ok(MacAddr(
        data.get(at..at + 6)
            .ok_or(Invalid::Event)?
            .try_into()
            .map_err(|_| Invalid::Event)?,
    ))
}

fn select(mut data: &[u8], id: u16, padded: bool) -> Result<Option<&[u8]>> {
    let mut value = None;
    while !data.is_empty() {
        let (kind, v, tail) = xtlv(data, padded).ok_or(Invalid::Event)?;
        if kind == id && value.replace(v).is_some() {
            return Err(Invalid::Event.into());
        }
        data = tail;
    }
    Ok(value)
}

fn field(data: &[u8], id: u16, padded: bool) -> Result<&[u8]> {
    select(data, id, padded)?.ok_or(Invalid::Event.into())
}

/// Cluster creation, merge or role update.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Cluster {
    /// Local NAN management address.
    pub address: MacAddr,
    /// Firmware enabled state.
    pub enabled: bool,
    /// Master election role.
    pub role: u8,
    /// Cluster identifier.
    pub id: [u8; 6],
    /// Selected social channels.
    pub channels: [u8; 2],
    /// Firmware cluster TSF.
    pub tsf: u64,
    /// Hop count.
    pub hops: u8,
}
impl Cluster {
    fn parse(data: &[u8]) -> Result<Self> {
        let v = field(data, 0x0105, true)?;
        if v.len() < 60 || v[6] > 1 || usize::from(v.u16_at(58)) > v.len() - 60 {
            return Err(Invalid::Event.into());
        }
        Ok(Self {
            address: mac(v, 0)?,
            enabled: v[6] != 0,
            role: v[7],
            id: mac(v, 8)?.0,
            channels: [v[14], v[15]],
            tsf: u64::from(v.u32_at(36)) << 32 | u64::from(v.u32_at(40)),
            hops: v[45],
        })
    }
}

/// Service termination, including the final firmware frame count.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Termination {
    /// Local instance.
    pub id: u8,
    /// Publication or subscription.
    pub service: Instance,
    /// Timeout, cancellation or firmware reason.
    pub reason: u8,
    /// Frames sent.
    pub frames: u32,
}

/// Follow-up or other NAN frame transmit completion.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Status {
    /// Host sequence of the request.
    pub token: u16,
    /// Frame type.
    pub frame: u8,
    /// Firmware transmit status.
    pub success: bool,
    /// Firmware reason.
    pub reason: u8,
    /// Optional local and peer service instances.
    pub instances: Option<(u8, u8)>,
}
impl Status {
    fn parse(data: &[u8]) -> Result<Self> {
        let body = field(data, 0x0134, true)?;
        let (v, rest) = body.split_at_checked(8).ok_or(Invalid::Event)?;
        if v[0] > 1 || usize::from(v.u16_at(6)) != rest.len() {
            return Err(Invalid::Event.into());
        }
        let instances = match select(rest, 0x030b, true)? {
            Some([local, remote, ..]) => Some((*local, *remote)),
            None => None,
            _ => return Err(Invalid::Event.into()),
        };
        Ok(Self {
            token: v.u16_at(2),
            frame: v[4],
            success: v[0] == 1,
            reason: v[1],
            instances,
        })
    }
}

/// Iterator of expired matches as local ID, peer ID and peer address.
#[derive(Clone, Debug, PartialEq, Eq)]
pub struct Expired<'a>(&'a [u8]);
impl Iterator for Expired<'_> {
    type Item = (u8, u8, MacAddr);
    fn next(&mut self) -> Option<Self::Item> {
        let (v, next) = self.0.split_at_checked(8)?;
        self.0 = next;
        Some((v[0], v[1], mac(v, 2).ok()?))
    }
    fn size_hint(&self) -> (usize, Option<usize>) {
        let n = self.0.len() / 8;
        (n, Some(n))
    }
}
impl ExactSizeIterator for Expired<'_> {}
impl core::iter::FusedIterator for Expired<'_> {}

/// NAN data path notification. Inspect security, role and status
/// before accepting or routing traffic.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct DataPath<'a> {
    /// Firmware path ID.
    pub id: u8,
    /// Publisher ID.
    pub publisher: u8,
    /// Requested protection mode.
    pub security: u8,
    /// Initiator's data address.
    pub initiator: MacAddr,
    /// Responder's data address, possibly not assigned yet.
    pub responder: MacAddr,
    /// Peer management address.
    pub peer: MacAddr,
    /// Firmware status.
    pub status: u8,
    /// Local role.
    pub role: u8,
    /// Firmware event cause.
    pub cause: u8,
    /// Application information.
    pub info: Option<&'a [u8]>,
    /// NDPE information.
    pub ndpe: Option<&'a [u8]>,
}
impl<'a> DataPath<'a> {
    fn parse(data: &'a [u8]) -> Result<Self> {
        let body = field(data, 0x0502, true)?;
        let (v, opts) = body.split_at_checked(36).ok_or(Invalid::Event)?;
        if v[0] != 0 || v[1] == 0 || usize::from(v.u16_at(34)) != opts.len() {
            return Err(Invalid::Event.into());
        }
        Ok(Self {
            id: v[1],
            publisher: v[2],
            security: v[3],
            initiator: mac(v, 4)?,
            responder: mac(v, 10)?,
            peer: mac(v, 16)?,
            status: v[22],
            role: v[23],
            cause: v[33],
            info: select(opts, 0x0301, true)?,
            ndpe: select(opts, 0x0310, true)?,
        })
    }
}

/// Event-specific result. [`Event::reason`] distinguishes cluster
/// start, role and merge, or path request, confirmation and end.
#[derive(Clone, Debug, PartialEq, Eq)]
pub enum Notice<'a> {
    /// Joined a cluster or changed role.
    Cluster(Cluster),
    /// A subscription matched.
    Discovery(Message<'a>),
    /// Follow-up from a peer.
    Received(Message<'a>),
    /// Service terminated.
    Terminated(Termination),
    /// Transmission result.
    Sent(Status),
    /// Expired discovery entries.
    Expired(Expired<'a>),
    /// Open, confirmation or termination of a unicast data path.
    Path(DataPath<'a>),
    /// Standalone path termination with ID, status, peer management
    /// and peer data addresses.
    Ended(u8, u8, MacAddr, MacAddr),
    /// Suspension state, 0 for busy, 1 awake and 2 suspended.
    Suspension(u32),
    /// NAN stopped.
    Stopped,
    /// Other firmware extension, with the original payload.
    Other(&'a [u8]),
}

impl<'a> Event<'a> {
    /// Decode the subtype selected by the WLC reason. Keep the receive
    /// DMA buffer pinned until all borrowed values and iterators expire.
    pub fn nan(self) -> Result<Notice<'a>> {
        if !matches!(
            self.kind,
            Kind::NAN | Kind::NAN_CRITICAL | Kind::NAN_NON_CRITICAL
        ) {
            return Err(Invalid::Event.into());
        }
        let data = self.data;
        Ok(match self.reason {
            1 | 3 | 10 => Notice::Cluster(Cluster::parse(data)?),
            5 => Notice::Discovery(Message::parse(field(data, 0x030a, false)?, false)?),
            7 => {
                let v = match select(data, 0x0307, true)? {
                    Some(v) => v,
                    None => field(data, 0x012d, true)?,
                };
                if v.len() < 8 || v[0] == 0 {
                    return Err(Invalid::Event.into());
                }
                let service = match v[2] {
                    0 => Instance::Publish,
                    1 => Instance::Subscribe,
                    _ => return Err(Invalid::Event.into()),
                };
                Notice::Terminated(Termination {
                    id: v[0],
                    reason: v[1],
                    service,
                    frames: v.u32_at(4),
                })
            }
            8 => Notice::Received(Message::parse(field(data, 0x0309, false)?, true)?),
            11 => Notice::Stopped,
            20 | 21 | 23 => {
                if self.reason == 23
                    && let Some(v) = select(data, 0x0501, true)?
                {
                    if v.len() < 16 || v[0] == 0 {
                        return Err(Invalid::Event.into());
                    }
                    Notice::Ended(v[0], v[1], mac(v, 4)?, mac(v, 10)?)
                } else {
                    Notice::Path(DataPath::parse(data)?)
                }
            }
            31 => Notice::Sent(Status::parse(data)?),
            46 => {
                let v = field(data, 0x0312, true)?;
                if v.len() < 4 || v.u16_at(0) > 8 || v.len() != 4 + usize::from(v.u16_at(0)) * 8 {
                    return Err(Invalid::Event.into());
                }
                Notice::Expired(Expired(&v[4..]))
            }
            56 => {
                let v = match select(data, 0x0317, true)? {
                    Some(v) => v,
                    None => field(data, 0x0135, true)?,
                };
                Notice::Suspension(v.get(..4).ok_or(Invalid::Event)?.u32_at(0))
            }
            _ => Notice::Other(data),
        })
    }
}
