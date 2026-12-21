//! Command payloads. linux: `wl_cfgnan.c` wl_cfgnan_start_handler,
//! wl_cfgnan_svc_handler, wl_cfgnan_transmit_handler and
//! wl_cfgnan_data_path_* plus `wl_cfgvendor.c` discovery parameters.
use super::{Events, Writer};
use crate::{Invalid, Result};
use eth::MacAddr;

/// Election parameters for one cluster.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Election {
    /// Caller-selected random factor.
    pub random: u8,
    /// Master preference, 1 through 254.
    pub preference: u8,
}

/// Which local service namespace to use.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Instance {
    /// Publisher.
    Publish,
    /// Subscriber.
    Subscribe,
}

/// Which frames a publisher sends.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Publish {
    /// Advertise without waiting for queries.
    Unsolicited,
    /// Answer matching queries.
    Solicited,
    /// Both.
    Both,
}

/// Service and destination mode.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Discovery {
    /// Broadcast replies instead of addressing the subscriber when requested.
    Publish(Publish, bool),
    /// Active subscribers transmit discovery requests.
    Subscribe {
        /// Set for active subscriptions.
        active: bool,
        /// Require service information in a match.
        with_info: bool,
    },
}
impl Discovery {
    const fn flags(self) -> u32 {
        match self {
            Self::Publish(p, broadcast) => {
                (match p {
                    Publish::Unsolicited => 0x1000,
                    Publish::Solicited => 0x2000,
                    Publish::Both => 0x3000,
                }) | if broadcast { 0x4000 } else { 0 }
            }
            Self::Subscribe { active, with_info } => {
                ((active as u32) << 12) | ((with_info as u32) << 13)
            }
        }
    }
}

/// Match notification policy.
#[derive(Clone, Copy, Debug, PartialEq, Eq, Default)]
pub enum Match {
    /// Report all matches.
    #[default]
    Continuous,
    /// Only the first match.
    Once,
    /// Suppress match notifications.
    Never,
}

/// A local publish or subscribe command. The host computes the service
/// hash, chooses independent instance IDs and checks firmware limits.
#[derive(Clone, Copy, Debug)]
pub struct Service<'a> {
    /// Nonzero local instance.
    pub id: u8,
    /// Six-byte service hash.
    pub hash: [u8; 6],
    /// Advertise or listen.
    pub mode: Discovery,
    /// Notification policy.
    pub matches: Match,
    /// Lifetime in seconds, zero for explicit cancellation.
    pub ttl: u16,
    /// Awake discovery window interval code from zero through five.
    pub period: u8,
    /// Optional frame count limit, zero for none.
    pub count: u8,
    /// Allow suspending this service.
    pub suspendable: bool,
    /// Service-specific payload.
    pub info: &'a [u8],
    /// Extended service-specific payload.
    pub extended: &'a [u8],
    /// Sequence of octet lengths and values sent in this service's filter.
    pub sent: &'a [u8],
    /// Sequence of octet lengths and values compared to peer filters.
    pub expected: &'a [u8],
}

fn filter(mut bytes: &[u8]) -> bool {
    while let Some((&count, rest)) = bytes.split_first() {
        let Some(tail) = rest.get(usize::from(count)..) else {
            return false;
        };
        bytes = tail;
    }
    true
}

impl Service<'_> {
    fn write(self, w: &mut Writer<'_>) -> Result<()> {
        if self.id == 0 || self.period > 5 || !filter(self.sent) || !filter(self.expected) {
            return Err(Invalid::Command.into());
        }
        let awake = if self.period == 0 {
            0
        } else {
            1 << (self.period - 1)
        };
        let flags = self.mode.flags()
            | match self.matches {
                Match::Continuous => 0,
                Match::Once => 1 << 20,
                Match::Never => 1 << 21,
            }
            | (u32::from(self.suspendable) << 28);
        let ttl = if self.ttl == 0 {
            u32::MAX
        } else {
            u32::from(self.ttl)
        };
        // The DHD encoder leaves the legacy length and proximity RSSI zero.
        w.put(&[0, 0, 1, awake])?;
        w.put(&self.hash)?;
        w.put(&[self.id, 0])?;
        w.put(&flags.to_le_bytes())?;
        w.put(&ttl.to_le_bytes())?;
        w.option(0x0301, self.info)?;
        w.option(0x030c, self.extended)?;
        w.option(0x0102, self.sent)?;
        if self.count != 0 {
            w.option(0x0106, &[self.count])?;
        }
        w.option(0x0101, self.expected)
    }
}

/// A follow-up message to a discovery peer.
#[derive(Clone, Copy, Debug)]
pub struct FollowUp<'a> {
    /// Local service instance.
    pub local: u8,
    /// Peer's service instance.
    pub remote: u8,
    /// Peer management address.
    pub peer: MacAddr,
    /// Host sequence for the transmit completion event.
    pub token: u16,
    /// Firmware queue priority.
    pub priority: u8,
    /// Service information, at most 255 bytes.
    pub info: &'a [u8],
    /// Extended service information.
    pub extended: &'a [u8],
}
impl FollowUp<'_> {
    fn write(self, w: &mut Writer<'_>) -> Result<()> {
        if self.local == 0 || self.remote == 0 || !self.peer.is_valid() || self.info.len() > 255 {
            return Err(Invalid::Command.into());
        }
        w.put(&[self.local, self.remote])?;
        w.put(&self.peer.0)?;
        w.put(&self.token.to_le_bytes())?;
        w.put(&[self.priority, 0, self.info.len() as u8, 0])?;
        w.option(0x0301, self.info)?;
        w.option(0x030c, self.extended)
    }
}

/// Application information for open unicast NAN data paths.
#[derive(Clone, Copy, Debug, Default)]
pub struct Data<'a> {
    /// Optional local service instance.
    pub service: Option<u8>,
    /// Application information for the peer.
    pub info: &'a [u8],
    /// Duplicate the information into the NDPE attribute for capable peers.
    pub ndpe: bool,
}

impl Data<'_> {
    fn flags(self) -> [u8; 2] {
        u16::from(!self.info.is_empty()).to_le_bytes()
    }
    fn write(self, w: &mut Writer<'_>) -> Result<()> {
        // No preferred slot count or maximum latency.
        w.put(&[0, 0, 0xff, 0xff])?;
        w.option(0x0301, self.info)?;
        if self.ndpe {
            w.option(0x0310, self.info)?;
        }
        if let Some(service) = self.service {
            if service == 0 {
                return Err(Invalid::Command.into());
            }
            w.option(0x0316, &[service])?;
        }
        Ok(())
    }
}

#[derive(Clone, Copy, Debug)]
/// Subcommands of one `nan` batch. Use GET for queries and for data
/// path requests and responses that allocate a firmware identifier.
pub enum Command<'a> {
    /// Global ABI version.
    Version,
    /// Firmware limits, including any extended capability record.
    Capabilities,
    /// Allocate or release the NAN module.
    Init(bool),
    /// Cluster identifier.
    Cluster([u8; 6]),
    /// Local management address.
    Address(MacAddr),
    /// Query or replace the event mask.
    Events(Option<Events>),
    /// Query or replace WL_NAN_CMD_CFG_NAN_CONFIG.
    Control(Option<u32>),
    /// Query or replace WL_NAN_CMD_CFG_NAN_CONFIG2.
    Control2(Option<[u32; 2]>),
    /// Master election parameters.
    Election(Election),
    /// Start or stop cluster activity.
    Enable(bool),
    /// Publish or subscribe.
    Service(Service<'a>),
    /// Cancel an instance in the matching namespace.
    Cancel(Instance, u8),
    /// Pause or resume a suspendable service.
    Suspend(u8, bool),
    /// Transmit using a local service.
    FollowUp(FollowUp<'a>),
    /// Establish an open unicast data path. The host creates the
    /// corresponding data interface before requesting the session.
    Open {
        /// Remote publisher ID or zero for out-of-band discovery.
        publisher: u8,
        /// Peer management address.
        peer: MacAddr,
        /// Local data interface address.
        local: MacAddr,
        /// Optional application and service metadata.
        data: Data<'a>,
    },
    /// Answer an incoming open unicast request.
    Respond {
        /// Firmware data path ID.
        id: u8,
        /// Peer initiator's data address.
        initiator: MacAddr,
        /// Local data address to accept, `None` to reject.
        local: Option<MacAddr>,
        /// Optional application and service metadata.
        data: Data<'a>,
    },
    /// Close the data path with this ID.
    Close(u8),
}

impl Command<'_> {
    /// Component in the high byte and operation in the low byte.
    #[must_use]
    pub const fn id(self) -> u16 {
        match self {
            Self::Version => 0,
            Self::Capabilities => 0x0802,
            Self::Init(_) => 0x0101,
            Self::Cluster(_) => 0x010c,
            Self::Address(_) => 0x010d,
            Self::Events(_) => 0x0114,
            Self::Control(_) => 0x0115,
            Self::Control2(_) => 0x0118,
            Self::Enable(_) => 0x0116,
            Self::Election(_) => 0x0202,
            Self::Service(Service {
                mode: Discovery::Publish(..),
                ..
            }) => 0x0302,
            Self::Service(_) => 0x0305,
            Self::Cancel(Instance::Publish, _) => 0x0304,
            Self::Cancel(Instance::Subscribe, _) => 0x0307,
            Self::FollowUp(_) => 0x030a,
            Self::Suspend(..) => 0x0310,
            Self::Open { .. } => 0x0504,
            Self::Respond { .. } => 0x0505,
            Self::Close(_) => 0x0506,
        }
    }

    /// Whether this subcommand uses WLC_SET_VAR.
    #[must_use]
    pub const fn is_set(self) -> bool {
        !matches!(
            self,
            Self::Version
                | Self::Capabilities
                | Self::Events(None)
                | Self::Control(None)
                | Self::Control2(None)
                | Self::Open { .. }
                | Self::Respond { .. }
        )
    }

    pub(super) const fn response_bytes(self) -> usize {
        match self {
            Self::Version | Self::Control(None) | Self::Respond { .. } => 4,
            Self::Events(None) => 20,
            Self::Control2(None) | Self::Open { .. } => 8,
            Self::Capabilities => 244,
            _ => 0,
        }
    }

    pub(super) fn write(self, w: &mut Writer<'_>) -> Result<()> {
        match self {
            Self::Version => w.zeros(2),
            Self::Capabilities => w.zeros(40),
            Self::Init(v) | Self::Enable(v) => w.put(&[u8::from(v)]),
            Self::Cluster(id) => w.put(&id),
            Self::Address(mac) if mac.is_valid() => w.put(&mac.0),
            Self::Events(mask) => {
                w.put(&[1, 0, 16, 0])?;
                w.put(&mask.unwrap_or_default().0)
            }
            Self::Control(flags) => w.put(&flags.unwrap_or_default().to_le_bytes()),
            Self::Control2(words) => {
                for v in words.unwrap_or_default() {
                    w.put(&v.to_le_bytes())?;
                }
                Ok(())
            }
            Self::Election(Election { random, preference }) if (1..=254).contains(&preference) => {
                w.put(&[random, preference, 0, 0])
            }
            Self::Service(service) => service.write(w),
            Self::Cancel(_, id) if id != 0 => w.put(&[id]),
            Self::Suspend(id, yes) if id != 0 => w.put(&[id, u8::from(yes)]),
            Self::FollowUp(follow) => follow.write(w),
            Self::Open {
                publisher,
                peer,
                local,
                data,
            } if peer.is_valid() && local.is_valid() => {
                w.put(&[0, publisher])?;
                w.put(&data.flags())?;
                w.put(&peer.0)?;
                w.zeros(6)?;
                w.put(&local.0)?;
                w.zeros(8)?;
                data.write(w)
            }
            Self::Respond {
                id,
                initiator,
                local,
                data,
            } if id != 0 && initiator.is_valid() && local.is_none_or(MacAddr::is_valid) => {
                w.put(&[0, u8::from(local.is_some()), 0, id])?;
                w.zeros(8)?;
                w.put(&initiator.0)?;
                w.put(&local.map_or([0; 6], |m| m.0))?;
                w.put(&data.flags())?;
                data.write(w)
            }
            Self::Close(id) if id != 0 => {
                w.put(&[id, 1])?;
                w.zeros(6)
            }
            _ => Err(Invalid::Command.into()),
        }
    }
}
