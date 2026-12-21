//! Host request validation and reply correlation.
use crate::{
    Error, Invalid, Result, Unsupported, Wait,
    error::{FRAGMENT, LENGTH, REQUEST},
    wire::{BROADCAST, Envelope, HubInfo, Load, Message, UNSPECIFIED_CLIENT, UNSPECIFIED_ENDPOINT},
};
use core::time::Duration;
use hw::{Bound, Instant, time::ms};

/// Bounded transaction and publication policy.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Timeouts {
    /// Ordinary transactions.
    pub request: Bound,
    /// Each nanoapp load fragment.
    pub load: Bound,
    /// Reliable message delivery.
    pub delivery: Bound,
    /// Debug dump.
    pub dump: Bound,
    /// Host notification or acknowledgement.
    pub publish: Bound,
}

impl Timeouts {
    /// AOSP hub query, preloaded nanoapp, reliable delivery and dump
    /// timeouts. The host publication budget uses the load timeout.
    pub const LINUX: Self = Self {
        request: Bound::new(ms(5000), ms(1)),
        load: Bound::new(ms(2000), ms(1)),
        delivery: Bound::new(ms(1000), ms(1)),
        dump: Bound::new(ms(5500), ms(1)),
        publish: Bound::new(ms(2000), ms(1)),
    };
}
/// Reliable message policy.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Retries {
    /// Maximum publications including the original message.
    pub attempts: u8,
    /// Delay between successful publications.
    pub interval: Duration,
    /// Retain duplicate results for this interval.
    pub retention: Duration,
}

impl Retries {
    /// Matches CHRE HostCommsManager's four attempts, 250 ms spacing
    /// and a duplicate detection window three times the timeout.
    pub const LINUX: Self = Self {
        attempts: 4,
        interval: ms(250),
        retention: ms(3000),
    };
}
/// Per-client configuration.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Config {
    /// HostAddress client ID assigned by the integration.
    pub client: u16,
    /// Wait budgets.
    pub timeouts: Timeouts,
    /// Delivery and duplicate policy.
    pub retries: Retries,
}

impl Config {
    /// A directly attached, unrouted host. Set `client` when using
    /// an integration with assigned IDs.
    pub const LINUX: Self = Self {
        client: UNSPECIFIED_CLIENT,
        timeouts: Timeouts::LINUX,
        retries: Retries::LINUX,
    };
}
/// Negotiated hub properties retained from the last HubInfoResponse.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Capabilities {
    /// CHRE platform ID.
    pub platform: u64,
    /// CHRE API and implementation version.
    pub version: u32,
    /// Maximum regular nanoapp message length.
    pub max_message: u32,
    /// Firmware support for reliable messages.
    pub reliable: bool,
}

impl From<HubInfo<'_>> for Capabilities {
    fn from(h: HubInfo<'_>) -> Self {
        Self {
            platform: h.platform_id,
            version: h.version,
            max_message: h.max_message,
            reliable: h.reliable,
        }
    }
}
/// Correlation criterion for one retained host transaction.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Key {
    /// Runtime information.
    Hub,
    /// Nanoapp inventory.
    Apps,
    /// Transaction ID and fragment ID.
    Load(u32, u32),
    /// Unload transaction ID.
    Unload(u32),
    /// Multipart debug dump.
    Dump,
    /// Internal self test.
    Test,
    /// Liveness check.
    Pulse,
    /// Reliable nanoapp sequence.
    Delivery(u32),
    /// Offloaded socket ID.
    Socket(i64),
    /// Hub and endpoint inventory.
    Directory,
    /// Session opening or rejection.
    Open(u16),
    /// Endpoint session ID and sequence.
    Session(u16, u32),
}
impl Key {
    pub(crate) fn wait(self, t: Timeouts) -> (Wait, Bound) {
        match self {
            Self::Dump => (Wait::Dump, t.dump),
            Self::Load(..) => (Wait::Load, t.load),
            Self::Delivery(_) | Self::Session(..) => (Wait::Delivery, t.delivery),
            _ => (Wait::Exchange, t.request),
        }
    }
    /// Whether the host should retry missing delivery statuses.
    pub const fn reliable(self) -> bool {
        matches!(self, Self::Delivery(_) | Self::Session(..))
    }
    /// Match the destination client as well as the expected response.
    /// Pulse and delivery statuses may be sent without a client ID.
    pub fn matches(self, client: u16, response: Envelope<'_>) -> bool {
        if response.client != client
            && !(response.client == UNSPECIFIED_CLIENT
                && matches!(self, Self::Delivery(_) | Self::Pulse))
        {
            return false;
        }
        match (self, response.message) {
            (Self::Hub, Message::Hub(_))
            | (Self::Apps, Message::Apps(_))
            | (Self::Dump, Message::DumpResult(_))
            | (Self::Test, Message::Tested(_))
            | (Self::Pulse, Message::PulseResponse)
            | (Self::Directory, Message::Directory(_)) => true,
            (Self::Load(t, i), Message::Loaded(r)) => t == r.transaction && i == r.fragment,
            (Self::Unload(t), Message::Unloaded(r)) => t == r.transaction,
            (Self::Delivery(sequence), Message::Delivery(r)) => sequence == r.sequence,
            (Self::Socket(id), Message::SocketResult(r)) => id == r.id,
            (Self::Open(id), Message::SessionOpened(other)) => id == other,
            (Self::Open(id) | Self::Session(id, _), Message::SessionClosed(r)) => id == r.id,
            (Self::Session(id, seq), Message::SessionDelivery(r)) => {
                id == r.id && seq == r.delivery.sequence
            }
            _ => false,
        }
    }
}
fn check_load(r: Load<'_>) -> Result<()> {
    if let Some(file) = r.file {
        if !r.binary.is_empty()
            || r.fragment != 0
            || r.total != 0
            || file.to_bytes().is_empty()
            || !file.to_bytes().is_ascii()
        {
            return Err(FRAGMENT);
        }
    } else if r.binary.is_empty()
        || match r.fragment {
            0 => r.total != 0 && r.binary.len() != r.total as usize,
            1 => r.binary.len() > r.total as usize,
            _ => false,
        }
    {
        return Err(FRAGMENT);
    }
    Ok(())
}
pub(crate) fn outgoing(m: Message<'_>, caps: Option<Capabilities>) -> Result<Option<Key>> {
    let key = match m {
        Message::QueryHub => Key::Hub,
        Message::ListApps => Key::Apps,
        Message::Load(r) => {
            check_load(r)?;
            Key::Load(r.transaction, r.fragment)
        }
        Message::Unload(r) => Key::Unload(r.transaction),
        Message::Dump => Key::Dump,
        Message::SelfTest => Key::Test,
        Message::Pulse => Key::Pulse,
        Message::Nanoapp(r) => {
            if r.endpoint == BROADCAST || r.woke_host || !r.declared() {
                return Err(REQUEST);
            }
            if let Some(c) = caps {
                if r.data.len() > c.max_message as usize {
                    return Err(LENGTH);
                }
                if r.reliable && !c.reliable {
                    return Err(Error::Unsupported(Unsupported::Reliable));
                }
            }
            if !r.reliable {
                return Ok(None);
            }
            if r.endpoint == UNSPECIFIED_ENDPOINT {
                return Err(REQUEST);
            }
            Key::Delivery(r.sequence)
        }
        Message::OpenSocket(s) => Key::Socket(s.id),
        Message::Discover => Key::Directory,
        Message::OpenSession(s) => Key::Open(s.id),
        Message::SessionMessage(s) if s.reliable() => Key::Session(s.id, s.sequence),
        Message::Connected(c) if c.endpoint >= UNSPECIFIED_ENDPOINT => return Err(REQUEST),
        Message::Disconnected(id) if id >= UNSPECIFIED_ENDPOINT => return Err(REQUEST),
        Message::Time(_)
        | Message::Setting(_)
        | Message::Connected(_)
        | Message::Disconnected(_)
        | Message::NanUpdate(_)
        | Message::DebugConfiguration(_)
        | Message::SocketClosed(_)
        | Message::RegisterHub(_)
        | Message::UnregisterHub(_)
        | Message::RegisterEndpoint(_)
        | Message::UnregisterEndpoint(_)
        | Message::SessionOpened(_)
        | Message::SessionClosed(_)
        | Message::SessionMessage(_)
        | Message::SessionDelivery(_)
        | Message::Delivery(_) => return Ok(None),
        _ => return Err(Error::Invalid(Invalid::Request)),
    };
    Ok(Some(key))
}

#[derive(Clone, Copy, Debug)]
pub(crate) struct Pending {
    pub key: Key,
    pub size: usize,
    pub started: Option<Instant>,
    pub last: Instant,
    pub attempts: u8,
    pub count: u32,
}
impl Pending {
    pub(crate) fn new(key: Key, size: usize) -> Self {
        Self {
            key,
            size,
            started: None,
            last: Instant::ZERO,
            attempts: 0,
            count: 0,
        }
    }
    pub(crate) fn expired(self, now: Instant, cfg: Config) -> bool {
        self.started
            .is_some_and(|t| now.since(t) >= cfg.timeouts.delivery.limit)
    }
    pub(crate) fn retry(self, now: Instant, cfg: Config) -> bool {
        self.key.reliable()
            && self.started.is_some()
            && !self.expired(now, cfg)
            && self.attempts < cfg.retries.attempts
            && now.since(self.last) >= cfg.retries.interval
    }
}
