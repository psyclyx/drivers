//! Batch results, including the nested GEN_FW_CAP capability list.
use super::{Batch, Command, Discovery, Events, HEADER, OPT, VERSION, xtlv};
use crate::{Fault, Result, wire::wl::code};
use eth::MacAddr;
use hw::ByteSource;

/// Limits from the `wl_nan_fw_cap_t` XTLV.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Capabilities {
    /// Raw capability words.
    pub flags: [u32; 2],
    /// Maximum publish services.
    pub publishers: u8,
    /// Maximum subscriptions.
    pub subscribers: u8,
    /// Number of local data interfaces.
    pub interfaces: u8,
    /// Concurrent data paths.
    pub paths: u8,
    /// Concurrent clusters.
    pub clusters: u8,
    /// Service name length.
    pub name: u16,
    /// Maximum filter in one direction.
    pub filter: u16,
    /// Maximum combined filter size.
    pub filters: u16,
    /// Maximum service information payload.
    pub info: u16,
    /// Application information length for a data path.
    pub application: u16,
    /// Extended service information length.
    pub extended: u16,
    /// Queued follow-ups.
    pub follow_ups: u8,
    /// Data path radio bands.
    pub bands: u8,
    /// Firmware-reported cipher mask.
    pub ciphers: u16,
    /// Optional mask in the extended capability record.
    pub extended_ciphers: Option<u32>,
}
impl Capabilities {
    fn parse(mut data: &[u8]) -> Option<Self> {
        let mut base = None;
        let mut extended = None;
        while !data.is_empty() {
            let (id, v, tail) = xtlv(data, true)?;
            data = tail;
            match id {
                0x0801 if base.is_none() => base = Some(v.get(..40)?),
                0x0802 if extended.is_none() => extended = Some(v.get(..36)?.u32_at(16)),
                0x0801 | 0x0802 => return None,
                _ => (),
            }
        }
        let v = base?;
        Some(Self {
            flags: [v.u32_at(0), v.u32_at(4)],
            publishers: v[8],
            subscribers: v[9],
            interfaces: v[12],
            paths: v[14],
            clusters: v[15],
            name: v.u16_at(16),
            filter: v.u16_at(18),
            filters: v.u16_at(20),
            info: v.u16_at(22),
            application: v.u16_at(28),
            extended: v.u16_at(30),
            follow_ups: v[32],
            bands: v[34],
            ciphers: v.u16_at(36),
            extended_ciphers: extended,
        })
    }

    /// Check per-command payload limits and advertised capabilities.
    /// The owner still tracks the number of live services and paths.
    #[must_use]
    pub fn permits(self, cmd: Command<'_>) -> bool {
        let fits = |info: &[u8], extended: &[u8]| {
            info.len() <= usize::from(self.info) && extended.len() <= usize::from(self.extended)
        };
        let suspension = self.flags[0] & 0x4000_0000 != 0;
        match cmd {
            Command::Service(s) => {
                let limit = match s.mode {
                    Discovery::Publish(..) => self.publishers,
                    Discovery::Subscribe { .. } => self.subscribers,
                };
                let filter = usize::from(self.filter);
                limit != 0
                    && fits(s.info, s.extended)
                    && (!s.suspendable || suspension)
                    && s.sent.len() <= filter
                    && s.expected.len() <= filter
                    && s.sent.len() + s.expected.len() <= usize::from(self.filters)
            }
            Command::FollowUp(f) => self.follow_ups != 0 && fits(f.info, f.extended),
            Command::Open { data, .. } | Command::Respond { data, .. } => {
                self.interfaces != 0
                    && self.paths != 0
                    && (!data.ndpe || self.flags[0] & 0x0008_0000 != 0)
                    && data.info.len() <= usize::from(self.application)
            }
            Command::Suspend(..) => suspension,
            _ => true,
        }
    }
}

/// One successfully executed subcommand, in request order.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Reply {
    /// ABI version.
    Version(u16),
    /// Firmware limits.
    Capabilities(Capabilities),
    /// Active event mask.
    Events(Events),
    /// First control word.
    Control(u32),
    /// Additional control words.
    Control2([u32; 2]),
    /// Allocated data path and local initiator address. Wait for
    /// establishment before transmitting data.
    Open {
        /// Local data interface.
        initiator: MacAddr,
        /// Allocated nonzero ID.
        id: u8,
    },
    /// SET or response accepted. Value is the command ID.
    Accepted(u16),
}
impl Reply {
    fn decode(id: u16, body: &[u8], set: bool) -> Option<Self> {
        if set {
            return Some(Self::Accepted(id));
        }
        Some(match id {
            0 => Self::Version(body.get(..2)?.u16_at(0)),
            0x0802 => Self::Capabilities(Capabilities::parse(body)?),
            0x0114 if body.len() >= 20 && body[0] == 1 && body.u16_at(2) == 16 => {
                Self::Events(Events(body[4..20].try_into().ok()?))
            }
            0x0115 => Self::Control(body.get(..4)?.u32_at(0)),
            0x0118 if body.len() >= 8 => Self::Control2([body.u32_at(0), body.u32_at(4)]),
            0x0504 if body.len() >= 8 && body[6] != 0 => {
                let initiator = MacAddr(body[..6].try_into().ok()?);
                if !initiator.is_valid() {
                    return None;
                }
                Self::Open {
                    initiator,
                    id: body[6],
                }
            }
            0x0505 => Self::Accepted(id),
            _ => return None,
        })
    }
}

/// Results of all subcommands. Command IDs, count, status and every
/// typed payload have been checked against the submitted batch.
#[derive(Clone, Debug)]
pub struct Replies<'a> {
    data: &'a [u8],
    left: u8,
    set: bool,
}

impl Batch<'_> {
    /// Match a complete GET or SET response. Linux restores the obsolete
    /// `is_set` byte from the request. Use the saved direction instead.
    /// If a subcommand failed, earlier commands may have taken effect.
    pub fn replies(self, data: &[u8]) -> Result<Replies<'_>> {
        let bad = Fault::Response {
            code: if self.set {
                code::SET_VAR
            } else {
                code::GET_VAR
            },
        };
        let data = if self.set {
            data.strip_prefix(b"nan\0").ok_or(bad)?
        } else {
            data
        };
        if data.len() < HEADER
            || data.u16_at(0) != VERSION
            || data[2] == 0
            || usize::from(data[2]) > self.commands.len()
        {
            return Err(bad.into());
        }
        let replies = Replies {
            data: &data[HEADER..],
            left: data[2],
            set: self.set,
        };
        let mut rest = replies.data;
        for (i, cmd) in self.commands.iter().enumerate() {
            if i >= usize::from(replies.left) {
                return Err(bad.into());
            }
            let (id, payload, tail) = xtlv(rest, true).ok_or(bad)?;
            if id != cmd.id() || payload.len() < OPT {
                return Err(bad.into());
            }
            let status = payload.u32_at(0).cast_signed();
            if status != 0 {
                return Err(Fault::Nan {
                    index: i as u8,
                    id,
                    status,
                }
                .into());
            }
            let reply = Reply::decode(id, &payload[OPT..], self.set).ok_or(bad)?;
            if let (Command::Open { local, .. }, Reply::Open { initiator, .. }) = (cmd, reply)
                && initiator != *local
            {
                return Err(bad.into());
            }
            rest = tail;
        }
        // Some firmware pads the used area to the requested length.
        if rest.iter().any(|b| *b != 0) {
            return Err(bad.into());
        }
        Ok(replies)
    }
}

impl Iterator for Replies<'_> {
    type Item = Reply;
    fn next(&mut self) -> Option<Reply> {
        self.left = self.left.checked_sub(1)?;
        let (id, payload, tail) = xtlv(self.data, true)?;
        self.data = tail;
        Reply::decode(id, payload.get(OPT..)?, self.set)
    }
    fn size_hint(&self) -> (usize, Option<usize>) {
        let n = usize::from(self.left);
        (n, Some(n))
    }
}
impl ExactSizeIterator for Replies<'_> {}
impl core::iter::FusedIterator for Replies<'_> {}
