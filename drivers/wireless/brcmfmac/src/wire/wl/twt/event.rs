//! Firmware target wake time completion events.
//! linux: `wl_cfgtwt.c` wl_cfgtwt_notify_event and the setup,
//! teardown and information response handlers. The event payload
//! in `include/bcmevent.h` uses device byte order.
use super::{Command, Id, link};
use crate::{
    Invalid, Result,
    wire::wl::event::{Event, Kind},
};
use hw::ByteSource;

impl Kind {
    /// Target wake time operation or scheduler notification.
    pub const TWT: Self = Self(195);
}

/// A completed `wl_twt_sdesc_v0_t` agreement.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Agreement {
    /// Setup dialog token.
    pub dialog: u8,
    /// Setup command from the response.
    pub setup: u8,
    /// Trigger, protection and power flags.
    pub flags: u8,
    /// Implicit, updatable and parameter update flags.
    pub extended: u8,
    /// Individual flow identifier.
    pub flow: u8,
    /// Negotiation type.
    pub negotiation: u8,
    /// Wake time interpretation.
    pub wake_type: u8,
    /// Combined high and low wake time words.
    pub wake: u64,
    /// Agreed wake duration, in microseconds.
    pub duration: u32,
    /// Agreed wake interval, in microseconds.
    pub interval: u32,
    /// Upper bound on the interval, if supplied.
    pub maximum: u32,
}
impl Agreement {
    /// This response updates an existing agreement.
    #[must_use]
    pub const fn update(self) -> bool {
        self.extended & 4 != 0
    }
    /// The peer allows TWT information frames.
    #[must_use]
    pub const fn info(self) -> bool {
        self.flags & 128 == 0
    }
}

/// Notification, successful response descriptor or failed operation.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Detail {
    /// Setup or update completed.
    Agreement(Agreement),
    /// Service suspended or resumed.
    Info {
        /// True when resuming.
        resume: bool,
        /// Flow identifier.
        flow: u8,
        /// Next wake time from the information frame.
        wake: u64,
    },
    /// Teardown, possibly initiated by the peer.
    Teardown {
        /// Flow identifier.
        flow: u8,
        /// Broadcast identifier.
        broadcast: u8,
        /// Teardown all flows.
        all: bool,
    },
    /// Device is willing to start an agreement on this link.
    Allowed,
    /// Setup or update failed.
    SetupFailed,
    /// Information operation failed.
    InfoFailed,
    /// Teardown failed.
    TeardownFailed,
}

/// A complete target wake time event.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Notice {
    /// Station interface.
    pub interface: u8,
    /// Configuration ID when assigned.
    pub session: Option<Id>,
    /// AP link ID for MLO.
    pub link: Option<u8>,
    /// Firmware status. Negative firmware errors retain their sign.
    pub status: i32,
    /// Operation-specific response reason.
    pub reason: u8,
    /// Event-specific result.
    pub detail: Detail,
}
fn valid(data: &[u8]) -> bool {
    data.len() >= 8 && data.u16_at(0) == 0 && usize::from(data.u16_at(2)) == data.len() - 4
}
fn timestamp(d: &[u8], i: usize) -> u64 {
    u64::from(d.u32_at(i)) << 32 | u64::from(d.u32_at(i + 4))
}
impl Event<'_> {
    /// Parse a `WLC_E_TWT` report. Each envelope has its own version
    /// and length. A failed command may omit the trailing descriptor.
    pub fn twt(self) -> Result<Option<Notice>> {
        if self.kind != Kind::TWT {
            return Ok(None);
        }
        let outer = self.data;
        if !valid(outer) || !valid(&outer[8..]) {
            return Err(Invalid::Event.into());
        }
        let data = &outer[8..];
        let kind = outer[4];
        if kind == 4 && data.len() == 8 && data[4] == 1 {
            return Ok(Some(Notice {
                interface: self.interface,
                link: link(data[5])?,
                session: None,
                status: 0,
                reason: 0,
                detail: Detail::Allowed,
            }));
        }
        let (size, failure) = match kind {
            1 => (36, Detail::SetupFailed),
            2 => (4, Detail::TeardownFailed),
            3 => (16, Detail::InfoFailed),
            _ => return Err(Invalid::Event.into()),
        };
        if data.len() < 12 {
            return Err(Invalid::Event.into());
        }
        let status = data.u32_at(8).cast_signed();
        let at = if kind == 1 { 5 } else { 4 };
        let session = Id::new(data[at + 1]);
        let d = &data[12..];
        if !(d.len() == size || status != 0 && d.is_empty()) || status == 0 && session.is_none() {
            return Err(Invalid::Event.into());
        }
        let detail = if status != 0 {
            failure
        } else {
            match kind {
                1 => Detail::Agreement(Agreement {
                    dialog: data[4],
                    setup: d[0],
                    flags: d[1],
                    flow: d[2],
                    negotiation: d[5],
                    wake_type: d[7],
                    wake: timestamp(d, 8),
                    duration: d.u32_at(16),
                    interval: d.u32_at(20),
                    maximum: d.u32_at(28),
                    extended: d[33],
                }),
                2 => Detail::Teardown {
                    flow: d[1],
                    broadcast: d[2],
                    all: d[3] != 0,
                },
                _ => Detail::Info {
                    resume: d[0] & 2 != 0,
                    flow: d[1],
                    wake: timestamp(d, 4),
                },
            }
        };
        Ok(Some(Notice {
            interface: self.interface,
            link: link(data[at + 2])?,
            session,
            status,
            reason: data[at],
            detail,
        }))
    }
}
impl Notice {
    pub(crate) fn matches(self, command: Command) -> bool {
        match (command, self.detail) {
            (Command::Configure(c), Detail::Agreement(_) | Detail::SetupFailed) => {
                c.session.is_none_or(|id| self.session == Some(id))
                    && c.link.is_none_or(|l| self.link == Some(l.id))
                    && !matches!(self.detail,Detail::Agreement(a) if a.update()!=c.session.is_some())
            }
            (Command::Teardown(id), Detail::Teardown { .. } | Detail::TeardownFailed)
            | (Command::Suspend(id), Detail::Info { resume: false, .. } | Detail::InfoFailed)
            | (Command::Resume(id), Detail::Info { resume: true, .. } | Detail::InfoFailed) => {
                self.session == Some(id)
            }
            _ => false,
        }
    }
}
