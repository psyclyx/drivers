//! Firmware session ownership and transaction correlation.
use super::{Event, Kind, Limits, Operation, Reply, Response, Session};
use crate::{
    Result, Unsupported,
    error::{PROTOCOL, STATE},
    wmi::{Feature, PARAM, Request, Services, ids::id, status},
};

/// State of the autonomous discovery engine for one WMI session.
#[derive(Debug, Default)]
pub struct Discovery {
    transaction: u16,
    enabled: bool,
    last: Option<Session>,
    limits: Option<Limits>,
    // Two full eight-bit namespaces. Never assume that publication
    // and subscription handles are distinct.
    handles: [[u64; 4]; 2],
}

impl Session {
    const fn slot(self) -> (usize, u64) {
        ((self.id >> 6) as usize, 1 << (self.id & 63))
    }
}

impl Discovery {
    /// Construct a request with the next transaction number. Submit
    /// through [`crate::wmi::Management`] immediately. The number only
    /// advances after a successful submission.
    pub const fn request<'a>(&self, op: Operation<'a>) -> Request<'a> {
        Request::Nan(self.next(), op)
    }
    const fn next(&self) -> u16 {
        if self.transaction == u16::MAX {
            1
        } else {
            self.transaction + 1
        }
    }
    /// A successful enable response has arrived and the engine is running.
    pub const fn enabled(&self) -> bool {
        self.enabled
    }
    /// The last successfully registered service, until its termination
    /// or a new registration. Earlier services remain queryable by ID.
    pub const fn last(&self) -> Option<Session> {
        self.last
    }
    /// Service limits from a successful capabilities query, if present.
    pub const fn limits(&self) -> Option<Limits> {
        self.limits
    }
    /// Is this handle allocated on this management owner?
    pub fn active(&self, session: Session) -> bool {
        let (word, bit) = session.slot();
        self.handles[session.kind as usize][word] & bit != 0
    }
    /// Number of active handles of this type.
    pub fn count(&self, kind: Kind) -> u32 {
        self.handles[kind as usize]
            .iter()
            .map(|v| v.count_ones())
            .sum()
    }
    pub(in crate::wmi) fn check(
        &self,
        services: Services,
        transaction: u16,
        op: Operation<'_>,
    ) -> Result<()> {
        services.require(Feature::Nan)?;
        // WMI_SERVICE_NAN_VDEV_SUPPORT requires a host-owned discovery
        // vdev on later targets. This interface selects the autonomous ABI.
        if services.enabled(231) {
            return Err(Unsupported::Version.into());
        }
        if transaction != self.next() {
            return Err(STATE);
        }
        let kind = match op {
            Operation::Capabilities => return Ok(()),
            Operation::Enable(_) if !self.enabled => return Ok(()),
            Operation::Enable(_) => return Err(STATE),
            _ if !self.enabled => return Err(STATE),
            Operation::Disable => return Ok(()),
            Operation::Cancel(s) => return self.active(s).then_some(()).ok_or(STATE),
            Operation::Subscribe(_) => Kind::Subscribe,
            Operation::Publish(..) => Kind::Publish,
        };
        if let Some(limits) = self.limits {
            if !op.lengths(limits) {
                return Err(PARAM);
            }
            let capacity = match kind {
                Kind::Publish => limits.publications,
                Kind::Subscribe => limits.subscriptions,
            };
            if self.count(kind) >= capacity {
                return Err(STATE);
            }
        }
        Ok(())
    }

    pub(in crate::wmi) fn submitted(&mut self, transaction: u16, op: Operation<'_>) -> Ticket {
        self.transaction = transaction;
        Ticket {
            transaction,
            expected: op.message() + 1,
            handle: match op {
                Operation::Cancel(s) => s.id,
                _ => 0,
            },
        }
    }

    fn release(&mut self, s: Session) {
        let (word, bit) = s.slot();
        self.handles[s.kind as usize][word] &= !bit;
        if self.last == Some(s) {
            self.last = None;
        }
    }

    fn disabled(&mut self) {
        self.enabled = false;
        self.handles = [[0; 4]; 2];
        self.last = None;
    }

    pub(in crate::wmi) fn indication(&mut self, event: Event<'_>) {
        match event {
            Event::Disabled(_) => self.disabled(),
            Event::Terminated(s, _) => self.release(s),
            _ => {}
        }
    }

    pub(in crate::wmi) fn confirm(&mut self, response: Response) -> Result<()> {
        status(id::NAN, response.status)?;
        let id = response.handle as u8;
        match response.reply {
            Reply::Capabilities(Some(limits)) => self.limits = Some(limits),
            Reply::Enabled(_) => self.enabled = true,
            Reply::Disabled => self.disabled(),
            Reply::Registered(kind) => {
                let s = Session { kind, id };
                if !self.enabled || self.active(s) {
                    return Err(PROTOCOL);
                }
                let (word, bit) = s.slot();
                self.handles[kind as usize][word] |= bit;
                self.last = Some(s);
            }
            Reply::Cancelled(kind) => self.release(Session { kind, id }),
            _ => return Err(PROTOCOL),
        }
        Ok(())
    }
}

/// Matching identity of a published command. Retained on timeout.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub(in crate::wmi) struct Ticket {
    transaction: u16,
    expected: u16,
    handle: u8,
}

impl Ticket {
    pub(in crate::wmi) fn matches(self, reply: Response, services: Services) -> bool {
        if reply.transaction != self.transaction {
            return false;
        }
        let code = match reply.reply {
            Reply::Error => return true,
            Reply::Capabilities(_) => 34,
            Reply::Enabled(info) => {
                // WMI_SERVICE_NAN_DBS_SUPPORT or NAN_DISABLE_SUPPORT.
                if info.is_none() && (services.enabled(164) || services.enabled(175)) {
                    return false;
                }
                23
            }
            Reply::Disabled => 25,
            Reply::Registered(Kind::Publish) => 4,
            Reply::Registered(Kind::Subscribe) => 10,
            Reply::Cancelled(Kind::Publish) => 6,
            Reply::Cancelled(Kind::Subscribe) => 12,
        };
        self.expected == code
            && (self.handle == 0 || reply.status != 0 || u16::from(self.handle) == reply.handle)
    }
}

#[cfg(kani)]
#[kani::proof]
fn handle_slot() {
    let a: u8 = kani::any();
    let b: u8 = kani::any();
    let slot = |id| {
        Session {
            kind: Kind::Publish,
            id,
        }
        .slot()
    };
    let (word, bit) = slot(a);
    assert!(word < 4 && bit.is_power_of_two());
    assert_eq!(slot(a) == slot(b), a == b);
}
