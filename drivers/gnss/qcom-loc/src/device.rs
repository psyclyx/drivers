//! Local state contains no stored coordinates, URLs, or sensor data.
use crate::{
    Error, Fault, Progress, Result, State,
    error::{CONFIG, STATE},
};
use hw::{Diag, lifecycle::enter};
use qmi::{
    Header, Message, ServiceResult,
    loc::{self, assist, fix},
    radio::Method,
};

/// Current fix session.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Session {
    /// Client-selected identifier.
    pub id: u8,
    /// Repeated acquisition.
    pub periodic: bool,
}
/// Batch memory and collection state.
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq)]
pub struct Batch {
    /// Allocated fix entries.
    pub capacity: u32,
    /// Actively collecting fixes.
    pub active: bool,
    /// Optional ID of the current collection.
    pub request: Option<u32>,
    /// Whether the engine has reported a full buffer.
    pub full: bool,
}

#[derive(Clone, Copy)]
pub(crate) enum Action {
    Plain,
    Register(u64),
    Start(Session),
    Stop(u8),
    Mode(u32),
    Nmea(u32),
    Part(Progress),
    Token(u32),
    Second(u32),
    Read { token: u32, count: u32 },
    Fence { token: u32, id: u32 },
    Batch(Option<u32>),
    Halt { token: u32, request: Option<u32> },
    Distance(u8),
}
impl Action {
    /// Completion transaction IDs are in the payload. The QMI transaction
    /// of an indication belongs to the server and need not match ours.
    pub(crate) fn matches(self, m: Message<'_>) -> ServiceResult<bool> {
        let missing = m.u32(1)? != loc::SUCCESS;
        let word = |tag: u8, expected: u32| required(m.optional_u32(tag)?, expected, missing, tag);
        match self {
            Self::Token(token) | Self::Batch(Some(token)) => word(0x10, token),
            Self::Second(token) | Self::Read { token, .. } => word(2, token),
            Self::Part(progress) => required(m.optional_u16(0x10)?, progress.part, missing, 0x10),
            Self::Fence { token, id } => Ok(word(0x10, id)? && word(0x11, token)?),
            Self::Halt { token, request } => Ok(word(2, token)?
                && match request {
                    Some(id) => word(0x10, id)?,
                    None => true,
                }),
            Self::Distance(id) => required(m.optional_u8(0x10)?, id, missing, 0x10),
            _ => Ok(true),
        }
    }
}
fn required<T: Eq + Copy>(
    actual: Option<T>,
    expected: T,
    allow_missing: bool,
    tag: u8,
) -> ServiceResult<bool> {
    match actual {
        Some(n) => Ok(n == expected),
        None if allow_missing => Ok(true),
        None => Err(qmi::ServiceError::Value(tag)),
    }
}

/// Acknowledged controller state for one modem endpoint.
pub struct Device {
    pub(crate) state: State,
    pub(crate) action: Action,
    pub(crate) session: Option<Session>,
    pub(crate) registration: u64,
    pub(crate) batch: Batch,
    pub(crate) distance: Option<u8>,
    pub(crate) power: Option<bool>,
    pub(crate) mode: Option<u32>,
    pub(crate) nmea: Option<u32>,
    pub(crate) progress: Option<Progress>,
    pub(crate) limits: Option<assist::Limits>,
    pub(crate) ended: bool,
    pub(crate) sent: Option<Header>,
}
impl Device {
    pub(crate) fn new() -> Self {
        Self {
            state: State::Attached,
            action: Action::Plain,
            session: None,
            registration: 0,
            batch: Batch::default(),
            distance: None,
            power: None,
            mode: None,
            nmea: None,
            progress: None,
            limits: None,
            ended: false,
            sent: None,
        }
    }
    /// Registration confirmed by the modem.
    pub const fn events(&self) -> u64 {
        self.registration
    }
    /// Session active after the most recently processed event or reply.
    pub const fn session(&self) -> Option<Session> {
        self.session
    }
    /// Current engine state when reported.
    pub const fn powered(&self) -> Option<bool> {
        self.power
    }
    /// Last confirmed operation mode.
    pub const fn mode(&self) -> Option<u32> {
        self.mode
    }
    /// Last confirmed NMEA sentence mask.
    pub const fn nmea(&self) -> Option<u32> {
        self.nmea
    }
    /// Batch reservation and current request.
    pub const fn batch(&self) -> Batch {
        self.batch
    }
    /// Active distance request ID.
    pub const fn distance(&self) -> Option<u8> {
        self.distance
    }
    /// Transfer limits from the latest engine request or source query.
    pub const fn limits(&self) -> Option<assist::Limits> {
        self.limits
    }
    /// Last confirmed assistance offset, including a completed transfer.
    pub const fn progress(&self) -> Option<Progress> {
        self.progress
    }

    pub(crate) const fn uploading(&self) -> Option<Progress> {
        if let Action::Part(next) = self.action {
            Some(next)
        } else {
            None
        }
    }
    pub(crate) fn active(&self) -> bool {
        self.session.is_some() || self.batch.active || self.distance.is_some()
    }
    pub(crate) fn sending(&self, opcode: u16) -> bool {
        self.sent.is_some_and(|h| h.id == opcode)
    }
    pub(crate) fn settle<H: Diag + ?Sized>(&mut self, h: &H) {
        let state = if self.active() {
            State::Running
        } else if self.registration != 0 {
            State::Registered
        } else {
            State::Attached
        };
        if self.state != state {
            enter(h, &mut self.state, state);
        }
    }
    pub(crate) fn reset<H: Diag + ?Sized>(&mut self, h: &H, target: State) {
        let old = self.state;
        *self = Self::new();
        self.state = old;
        enter(h, &mut self.state, target);
    }
    pub(crate) fn start(&mut self, input: fix::Criteria<'_>) -> Result<()> {
        if self.session.is_some() {
            return Err(STATE);
        }
        if input.recurrence.is_some_and(|n| !(1..=2).contains(&n))
            || input.accuracy.is_some_and(|n| !(1..=3).contains(&n))
            || input.intermediate.is_some_and(|n| !(1..=2).contains(&n))
            || input.altitude.is_some_and(|n| !(1..=2).contains(&n))
            || input
                .timeout
                .is_some_and(|n| !(1_000..=255_000).contains(&n))
        {
            return Err(CONFIG);
        }
        self.action = Action::Start(Session {
            id: input.session,
            periodic: input.recurrence == Some(loc::PERIODIC),
        });
        Ok(())
    }
    pub(crate) fn before_send(&self) -> Result<()> {
        match self.action {
            Action::Stop(id) if self.session.is_none_or(|x| x.id != id) => Err(STATE),
            _ => Ok(()),
        }
    }
    pub(crate) fn commit(&mut self, id: u16) {
        match self.action {
            Action::Register(mask) => self.registration = mask,
            Action::Start(session) if !self.ended => self.session = Some(session),
            Action::Stop(_) => self.session = None,
            Action::Mode(mode) => self.mode = Some(mode),
            Action::Nmea(mask) => self.nmea = Some(mask),
            Action::Part(progress) => self.progress = Some(progress),
            Action::Distance(request) => {
                self.distance = (id == loc::StartDistance::ID && !self.ended).then_some(request);
            }
            Action::Batch(request) => {
                self.batch.request = request;
                self.batch.active = true;
            }
            Action::Halt { .. } => {
                self.batch.active = false;
                self.batch.request = None;
            }
            _ => {}
        }
        if id == loc::Release::ID {
            self.batch = Batch::default();
        }
    }
    pub(crate) fn validate_count(&self, count: Option<u32>, length: Option<usize>) -> Result<()> {
        let Action::Read { count: maximum, .. } = self.action else {
            return Err(STATE);
        };
        let length = u32::try_from(length.unwrap_or_default())
            .map_err(|_| Error::Device(Fault::Protocol))?;
        if count.is_some_and(|n| n != length) || length > maximum {
            return Err(Error::Device(Fault::Protocol));
        }
        Ok(())
    }
}
