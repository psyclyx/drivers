//! Little-endian request and response envelopes.
use crate::{Domain, Error, MAX_SEQUENCE, Page, Protocol, Result, Scalars};
use hw::ByteSource;
/// Size of smq_msg.
pub const HEADER: usize = 40;
/// Size of the original 64-bit reply including tail padding.
pub const LEGACY: usize = 16;
/// Size of smq_invoke_rspv2.
pub const EXTENDED: usize = 24;
/// Reserved context for a remote process notification.
pub const NOTIFY: u64 = 0xabcd_abcd;
const VERSION: u32 = 2;
/// Opaque context echoed by the peer.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Context(u64);
impl Context {
    /// Pack a nonzero sequence, slot, domain and optional downstream async bit.
    pub const fn new(
        protocol: Protocol,
        sequence: u64,
        slot: u16,
        domain: Domain,
        asynchronous: bool,
    ) -> Result<Self> {
        if sequence == 0 || sequence > MAX_SEQUENCE || slot >= protocol.slots() {
            return Err(Error::Context);
        }
        let index = match protocol {
            Protocol::Downstream | Protocol::Modern => {
                ((slot as u64) << 6) | ((asynchronous as u64) << 4)
            }
            Protocol::Mainline if !asynchronous => (slot as u64) << 8,
            Protocol::Mainline => return Err(Error::Context),
        };
        let raw = (sequence << 16) | index | domain as u64;
        if raw == NOTIFY {
            return Err(Error::Context);
        }
        Ok(Self(raw))
    }
    /// Peer representation. Responses can contain unrecognized contexts.
    pub const fn from_raw(raw: u64) -> Self {
        Self(raw)
    }
    /// Raw wire value.
    pub const fn raw(self) -> u64 {
        self.0
    }
    /// Upper 48-bit sequence.
    pub const fn sequence(self) -> u64 {
        self.0 >> 16
    }
    /// Index into a caller's context table, before any bounds check.
    pub const fn slot(self, protocol: Protocol) -> u16 {
        let low = self.0 as u16;
        match protocol {
            Protocol::Downstream | Protocol::Modern => low >> 6,
            Protocol::Mainline => low >> 8,
        }
    }
    /// Protection domain carried by a host request.
    pub const fn domain(self) -> Result<Domain> {
        match self.0 & 3 {
            0 => Ok(Domain::Root),
            1 => Ok(Domain::User),
            2 => Ok(Domain::Sensors),
            _ => Err(Error::Context),
        }
    }
    /// Downstream asynchronous job.
    pub const fn asynchronous(self) -> bool {
        self.0 & 16 != 0
    }
    /// Validate a host context, including reserved bits.
    pub fn validate(self, protocol: Protocol) -> Result<()> {
        let canonical = Self::new(
            protocol,
            self.sequence(),
            self.slot(protocol),
            self.domain()?,
            self.asynchronous(),
        )?;
        if canonical != self {
            return Err(Error::Context);
        }
        Ok(())
    }
    /// Match an incoming response. Some peers omit the domain bits.
    pub const fn matches(self, response: Self) -> bool {
        response.0 != NOTIFY && (self.0 & !3) == (response.0 & !3)
    }
}
/// One remote procedure call.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Invocation {
    /// User process ID or zero for kernel-originated requests.
    pub client: u32,
    /// Calling thread and session marker.
    pub thread: u32,
    /// Host-assigned correlation identifier.
    pub context: Context,
    /// Remote object handle.
    pub handle: u32,
    /// Method and argument shape.
    pub scalars: Scalars,
    /// Shared metadata extent in the peer address space.
    pub payload: Page,
}

impl Invocation {
    /// Encode the fixed request.
    pub fn bytes(self) -> [u8; HEADER] {
        let mut b = [0; HEADER];
        b[..4].copy_from_slice(&self.client.to_le_bytes());
        b[4..8].copy_from_slice(&self.thread.to_le_bytes());
        b[8..16].copy_from_slice(&self.context.raw().to_le_bytes());
        b[16..20].copy_from_slice(&self.handle.to_le_bytes());
        b[20..24].copy_from_slice(&self.scalars.0.to_le_bytes());
        b[24..].copy_from_slice(&self.payload.bytes());
        b
    }
    /// Validate host metadata sizing and the context ID.
    pub fn validate(self, protocol: Protocol) -> Result<()> {
        self.context.validate(protocol)?;
        let layout = crate::Layout::new(protocol, self.scalars);
        if self.payload.size() < layout.metadata() as u64 {
            return Err(Error::Length);
        }
        Ok(())
    }
    /// Decode one complete request using the selected peer profile.
    pub fn parse(protocol: Protocol, bytes: &[u8]) -> Result<Self> {
        if bytes.len() != HEADER {
            return Err(Error::Length);
        }
        let message = Self {
            client: bytes.u32_at(0),
            thread: bytes.u32_at(4),
            context: Context::from_raw(bytes.u64_at(8)),
            handle: bytes.u32_at(16),
            scalars: Scalars(bytes.u32_at(20)),
            payload: Page::parse(&bytes[24..])?,
        };
        message.validate(protocol)?;
        Ok(message)
    }
}
/// Response flag in a version two response.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
#[repr(u32)]
pub enum Signal {
    /// Ordinary completion.
    Normal = 0,
    /// Result supplied before the shared poll word is set.
    Early = 1,
    /// Advance scheduling notification.
    Wake = 2,
    /// Final completion following an early indication.
    Complete = 3,
}

impl Signal {
    /// Validate a wire flag.
    pub const fn parse(value: u32) -> Result<Self> {
        match value {
            0 => Ok(Self::Normal),
            1 => Ok(Self::Early),
            2 => Ok(Self::Wake),
            3 => Ok(Self::Complete),
            _ => Err(Error::Field),
        }
    }
}
/// One remote response.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Reply {
    /// Echoed request token or reserved notification.
    pub context: Context,
    /// DSP return value.
    pub status: i32,
    /// Version two flag, absent for an original response.
    pub signal: Option<Signal>,
    /// Early wake-up estimate in microseconds.
    pub early_us: u32,
}

impl Reply {
    /// Final ordinary reply.
    pub const fn normal(context: Context, status: i32) -> Self {
        Self {
            context,
            status,
            signal: None,
            early_us: 0,
        }
    }
    /// True for a process notification. The caller handles domain lifetime.
    pub const fn notification(self) -> bool {
        self.context.raw() == NOTIFY
    }
    /// True for a response that transfers buffer ownership back to the host.
    pub const fn finished(self) -> bool {
        !self.notification()
            && matches!(self.signal, None | Some(Signal::Normal | Signal::Complete))
    }
    /// Serialize into a packet. The returned length distinguishes formats.
    pub fn write(self, dst: &mut [u8]) -> Result<usize> {
        let len = if self.signal.is_some() {
            EXTENDED
        } else {
            LEGACY
        };
        let out = dst.get_mut(..len).ok_or(Error::Length)?;
        out[..8].copy_from_slice(&self.context.raw().to_le_bytes());
        out[8..12].copy_from_slice(&self.status.to_le_bytes());
        if let Some(flag) = self.signal {
            out[12..16].copy_from_slice(&(flag as u32).to_le_bytes());
            out[16..20].copy_from_slice(&self.early_us.to_le_bytes());
            out[20..24].copy_from_slice(&VERSION.to_le_bytes());
        } else {
            if self.early_us != 0 {
                return Err(Error::Field);
            }
            out[12..16].fill(0);
        }
        Ok(len)
    }
    /// Decode either response layout. The legacy tail is ABI padding.
    pub fn parse(bytes: &[u8]) -> Result<Self> {
        let (signal, early_us) = match bytes.len() {
            LEGACY => (None, 0),
            EXTENDED => {
                if bytes.u32_at(20) != VERSION {
                    return Err(Error::Version);
                }
                (Some(Signal::parse(bytes.u32_at(12))?), bytes.u32_at(16))
            }
            _ => return Err(Error::Length),
        };
        Ok(Self {
            context: Context::from_raw(bytes.u64_at(0)),
            status: i32::from_le_bytes(bytes.array_at(8)),
            signal,
            early_us,
        })
    }
}
/// Size of a signal.
pub const SIGNAL: usize = 8;
/// Signals of one process.
pub const SIGNALS: u32 = 1024;
/// A packet with a number instead of a call, for either direction. The
/// numbers belong to the application and its half on the DSP.
/// linux: fastrpc_dspsignal_signal, fastrpc_handle_signal_rpmsg
#[must_use]
pub fn signal(client: u32, number: u32) -> [u8; SIGNAL] {
    (u64::from(client) << 32 | u64::from(number)).to_le_bytes()
}
/// What the DSP reports about a user process. linux: struct dsp_notif_rsp,
/// enum fastrpc_status_flags
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Process {
    /// It runs.
    Up,
    /// It ended by itself.
    Exit,
    /// The DSP ended it.
    Killed,
    /// It crashed.
    Exception,
    /// Any other value.
    Other(u32),
}
/// Any packet from the DSP.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Incoming {
    /// The answer to a call.
    Reply(Reply),
    /// A user process changed its state.
    Status {
        /// Process identifier of the host.
        client: u32,
        /// New state.
        state: Process,
    },
    /// The DSP side of a process raised a signal.
    Signal {
        /// Process identifier of the host.
        client: u32,
        /// Not checked. The host has [`SIGNALS`] of them.
        number: u32,
    },
}
impl Incoming {
    /// Decode a packet. Only [`Protocol::Modern`] has more than replies.
    pub fn parse(protocol: Protocol, bytes: &[u8]) -> Result<Self> {
        /// `STATUS_RESPONSE`
        const STATUS: i32 = 4;
        if protocol == Protocol::Modern {
            if bytes.len() == SIGNAL {
                return Ok(Self::Signal {
                    client: bytes.u32_at(4),
                    number: bytes.u32_at(0),
                });
            }
            // The end of the structure is padding, not a version.
            if bytes.len() == EXTENDED && bytes.u64_at(0) == NOTIFY {
                let kind = bytes.u32_at(8).cast_signed();
                if kind != STATUS {
                    // Linux ignores these.
                    let reply = Reply::normal(Context::from_raw(NOTIFY), kind);
                    return Ok(Self::Reply(reply));
                }
                return Ok(Self::Status {
                    client: bytes.u32_at(12),
                    state: match bytes.u32_at(16) {
                        0 => Process::Up,
                        1 => Process::Exit,
                        2 => Process::Killed,
                        3 => Process::Exception,
                        n => Process::Other(n),
                    },
                });
            }
        }
        Reply::parse(bytes).map(Self::Reply)
    }
}
