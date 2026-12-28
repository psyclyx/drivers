//! Commands, messages and properties. Linux `hfi_sys_defs.h` and
//! `hfi_session_defs.h`. All of it is packed little-endian words, so 64-bit
//! fields sit on any word.
use crate::{Invalid, Result};

const COMMAND: u32 = 0x1_0000;
const MESSAGE: u32 = 0x2_0000;

/// Longest command in words.
pub const COMMAND_WORDS: usize = 40;
/// Words of a message that [`Message::parse`] looks at.
pub const MESSAGE_WORDS: usize = 12;
/// Most regions in one list.
pub const REGIONS: usize = 7;

/// The pipeline behind an ICP. The firmware of ICP0 runs the IPE, that of
/// ICP1 the OFE.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum Core {
    /// Image processing engine.
    Ipe,
    /// Offline front end.
    Ofe,
}
impl Core {
    const fn domain(self) -> u32 {
        match self {
            Self::Ipe => 1 << 24,
            Self::Ofe => 4 << 24,
        }
    }
    const fn opcode(self, op: Op) -> u32 {
        // HFI_IPEBPS_CMD_OPCODE_IPE_* and HFI_OFE_CMD_OPCODE_*.
        let base = match self {
            Self::Ipe => 5,
            Self::Ofe => 1,
        };
        match op {
            Op::Open => 0,
            Op::Configure => base,
            Op::Frame => base + 1,
            Op::Abort => base + 2,
            Op::Close => base + 3,
            Op::Map => 0xe,
            Op::Unmap => 0xf,
        }
    }
    const fn op(self, opcode: u32) -> Option<Op> {
        let base = match self {
            Self::Ipe => 5,
            Self::Ofe => 1,
        };
        Some(match (opcode.wrapping_sub(base), self, opcode) {
            (0, ..) => Op::Configure,
            (1, ..) => Op::Frame,
            (2, ..) => Op::Abort,
            (3, ..) => Op::Close,
            (_, Self::Ipe, 0xe) => Op::Map,
            (_, Self::Ipe, 0xf) => Op::Unmap,
            _ => return None,
        })
    }
}
/// Scheduling class of a session.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum Class {
    /// Per frame of the sensor.
    RealTime,
    /// Stills and reprocessing.
    NonRealTime,
    /// Between the two.
    SemiRealTime,
}
/// Session commands.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum Op {
    /// Create the firmware handle.
    Open,
    /// Set the IO configuration.
    Configure,
    /// Process a frame.
    Frame,
    /// Drop all frames.
    Abort,
    /// Destroy the handle.
    Close,
    /// Map command memory ahead of its use.
    Map,
    /// Undo [`Op::Map`].
    Unmap,
}
/// A range of the firmware's address space.
#[derive(Debug, Default, Clone, Copy, PartialEq, Eq)]
pub struct Region {
    /// First address.
    pub addr: u32,
    /// Bytes.
    pub len: u32,
}
impl Region {
    /// Name a range.
    #[must_use]
    pub const fn new(addr: u32, len: u32) -> Self {
        Self { addr, len }
    }
}
/// A shared region that the firmware uses outside its own memory. The
/// numbers are those of `HFI_MEM_REGION_ID_*`.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
#[repr(u32)]
pub enum MemoryRegion {
    /// Shared memory of the signaling fabric (IPCLite), uncached.
    Ipc(Region) = 0,
    /// Hardware mutexes of Synx.
    SynxMutex(Region) = 1,
    /// Hardware mutexes of the global atomics.
    AtomicMutex(Region) = 2,
    /// Global counter.
    Counter(Region) = 3,
    /// Registers of the last-level cache.
    Cache(Region) = 4,
}
impl MemoryRegion {
    const fn parts(self) -> (u32, u32, Region) {
        const UNCACHED: u32 = 1;
        const DEVICE: u32 = 2;
        match self {
            Self::Ipc(r) => (0, UNCACHED, r),
            Self::SynxMutex(r) => (1, DEVICE, r),
            Self::AtomicMutex(r) => (2, DEVICE, r),
            Self::Counter(r) => (3, DEVICE, r),
            Self::Cache(r) => (4, DEVICE, r),
        }
    }
}
/// System properties, `HFI_PROP_SYS_*`.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum Property<'a> {
    /// Log level mask and mode, 1 for the queue and 2 for the trace region.
    Log(u32, u32),
    /// Fetch and write words of the compressed formats for BPS, IPE and
    /// OFE, two each. They depend on the memory and come from the device
    /// tree.
    Compression([u32; 6]),
    /// Whether the firmware may collapse the power of its pipeline between
    /// frames. Send it before the first session.
    Collapse(bool),
    /// Dump level after a hang.
    HangDump(u32),
    /// Memory dump mode.
    MemoryDump(u32),
    /// Clock rate of the ICP in hertz.
    Frequency(u32),
    /// Regions of the other subsystems. Linux sends them right after
    /// initialization.
    Memory(&'a [MemoryRegion]),
}

/// An encoded command.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct Packet {
    words: [u32; COMMAND_WORDS],
    len: usize,
}
impl Packet {
    const fn new(kind: u32) -> Self {
        let mut words = [0; COMMAND_WORDS];
        words[0] = 8;
        words[1] = kind;
        Self { words, len: 2 }
    }
    const fn push(mut self, word: u32) -> Self {
        self.words[self.len] = word;
        self.len += 1;
        self.words[0] += 4;
        self
    }
    const fn push64(self, v: u64) -> Self {
        self.push(v as u32).push((v >> 32) as u32)
    }
    const fn region(self, r: Region) -> Self {
        self.push(r.addr).push(r.len)
    }
    /// The packet, its first word being its size in bytes.
    #[must_use]
    pub fn words(&self) -> &[u32] {
        &self.words[..self.len]
    }
    /// First command after the handshake.
    #[must_use]
    pub const fn init() -> Self {
        Self::new(COMMAND | 1)
    }
    /// Announce power collapse.
    #[must_use]
    pub const fn prepare_collapse() -> Self {
        Self::new(COMMAND | 2)
    }
    /// Echo request.
    #[must_use]
    pub const fn ping(token: u64) -> Self {
        Self::new(COMMAND | 5).push64(token)
    }
    /// Set one property.
    pub fn property(core: Core, p: Property<'_>) -> Result<Self> {
        let out = Self::new(COMMAND | 3).push(1);
        Ok(match p {
            Property::Log(level, mode) => out.push(1).push(level).push(mode),
            Property::Compression(words) => words.into_iter().fold(out.push(9), Self::push),
            Property::Collapse(on) => {
                // ICP_PWR_CLP_IPE0 and ICP_PWR_CLP_OFE.
                let (id, cores) = match core {
                    Core::Ipe => (5, 0x1_0000),
                    Core::Ofe => (0xc, 1),
                };
                out.push(id).push(u32::from(on)).push(cores)
            }
            Property::HangDump(level) => out.push(8).push(level),
            Property::MemoryDump(mode) => out.push(0xb).push(mode),
            Property::Frequency(hertz) => out.push(0xa).push(hertz),
            Property::Memory(regions) => {
                if regions.is_empty() || regions.len() > REGIONS {
                    return Err(Invalid::Regions.into());
                }
                regions
                    .iter()
                    .fold(out.push(0xe).push(regions.len() as u32), |out, region| {
                        let (id, kind, r) = region.parts();
                        out.push(id).push(kind).push64(r.addr as u64).push(r.len)
                    })
            }
        })
    }
    /// Create a session.
    #[must_use]
    pub const fn open(core: Core, class: Class, token: u64) -> Self {
        // HFI_IPEBPS_HANDLE_TYPE_IPE_* and HFI_OFE_HANDLE_TYPE_*.
        let first = match core {
            Core::Ipe => 2,
            Core::Ofe => 1,
        };
        let class = match class {
            Class::RealTime => 0,
            Class::NonRealTime => 1,
            Class::SemiRealTime => 2,
        };
        Self::new(core.domain() | COMMAND | 0x8)
            .push(first + class)
            .push64(token)
            .push64(0)
    }
    /// The common start of `struct hfi_cmd_dev_async`.
    const fn session(core: Core, kind: u32, op: Op, tokens: [u64; 2], handle: u32) -> Self {
        Self::new(core.domain() | COMMAND | kind)
            .push(core.opcode(op))
            .push64(tokens[0])
            .push64(tokens[1])
            .push(1)
            .push(handle)
    }
    /// Pass a buffer: an IO configuration or a frame.
    #[must_use]
    pub const fn buffer(core: Core, op: Op, tokens: [u64; 2], handle: u32, addr: u32) -> Self {
        Self::session(core, 0xe, op, tokens, handle).push(addr)
    }
    /// Drop every frame of a session. The list of frames stays empty as in
    /// `cam_icp_mgr_populate_abort_cmd()`.
    #[must_use]
    pub const fn abort(core: Core, token: u64, handle: u32) -> Self {
        Self::session(core, 0xa, Op::Abort, [token, 0], handle)
            .push(0)
            .push(0)
            .push64(0)
    }
    /// Destroy a session.
    #[must_use]
    pub const fn close(core: Core, token: u64, handle: u32) -> Self {
        Self::session(core, 0xa, Op::Close, [token, 0], handle).push64(0)
    }
    /// Map or unmap command memory. Only the IPE firmware takes it.
    pub fn map(core: Core, on: bool, token: u64, handle: u32, regions: &[Region]) -> Result<Self> {
        if regions.is_empty() || regions.len() > REGIONS {
            return Err(Invalid::Regions.into());
        }
        let op = if on { Op::Map } else { Op::Unmap };
        let out = Self::session(core, 0xa, op, [token, 0], handle)
            .push64(0)
            .push(regions.len() as u32);
        Ok(regions.iter().copied().fold(out, Self::region))
    }
}

/// Firmware result code, `CAMERAICP_*`.
#[derive(Debug, Default, Clone, Copy, PartialEq, Eq)]
pub struct Status(pub u32);
impl Status {
    /// Finished.
    pub const SUCCESS: Self = Self(0);
    /// Out of firmware memory. Linux reports it to user space as a reason
    /// to recover.
    pub const NO_MEMORY: Self = Self(2);
    /// Dropped by an abort.
    pub const ABORTED: Self = Self(10);
    /// Whether the command succeeded.
    #[must_use]
    pub const fn is_ok(self) -> bool {
        self.0 == 0
    }
    const fn or(self, other: u32) -> Self {
        if self.0 == 0 { Self(other) } else { self }
    }
}

/// A decoded message.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum Message {
    /// Initialization finished.
    Initialized(Status),
    /// Ready for power collapse.
    CollapseReady,
    /// Echo of a ping.
    Pong(u64),
    /// Answer to [`Packet::open`].
    Opened {
        /// Token of the command.
        token: u64,
        /// Error code. A zero handle is a failure too.
        status: Status,
        /// Firmware handle.
        handle: u32,
    },
    /// Answer to a session command.
    Done {
        /// The command.
        op: Op,
        /// Tokens of the command.
        tokens: [u64; 2],
        /// First of the error code and the result word.
        status: Status,
        /// Second result word of a configuration or a frame.
        scratch: u32,
    },
    /// Asynchronous event.
    Event {
        /// Session handle or zero.
        handle: u32,
        /// `HFI_EVENT_*`.
        event: u32,
        /// Its data words.
        data: [u32; 2],
    },
    /// Anything else, by type.
    Other(u32),
}
impl Message {
    /// Decode the first words of a message of the firmware for `core`.
    /// `None` when it is too short for its type.
    #[must_use]
    pub fn parse(core: Core, words: &[u32]) -> Option<Self> {
        let wide = |i: usize| Some(u64::from(*words.get(i)?) | u64::from(*words.get(i + 1)?) << 32);
        let word = |i: usize| words.get(i).copied();
        let kind = word(1)?;
        let session = core.domain() | MESSAGE;
        Some(match kind {
            0x2_0001 => Self::Initialized(Status(word(2)?)),
            0x2_0002 => Self::CollapseReady,
            0x2_0006 => Self::Pong(wide(2)?),
            0x2_0008 => Self::Event {
                handle: word(2)?,
                event: word(3)?,
                data: [word(4)?, word(5)?],
            },
            k if k == session | 0x8 => Self::Opened {
                status: Status(word(2)?),
                handle: word(3)?,
                token: wide(4)?,
            },
            k if k == session | 0xa || k == session | 0xe => {
                let Some(op) = core.op(word(2)?) else {
                    return Some(Self::Other(kind));
                };
                let status = Status(word(7)?);
                // Only the answers to buffers carry result words.
                let results = matches!(op, Op::Configure | Op::Frame);
                let result = |i| if results { word(i).unwrap_or(0) } else { 0 };
                Self::Done {
                    op,
                    tokens: [wide(3)?, wide(5)?],
                    status: status.or(result(8)),
                    scratch: result(9),
                }
            }
            _ => Self::Other(kind),
        })
    }
}
