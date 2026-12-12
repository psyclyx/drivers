//! IPC3 messages (`include/sound/sof/{header,info,pm,trace}.h`,
//! `include/uapi/sound/sof/abi.h`).
//!
//! An IPC3 message lives in a mailbox: it starts with `struct
//! sof_ipc_cmd_hdr` (`size`, `cmd`), and `cmd` is `0xGCCCNNNN`: global
//! type, command type, id. The doorbell register carries only the busy bit
//! (or, from the firmware, a panic code); the one exception is the compact
//! `PM_GATE` of cAVS 1.8+ sideband IPC (`cnl_compact_ipc_compress()`).

use core::fmt;

use hw::bits::Field;
use hw::bytes::ByteSource;

/// `SOF_IPC_MSG_MAX_SIZE`: the largest message either way.
pub const MSG_MAX_SIZE: usize = 384;
/// `SOF_GLB_TYPE_MASK`: bits 31:28.
pub const GLB_TYPE: Field<u32> = Field::new(28, 4);
/// `SOF_CMD_TYPE_MASK`: bits 27:16.
pub const CMD_TYPE: Field<u32> = Field::new(16, 12);
/// `SOF_IPC_MESSAGE_ID`: bits 15:0.
pub const MSG_ID: Field<u32> = Field::new(0, 16);

/// `SOF_GLB_TYPE(x)`.
#[must_use]
pub const fn glb(x: u32) -> u32 {
    x << 28
}
/// `SOF_CMD_TYPE(x)`.
#[must_use]
pub const fn cmd_type(x: u32) -> u32 {
    (x & 0xfff) << 16
}

/// The global message types (`SOF_IPC_GLB_*`).
pub mod glb {
    use super::glb;
    /// `SOF_IPC_GLB_REPLY`.
    pub const REPLY: u32 = glb(0x1);
    /// `SOF_IPC_GLB_COMPOUND`.
    pub const COMPOUND: u32 = glb(0x2);
    /// `SOF_IPC_GLB_TPLG_MSG`.
    pub const TPLG_MSG: u32 = glb(0x3);
    /// `SOF_IPC_GLB_PM_MSG`.
    pub const PM_MSG: u32 = glb(0x4);
    /// `SOF_IPC_GLB_COMP_MSG`.
    pub const COMP_MSG: u32 = glb(0x5);
    /// `SOF_IPC_GLB_STREAM_MSG`.
    pub const STREAM_MSG: u32 = glb(0x6);
    /// `SOF_IPC_FW_READY`.
    pub const FW_READY: u32 = glb(0x7);
    /// `SOF_IPC_GLB_DAI_MSG`.
    pub const DAI_MSG: u32 = glb(0x8);
    /// `SOF_IPC_GLB_TRACE_MSG`.
    pub const TRACE_MSG: u32 = glb(0x9);
    /// `SOF_IPC_GLB_GDB_DEBUG`.
    pub const GDB_DEBUG: u32 = glb(0xa);
    /// `SOF_IPC_GLB_TEST_MSG`.
    pub const TEST_MSG: u32 = glb(0xb);
    /// `SOF_IPC_GLB_PROBE`.
    pub const PROBE: u32 = glb(0xc);
    /// `SOF_IPC_GLB_DEBUG`.
    pub const DEBUG: u32 = glb(0xd);
}

/// `SOF_IPC_PM_*` command types.
pub mod pm {
    use super::cmd_type;
    /// `SOF_IPC_PM_CTX_SAVE`.
    pub const CTX_SAVE: u32 = cmd_type(0x001);
    /// `SOF_IPC_PM_CTX_RESTORE`.
    pub const CTX_RESTORE: u32 = cmd_type(0x002);
    /// `SOF_IPC_PM_CTX_SIZE`.
    pub const CTX_SIZE: u32 = cmd_type(0x003);
    /// `SOF_IPC_PM_CLK_SET`.
    pub const CLK_SET: u32 = cmd_type(0x004);
    /// `SOF_IPC_PM_CLK_GET`.
    pub const CLK_GET: u32 = cmd_type(0x005);
    /// `SOF_IPC_PM_CLK_REQ`.
    pub const CLK_REQ: u32 = cmd_type(0x006);
    /// `SOF_IPC_PM_CORE_ENABLE`.
    pub const CORE_ENABLE: u32 = cmd_type(0x007);
    /// `SOF_IPC_PM_GATE`.
    pub const GATE: u32 = cmd_type(0x008);
}

/// `SOF_IPC_STREAM_*` / `SOF_IPC_TRACE_*` / `SOF_IPC_TEST_*` command types
/// a host sees from the firmware or sends to probe it.
pub mod cmd {
    use super::cmd_type;
    /// `SOF_IPC_STREAM_TRIG_XRUN`.
    pub const STREAM_TRIG_XRUN: u32 = cmd_type(0x009);
    /// `SOF_IPC_STREAM_POSITION`.
    pub const STREAM_POSITION: u32 = cmd_type(0x00a);
    /// `SOF_IPC_TRACE_DMA_POSITION`.
    pub const TRACE_DMA_POSITION: u32 = cmd_type(0x002);
    /// `SOF_IPC_TEST_IPC_FLOOD`.
    pub const TEST_IPC_FLOOD: u32 = cmd_type(0x001);
    /// `SOF_IPC_DEBUG_MEM_USAGE`.
    pub const DEBUG_MEM_USAGE: u32 = cmd_type(0x001);
    /// `SOF_IPC_COMP_NOTIFICATION`.
    pub const COMP_NOTIFICATION: u32 = cmd_type(0x005);
}

/// `struct sof_ipc_cmd_hdr`.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Default, Hash)]
pub struct CmdHdr {
    /// Size of the whole message.
    pub size: u32,
    /// `SOF_IPC_GLB_* | SOF_IPC_*_* | id`.
    pub cmd: u32,
}

impl CmdHdr {
    /// The wire size.
    pub const SIZE: usize = 8;

    /// A header.
    #[must_use]
    pub const fn new(size: u32, cmd: u32) -> Self {
        Self { size, cmd }
    }

    /// Decode from the first 8 bytes of `src` at `at`.
    #[must_use]
    pub fn read<S: ByteSource + ?Sized>(src: &S, at: usize) -> Self {
        Self {
            size: src.u32_at(at),
            cmd: src.u32_at(at + 4),
        }
    }

    /// Encode.
    #[must_use]
    pub fn to_bytes(self) -> [u8; Self::SIZE] {
        let mut b = [0; 8];
        b[..4].copy_from_slice(&self.size.to_le_bytes());
        b[4..].copy_from_slice(&self.cmd.to_le_bytes());
        b
    }

    /// The global type (`cmd & SOF_GLB_TYPE_MASK`).
    #[must_use]
    pub const fn glb(self) -> u32 {
        self.cmd & (0xf << 28)
    }

    /// The command type (`cmd & SOF_CMD_TYPE_MASK`).
    #[must_use]
    pub const fn cmd_type(self) -> u32 {
        self.cmd & (0xfff << 16)
    }

    /// `SOF_IPC_MESSAGE_ID(cmd)`.
    #[must_use]
    pub const fn id(self) -> u16 {
        self.cmd as u16
    }

    /// `sof_ipc3_rx_msg()`'s size check: at least a header, at most
    /// [`MSG_MAX_SIZE`].
    #[must_use]
    pub const fn size_ok(self) -> bool {
        self.size as usize >= Self::SIZE && self.size as usize <= MSG_MAX_SIZE
    }
}

/// `struct sof_ipc_reply`: the generic reply.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Default)]
pub struct Reply {
    /// Its header (`SOF_IPC_GLB_REPLY`, size of the whole reply).
    pub hdr: CmdHdr,
    /// A negative errno from the firmware, or 0.
    pub error: i32,
}

impl Reply {
    /// The wire size.
    pub const SIZE: usize = 12;

    /// Decode.
    #[must_use]
    pub fn read<S: ByteSource + ?Sized>(src: &S, at: usize) -> Self {
        Self {
            hdr: CmdHdr::read(src, at),
            error: src.u32_at(at + 8).cast_signed(),
        }
    }

    /// The reply `hda_dsp_ipc_get_reply()` makes up for `CTX_SAVE` and
    /// `PM_GATE`, whose real reply cannot be read (the windows are off).
    #[must_use]
    pub const fn synthetic_ok() -> Self {
        Self {
            hdr: CmdHdr::new(Self::SIZE as u32, glb::REPLY),
            error: 0,
        }
    }

    /// Encode (firmware side).
    #[must_use]
    pub fn to_bytes(self) -> [u8; Self::SIZE] {
        let mut b = [0; 12];
        b[..8].copy_from_slice(&self.hdr.to_bytes());
        b[8..].copy_from_slice(&self.error.to_le_bytes());
        b
    }
}

/// How `sof_ipc3_get_reply()` judges a reply to a request expecting
/// `expect` bytes (0: just the generic reply).
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum ReplyCheck {
    /// Good; read this many bytes of it.
    Ok(usize),
    /// `reply->error < 0`.
    Error(i32),
    /// `reply->hdr.size == 0` ("empty reply received").
    Empty,
    /// Larger than the caller's buffer ("reply size exceeds the buffer size").
    TooLarge {
        /// What the firmware said.
        size: u32,
    },
}

impl Reply {
    /// `sof_ipc3_get_reply()`'s checks: an error code wins, an empty size
    /// is an error, a shorter reply than expected shrinks the read, a
    /// longer one fails.
    #[must_use]
    pub const fn check(self, expect: usize) -> ReplyCheck {
        if self.error < 0 {
            return ReplyCheck::Error(self.error);
        }
        if self.hdr.size == 0 {
            return ReplyCheck::Empty;
        }
        if expect == 0 {
            return ReplyCheck::Ok(Self::SIZE);
        }
        if self.hdr.size as usize > expect {
            return ReplyCheck::TooLarge {
                size: self.hdr.size,
            };
        }
        ReplyCheck::Ok(self.hdr.size as usize)
    }
}

/// `struct sof_ipc_pm_gate` (`SOF_IPC_PM_GATE`): header, flags, five
/// reserved words.
#[must_use]
pub fn pm_gate(flags: u32) -> [u8; 32] {
    let mut b = [0; 32];
    b[..8].copy_from_slice(&CmdHdr::new(32, glb::PM_MSG | pm::GATE).to_bytes());
    b[8..12].copy_from_slice(&flags.to_le_bytes());
    b
}

/// `struct sof_ipc_pm_core_config` (`SOF_IPC_PM_CORE_ENABLE`).
#[must_use]
pub fn core_enable(enable_mask: u32) -> [u8; 12] {
    let mut b = [0; 12];
    b[..8].copy_from_slice(&CmdHdr::new(12, glb::PM_MSG | pm::CORE_ENABLE).to_bytes());
    b[8..12].copy_from_slice(&enable_mask.to_le_bytes());
    b
}

/// `struct sof_ipc_pm_ctx` (`CTX_SAVE`/`CTX_RESTORE`; no buffer, no
/// elements: `sof_ipc3_ctx_ipc()`): 76 bytes.
#[must_use]
pub fn pm_ctx(cmd: u32) -> [u8; 76] {
    let mut b = [0; 76];
    b[..8].copy_from_slice(&CmdHdr::new(76, glb::PM_MSG | cmd).to_bytes());
    b
}

/// Is `cmd` one whose reply `hda_dsp_ipc_get_reply()` must not read
/// (`CTX_SAVE`, `PM_GATE`: the memory windows are off by then)?
#[must_use]
pub const fn reply_unreadable(cmd: u32) -> bool {
    cmd == glb::PM_MSG | pm::CTX_SAVE || cmd == glb::PM_MSG | pm::GATE
}

/// The sideband doorbell bits shared by cAVS 1.8+ (`hda-ipc.h`).
pub mod compact {
    /// `HDA_IPC_MSG_COMPACT`: the message is in the doorbell registers.
    pub const MSG_COMPACT: u32 = 1 << 30;
    /// `HDA_IPC_RSP`.
    pub const RSP: u32 = 1 << 29;
    /// `HDA_IPC_TYPE(x)`.
    #[must_use]
    pub const fn ty(x: u32) -> u32 {
        (x & 0x1f) << 24
    }
    /// `HDA_IPC_PM_GATE`.
    pub const PM_GATE: u32 = ty(0x8);
}

/// `HDA_PM_*`: the PM_GATE / `MOD_SET_D0IX` flags.
pub mod pm_flags {
    /// `HDA_PM_NO_DMA_TRACE`.
    pub const NO_DMA_TRACE: u32 = 1 << 4;
    /// `HDA_PM_PCG`: prevent clock gating.
    pub const PCG: u32 = 1 << 3;
    /// `HDA_PM_PPG`: prevent power gating (D0i0).
    pub const PPG: u32 = 1 << 2;
    /// `HDA_PM_PG_STREAMING`.
    pub const PG_STREAMING: u32 = 1 << 1;
}

/// `cnl_compact_ipc_compress()`: a `PM_GATE` message as the two doorbell
/// words (primary without the busy bit, then the flags for the data
/// register); `None` for any other message.
#[must_use]
pub fn compact_pm_gate(msg: &[u8]) -> Option<(u32, u32)> {
    if msg.len() < 12 {
        return None;
    }
    let h = CmdHdr::read(msg, 0);
    (h.cmd == glb::PM_MSG | pm::GATE)
        .then(|| (compact::MSG_COMPACT | compact::PM_GATE, msg.u32_at(8)))
}

/// `SOF_ABI_VER(major, minor, patch)`.
#[must_use]
pub const fn abi_ver(major: u32, minor: u32, patch: u32) -> u32 {
    ((major & 0xff) << 24) | ((minor & 0xfff) << 12) | (patch & 0xfff)
}

/// The ABI this host speaks (`SOF_ABI_VERSION`, 3.23.1).
pub const ABI_VERSION: u32 = abi_ver(3, 23, 1);

/// An ABI version word, `MMmmmppp`.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Hash, Default)]
pub struct Abi(pub u32);

impl Abi {
    /// `SOF_ABI_VERSION_MAJOR`.
    #[must_use]
    pub const fn major(self) -> u32 {
        (self.0 >> 24) & 0xff
    }
    /// `SOF_ABI_VERSION_MINOR`.
    #[must_use]
    pub const fn minor(self) -> u32 {
        (self.0 >> 12) & 0xfff
    }
    /// `SOF_ABI_VERSION_PATCH`.
    #[must_use]
    pub const fn patch(self) -> u32 {
        self.0 & 0xfff
    }
    /// `SOF_ABI_VERSION_INCOMPATIBLE(host, self)`: the majors differ.
    #[must_use]
    pub const fn compatible_with(self, host: u32) -> bool {
        self.major() == Self(host).major()
    }
}

impl fmt::Display for Abi {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        write!(f, "{}:{}:{}", self.major(), self.minor(), self.patch())
    }
}

/// `SOF_IPC_INFO_*` flags of `sof_ipc_fw_ready.flags`.
pub mod info {
    /// `SOF_IPC_INFO_BUILD`.
    pub const BUILD: u64 = 1 << 0;
    /// `SOF_IPC_INFO_LOCKS`.
    pub const LOCKS: u64 = 1 << 1;
    /// `SOF_IPC_INFO_LOCKSV`.
    pub const LOCKSV: u64 = 1 << 2;
    /// `SOF_IPC_INFO_GDB`.
    pub const GDB: u64 = 1 << 3;
    /// `SOF_IPC_INFO_D3_PERSISTENT`: the firmware survives D3 in IMR.
    pub const D3_PERSISTENT: u64 = 1 << 4;
}

/// `struct sof_ipc_fw_version`.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Default)]
pub struct FwVersion {
    /// Major.
    pub major: u16,
    /// Minor.
    pub minor: u16,
    /// Micro.
    pub micro: u16,
    /// Build.
    pub build: u16,
    /// The git tag (`tag[6]`, not terminated when full).
    pub tag: [u8; 6],
    /// `abi_version`.
    pub abi: Abi,
    /// `src_hash`.
    pub src_hash: u32,
}

impl FwVersion {
    /// The wire size (`sizeof(struct sof_ipc_fw_version)`).
    pub const SIZE: usize = 60;

    /// Decode from `src` at `at`.
    #[must_use]
    pub fn read<S: ByteSource + ?Sized>(src: &S, at: usize) -> Self {
        let mut tag = [0; 6];
        src.read_into(at + 34, &mut tag);
        Self {
            major: src.u16_at(at + 4),
            minor: src.u16_at(at + 6),
            micro: src.u16_at(at + 8),
            build: src.u16_at(at + 10),
            tag,
            abi: Abi(src.u32_at(at + 40)),
            src_hash: src.u32_at(at + 44),
        }
    }

    /// Encode (firmware side).
    #[must_use]
    pub fn to_bytes(&self) -> [u8; Self::SIZE] {
        let mut b = [0; Self::SIZE];
        b[..4].copy_from_slice(&(Self::SIZE as u32).to_le_bytes());
        b[4..6].copy_from_slice(&self.major.to_le_bytes());
        b[6..8].copy_from_slice(&self.minor.to_le_bytes());
        b[8..10].copy_from_slice(&self.micro.to_le_bytes());
        b[10..12].copy_from_slice(&self.build.to_le_bytes());
        b[34..40].copy_from_slice(&self.tag);
        b[40..44].copy_from_slice(&self.abi.0.to_le_bytes());
        b[44..48].copy_from_slice(&self.src_hash.to_le_bytes());
        b
    }

    /// The tag as text, up to its first NUL.
    #[must_use]
    pub fn tag_str(&self) -> &str {
        let n = self.tag.iter().position(|&c| c == 0).unwrap_or(6);
        core::str::from_utf8(&self.tag[..n]).unwrap_or("")
    }
}

impl fmt::Display for FwVersion {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        write!(
            f,
            "{}:{}:{}-{} (ABI {})",
            self.major,
            self.minor,
            self.micro,
            self.tag_str(),
            self.abi
        )
    }
}

/// `struct sof_ipc_fw_ready`, sent by the firmware when boot completed.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Default)]
pub struct FwReady {
    /// The header (`SOF_IPC_FW_READY`).
    pub hdr: CmdHdr,
    /// `dspbox_offset`.
    pub dspbox_offset: u32,
    /// `hostbox_offset`.
    pub hostbox_offset: u32,
    /// `dspbox_size`.
    pub dspbox_size: u32,
    /// `hostbox_size`.
    pub hostbox_size: u32,
    /// The firmware version.
    pub version: FwVersion,
    /// `SOF_IPC_INFO_*`.
    pub flags: u64,
}

impl FwReady {
    /// The wire size (`sizeof(struct sof_ipc_fw_ready)`).
    pub const SIZE: usize = 108;

    /// Decode from `src` at `at`.
    #[must_use]
    pub fn read<S: ByteSource + ?Sized>(src: &S, at: usize) -> Self {
        Self {
            hdr: CmdHdr::read(src, at),
            dspbox_offset: src.u32_at(at + 8),
            hostbox_offset: src.u32_at(at + 12),
            dspbox_size: src.u32_at(at + 16),
            hostbox_size: src.u32_at(at + 20),
            version: FwVersion::read(src, at + 24),
            flags: src.u64_at(at + 84),
        }
    }

    /// Encode (firmware side).
    #[must_use]
    pub fn to_bytes(&self) -> [u8; Self::SIZE] {
        let mut b = [0; Self::SIZE];
        b[..8].copy_from_slice(&self.hdr.to_bytes());
        b[8..12].copy_from_slice(&self.dspbox_offset.to_le_bytes());
        b[12..16].copy_from_slice(&self.hostbox_offset.to_le_bytes());
        b[16..20].copy_from_slice(&self.dspbox_size.to_le_bytes());
        b[20..24].copy_from_slice(&self.hostbox_size.to_le_bytes());
        b[24..84].copy_from_slice(&self.version.to_bytes());
        b[84..92].copy_from_slice(&self.flags.to_le_bytes());
        b
    }
}

/// `enum sof_ipc_ext_data`.
pub mod ext {
    /// `SOF_IPC_EXT_UNUSED`.
    pub const UNUSED: u32 = 0;
    /// `SOF_IPC_EXT_WINDOW`.
    pub const WINDOW: u32 = 1;
    /// `SOF_IPC_EXT_CC_INFO`.
    pub const CC_INFO: u32 = 2;
    /// `SOF_IPC_EXT_PROBE_INFO`.
    pub const PROBE_INFO: u32 = 3;
    /// `SOF_IPC_EXT_USER_ABI_INFO`.
    pub const USER_ABI_INFO: u32 = 4;
    /// `sizeof(struct sof_ipc_ext_data_hdr)`.
    pub const HDR_SIZE: usize = 12;
}

/// `enum sof_ipc_region`.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
#[allow(missing_docs)]
pub enum Region {
    /// `SOF_IPC_REGION_DOWNBOX`: host to DSP (the host box).
    Downbox,
    /// `SOF_IPC_REGION_UPBOX`: DSP to host (the DSP box).
    Upbox,
    Trace,
    Debug,
    Stream,
    Regs,
    /// Where an oops lands.
    Exception,
    /// A region this host does not know ("Illegal window info").
    Other(u32),
}

impl Region {
    /// Decode a `SOF_IPC_REGION_*`.
    #[must_use]
    pub const fn decode(v: u32) -> Self {
        match v {
            0 => Self::Downbox,
            1 => Self::Upbox,
            2 => Self::Trace,
            3 => Self::Debug,
            4 => Self::Stream,
            5 => Self::Regs,
            6 => Self::Exception,
            n => Self::Other(n),
        }
    }
    /// Encode.
    #[must_use]
    pub const fn code(self) -> u32 {
        match self {
            Self::Downbox => 0,
            Self::Upbox => 1,
            Self::Trace => 2,
            Self::Debug => 3,
            Self::Stream => 4,
            Self::Regs => 5,
            Self::Exception => 6,
            Self::Other(n) => n,
        }
    }
}

/// `struct sof_ipc_window_elem`.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct WindowElem {
    /// The region.
    pub region: Region,
    /// The platform window id (`get_window_offset(id)`).
    pub id: u32,
    /// `flags`.
    pub flags: u32,
    /// Size in bytes.
    pub size: u32,
    /// Offset in the window.
    pub offset: u32,
}

impl WindowElem {
    /// The wire size.
    pub const SIZE: usize = 24;

    /// Decode.
    #[must_use]
    pub fn read<S: ByteSource + ?Sized>(src: &S, at: usize) -> Self {
        Self {
            region: Region::decode(src.u32_at(at + 4)),
            id: src.u32_at(at + 8),
            flags: src.u32_at(at + 12),
            size: src.u32_at(at + 16),
            offset: src.u32_at(at + 20),
        }
    }

    /// Encode (firmware side).
    #[must_use]
    pub fn to_bytes(&self) -> [u8; Self::SIZE] {
        let mut b = [0; Self::SIZE];
        b[..4].copy_from_slice(&(Self::SIZE as u32).to_le_bytes());
        b[4..8].copy_from_slice(&self.region.code().to_le_bytes());
        b[8..12].copy_from_slice(&self.id.to_le_bytes());
        b[12..16].copy_from_slice(&self.flags.to_le_bytes());
        b[16..20].copy_from_slice(&self.size.to_le_bytes());
        b[20..24].copy_from_slice(&self.offset.to_le_bytes());
        b
    }
}

/// `SOF_IPC_MAX_ELEMS`.
pub const MAX_WINDOWS: usize = 16;

/// The mailbox layout `ipc3_get_windows()` derives from the window list:
/// offsets within the DSP BAR, given `window_offset(id)`.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Default)]
pub struct Boxes {
    /// `dsp_box` (`SOF_IPC_REGION_UPBOX`): DSP-initiated messages.
    pub dsp_box: (u32, u32),
    /// `host_box` (`SOF_IPC_REGION_DOWNBOX`): host messages and replies.
    pub host_box: (u32, u32),
    /// `stream_box`.
    pub stream_box: (u32, u32),
    /// `debug_box`.
    pub debug_box: (u32, u32),
    /// `dsp_oops_offset` (`SOF_IPC_REGION_EXCEPTION`), 0 when absent.
    pub exception: u32,
}

/// Why a window list was refused.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum WindowError {
    /// An unknown region ("Illegal window info").
    Illegal(u32),
    /// No inbox or no outbox ("Illegal mailbox window").
    NoMailbox,
    /// More than [`MAX_WINDOWS`] elements.
    TooMany(u32),
}

impl fmt::Display for WindowError {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        match self {
            Self::Illegal(r) => write!(f, "illegal window region {r}"),
            Self::NoMailbox => f.write_str("illegal mailbox window"),
            Self::TooMany(n) => write!(f, "{n} windows (at most 16)"),
        }
    }
}

impl Boxes {
    /// `ipc3_get_windows()`: fold `windows` into the mailbox layout, with
    /// `window_offset(id)` the BAR offset of window `id` (`None`: unmapped,
    /// skipped like Linux's "No offset for window").
    pub fn from_windows(
        windows: impl IntoIterator<Item = WindowElem>,
        window_offset: impl Fn(u32) -> Option<u32>,
    ) -> Result<Self, WindowError> {
        let mut b = Self::default();
        for w in windows {
            let Some(base) = window_offset(w.id) else {
                continue;
            };
            let at = base.wrapping_add(w.offset);
            match w.region {
                Region::Upbox => b.dsp_box = (at, w.size),
                Region::Downbox => b.host_box = (at, w.size),
                Region::Stream => b.stream_box = (at, w.size),
                Region::Debug => b.debug_box = (at, w.size),
                Region::Exception => b.exception = at,
                Region::Trace | Region::Regs => {}
                Region::Other(r) => return Err(WindowError::Illegal(r)),
            }
        }
        if b.dsp_box.1 == 0 || b.host_box.1 == 0 {
            return Err(WindowError::NoMailbox);
        }
        Ok(b)
    }
}

/// `SOF_IPC_PANIC_MAGIC` / `_MASK` / `_CODE_MASK` (`trace.h`).
pub mod panic {
    /// `SOF_IPC_PANIC_MAGIC`.
    pub const MAGIC: u32 = 0x0dea_d000;
    /// `SOF_IPC_PANIC_MAGIC_MASK`.
    pub const MAGIC_MASK: u32 = 0x0fff_f000;
    /// `SOF_IPC_PANIC_CODE_MASK`.
    pub const CODE_MASK: u32 = 0x0000_0fff;
}

/// `SOF_IPC_PANIC_*`: why the firmware panicked.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
#[allow(missing_docs)]
pub enum PanicCode {
    Mem,
    Work,
    Ipc,
    Arch,
    Platform,
    Task,
    Exception,
    Deadlock,
    Stack,
    Idle,
    Wfi,
    Assert,
    Other(u16),
}

impl PanicCode {
    /// Decode the low 12 bits.
    #[must_use]
    pub const fn decode(code: u32) -> Self {
        match code & panic::CODE_MASK {
            0 => Self::Mem,
            1 => Self::Work,
            2 => Self::Ipc,
            3 => Self::Arch,
            4 => Self::Platform,
            5 => Self::Task,
            6 => Self::Exception,
            7 => Self::Deadlock,
            8 => Self::Stack,
            9 => Self::Idle,
            10 => Self::Wfi,
            11 => Self::Assert,
            n => Self::Other(n as u16),
        }
    }

    /// The full `SOF_IPC_PANIC_*` value.
    #[must_use]
    pub const fn value(self) -> u32 {
        panic::MAGIC
            | match self {
                Self::Mem => 0,
                Self::Work => 1,
                Self::Ipc => 2,
                Self::Arch => 3,
                Self::Platform => 4,
                Self::Task => 5,
                Self::Exception => 6,
                Self::Deadlock => 7,
                Self::Stack => 8,
                Self::Idle => 9,
                Self::Wfi => 10,
                Self::Assert => 11,
                Self::Other(n) => (n as u32) & panic::CODE_MASK,
            }
    }
}

/// `hda_dsp_ipc_irq_thread()` / `cnl_ipc_irq_thread()`: a firmware
/// doorbell value that is a panic (`(msg & MAGIC_MASK) == MAGIC`), and the
/// code it carries.
#[must_use]
pub const fn panic_of(doorbell: u32) -> Option<PanicCode> {
    if doorbell & panic::MAGIC_MASK == panic::MAGIC {
        Some(PanicCode::decode(doorbell))
    } else {
        None
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use proptest::prelude::*;
    use std::vec::Vec;

    #[test]
    fn struct_sizes_and_values() {
        assert_eq!(glb::FW_READY, 0x7000_0000);
        assert_eq!(glb::PM_MSG | pm::GATE, 0x4008_0000);
        assert_eq!(ABI_VERSION, 0x0301_7001);
        assert_eq!(std::format!("{}", Abi(ABI_VERSION)), "3:23:1");
        assert!(Abi(abi_ver(3, 1, 0)).compatible_with(ABI_VERSION));
        assert!(!Abi(abi_ver(4, 0, 0)).compatible_with(ABI_VERSION));
        assert_eq!(pm_gate(5)[..12], [32, 0, 0, 0, 0, 0, 8, 0x40, 5, 0, 0, 0]);
        assert_eq!(
            compact_pm_gate(&pm_gate(0x14)),
            Some(((1 << 30) | (8 << 24), 0x14))
        );
        assert_eq!(compact_pm_gate(&core_enable(1)), None);
        assert!(reply_unreadable(glb::PM_MSG | pm::CTX_SAVE));
        assert!(!reply_unreadable(glb::PM_MSG | pm::CORE_ENABLE));
    }

    #[test]
    fn fw_ready_roundtrip() {
        let r = FwReady {
            hdr: CmdHdr::new(FwReady::SIZE as u32, glb::FW_READY),
            dspbox_offset: 0x81000,
            hostbox_offset: 0xa0000,
            dspbox_size: 0x1000,
            hostbox_size: 0x1000,
            version: FwVersion {
                major: 2,
                minor: 2,
                micro: 0,
                build: 7,
                tag: *b"v2.2\0\0",
                abi: Abi(ABI_VERSION),
                src_hash: 0xdead_beef,
            },
            flags: info::D3_PERSISTENT | info::BUILD,
        };
        let b = r.to_bytes();
        assert_eq!(FwReady::read(&b[..], 0), r);
        assert_eq!(r.version.tag_str(), "v2.2");
        assert_eq!(std::format!("{}", r.version), "2:2:0-v2.2 (ABI 3:23:1)");
    }

    #[test]
    fn windows_fold_into_boxes() {
        let w = |region, id, size, offset| WindowElem {
            region,
            id,
            flags: 0,
            size,
            offset,
        };
        let off = |id| (id < 4).then(|| 0x80000 + id * 0x20000);
        let list = [
            w(Region::Regs, 0, 0x1000, 0),
            w(Region::Upbox, 0, 0x1000, 0x1000),
            w(Region::Downbox, 1, 0x1000, 0),
            w(Region::Exception, 2, 0x800, 0x800),
            w(Region::Stream, 2, 0x800, 0),
            w(Region::Trace, 3, 0x2000, 0),
            w(Region::Debug, 9, 0x2000, 0),
        ];
        let b = Boxes::from_windows(list, off).unwrap();
        assert_eq!(b.dsp_box, (0x81000, 0x1000));
        assert_eq!(b.host_box, (0xa0000, 0x1000));
        assert_eq!(b.exception, 0xc0800);
        assert_eq!(b.stream_box, (0xc0000, 0x800));
        assert_eq!(b.debug_box, (0, 0));
        assert_eq!(
            Boxes::from_windows([w(Region::Upbox, 0, 1, 0)], off),
            Err(WindowError::NoMailbox)
        );
        assert_eq!(
            Boxes::from_windows([w(Region::Other(7), 0, 1, 0)], off),
            Err(WindowError::Illegal(7))
        );
    }

    #[test]
    fn reply_checks() {
        let r = |size, error| Reply {
            hdr: CmdHdr::new(size, glb::REPLY),
            error,
        };
        assert_eq!(r(12, -22).check(0), ReplyCheck::Error(-22));
        assert_eq!(r(0, 0).check(0), ReplyCheck::Empty);
        assert_eq!(r(12, 0).check(0), ReplyCheck::Ok(12));
        assert_eq!(r(20, 0).check(32), ReplyCheck::Ok(20));
        assert_eq!(r(40, 0).check(32), ReplyCheck::TooLarge { size: 40 });
        let b = r(12, -5).to_bytes();
        assert_eq!(Reply::read(&b[..], 0), r(12, -5));
    }

    #[test]
    fn panics() {
        assert_eq!(panic_of(0x0dea_d006), Some(PanicCode::Exception));
        assert_eq!(panic_of(0x8dea_d00b), Some(PanicCode::Assert));
        assert_eq!(panic_of(0x7000_0000), None);
        assert_eq!(PanicCode::Stack.value(), 0x0dea_d008);
    }

    proptest! {
        #[test]
        fn panic_codes_roundtrip(c in 0u32..0x1000) {
            let p = PanicCode::decode(c);
            prop_assert_eq!(p.value(), panic::MAGIC | c);
            prop_assert_eq!(panic_of(p.value()), Some(p));
        }

        #[test]
        fn cmd_header_roundtrip(size in any::<u32>(), cmd in any::<u32>()) {
            let h = CmdHdr::new(size, cmd);
            prop_assert_eq!(CmdHdr::read(&h.to_bytes()[..], 0), h);
            prop_assert_eq!(h.glb() | h.cmd_type() | h.id() as u32, cmd);
            prop_assert_eq!(h.size_ok(), (8..=384).contains(&size));
        }

        #[test]
        fn window_elems_roundtrip(r in 0u32..10, id in any::<u32>(), fl in any::<u32>(),
                                  size in any::<u32>(), off in any::<u32>()) {
            let w = WindowElem { region: Region::decode(r), id, flags: fl, size, offset: off };
            prop_assert_eq!(WindowElem::read(&w.to_bytes()[..], 0), w);
        }

        #[test]
        fn boxes_take_the_last_window_of_each_kind(n in 1usize..8, seed in any::<u32>()) {
            let list: Vec<WindowElem> = (0..n as u32).map(|i| WindowElem {
                region: if i % 2 == 0 { Region::Upbox } else { Region::Downbox },
                id: 0, flags: 0, size: seed.wrapping_add(i) | 1, offset: i * 16,
            }).collect();
            let r = Boxes::from_windows(list.iter().copied(), |_| Some(0x80000));
            if n == 1 {
                prop_assert_eq!(r, Err(WindowError::NoMailbox));
            } else {
                let b = r.unwrap();
                let last = |k: Region| list.iter().rev().find(|w| w.region == k).unwrap();
                prop_assert_eq!(b.dsp_box.1, last(Region::Upbox).size);
                prop_assert_eq!(b.host_box.0, 0x80000 + last(Region::Downbox).offset);
            }
        }
    }
}
