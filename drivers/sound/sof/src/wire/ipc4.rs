//! IPC4 messages (`include/sound/sof/ipc4/header.h`): a 64-bit header in
//! two doorbell registers (`primary`, `extension`) plus an optional
//! mailbox payload.
//!
//! The primary word is shared by every message: bit 31 is the doorbell's
//! busy bit (never part of the message), bit 30 the target (global
//! firmware message or module message), bit 29 the direction (request or
//! reply) and bits 28:24 the type; the rest is type specific. A reply
//! carries the request's target and type with the direction bit set and
//! its status in bits 23:0 (`SOF_IPC4_REPLY_STATUS`).

use core::fmt;

use hw::bits::Field;

/// `SOF_IPC4_MSG_MAX_SIZE`: the largest mailbox payload either way.
pub const MSG_MAX_SIZE: usize = 4096;

/// `SOF_IPC4_MSG_TARGET_MASK`: bit 30.
pub const TARGET: Field<u32> = Field::new(30, 1);
/// `SOF_IPC4_MSG_DIR_MASK`: bit 29.
pub const DIR: Field<u32> = Field::new(29, 1);
/// `SOF_IPC4_MSG_TYPE_MASK`: bits 28:24.
pub const TYPE: Field<u32> = Field::new(24, 5);
/// `SOF_IPC4_REPLY_STATUS`: bits 23:0 of a reply.
pub const REPLY_STATUS: Field<u32> = Field::new(0, 24);
/// `SOF_IPC4_NOTIFICATION_TYPE_MASK`: bits 23:16 of a notification.
pub const NOTIFICATION_TYPE: Field<u32> = Field::new(16, 8);
/// `SOF_IPC4_LOG_CORE_MASK`: bits 15:12 of a log-buffer notification.
pub const LOG_CORE: Field<u32> = Field::new(12, 4);
/// `SOF_IPC4_FW_READY_LIB_RESTORED`: bit 15 of `FW_READY`.
pub const FW_READY_LIB_RESTORED: u32 = 1 << 15;
/// `SOF_IPC4_MOD_INSTANCE_MASK`: bits 23:16 of a module message.
pub const MOD_INSTANCE: Field<u32> = Field::new(16, 8);
/// `SOF_IPC4_MOD_ID_MASK`: bits 15:0 of a module message.
pub const MOD_ID: Field<u32> = Field::new(0, 16);
/// `SOF_IPC4_MOD_EXT_MSG_SIZE_MASK`: bits 19:0 of a large-config extension.
pub const EXT_MSG_SIZE: Field<u32> = Field::new(0, 20);
/// `SOF_IPC4_MOD_EXT_MSG_PARAM_ID_MASK`: bits 27:20.
pub const EXT_MSG_PARAM_ID: Field<u32> = Field::new(20, 8);
/// `SOF_IPC4_MOD_EXT_MSG_LAST_BLOCK_MASK`: bit 28.
pub const EXT_MSG_LAST_BLOCK: u32 = 1 << 28;
/// `SOF_IPC4_MOD_EXT_MSG_FIRST_BLOCK_MASK`: bit 29.
pub const EXT_MSG_FIRST_BLOCK: u32 = 1 << 29;
/// `SOF_IPC4_GLB_LOAD_LIBRARY_LIB_ID_SHIFT`: the library id in bits 23:16.
pub const LOAD_LIBRARY_LIB_ID: Field<u32> = Field::new(16, 8);
/// The DMA id (host stream tag minus one) of `LOAD_LIBRARY[_PREPARE]`.
pub const LOAD_LIBRARY_DMA_ID: Field<u32> = Field::new(0, 5);
/// The message bits of a doorbell register (`*_MSG_MASK`, bits 30:0).
pub const MSG_MASK: u32 = 0x7fff_ffff;

/// `SOF_IPC4_MOD_INIT_BASEFW_MOD_ID` / `_INSTANCE_ID`: the base firmware
/// as a module.
pub const BASEFW_MODULE: (u16, u8) = (0, 0);

#[inline]
const fn put(f: Field<u32>, v: u32) -> u32 {
    (v & ((1u64 << f.width) - 1) as u32) << f.shift
}

#[inline]
const fn msk(f: Field<u32>) -> u32 {
    hw::bits::mask_u64(f.shift, f.width) as u32
}

#[inline]
const fn get(raw: u32, f: Field<u32>) -> u32 {
    (raw >> f.shift) & ((1u64 << f.width) - 1) as u32
}

/// `enum sof_ipc4_msg_target`.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
#[repr(u8)]
pub enum Target {
    /// `SOF_IPC4_FW_GEN_MSG`.
    FwGen = 0,
    /// `SOF_IPC4_MODULE_MSG`.
    Module = 1,
}

/// `enum sof_ipc4_global_msg`.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
#[repr(u8)]
#[allow(missing_docs)]
pub enum GlobalType {
    BootConfig = 0,
    RomControl = 1,
    IpcGatewayCmd = 2,
    PerfMeasurementsCmd = 13,
    ChainDma = 14,
    LoadMultipleModules = 15,
    UnloadMultipleModules = 16,
    CreatePipeline = 17,
    DeletePipeline = 18,
    SetPipelineState = 19,
    GetPipelineState = 20,
    GetPipelineContextSize = 21,
    SavePipeline = 22,
    RestorePipeline = 23,
    /// Loads a library over a host DMA (the code loader).
    LoadLibrary = 24,
    /// Prepares the host DMA for `LoadLibrary`.
    LoadLibraryPrepare = 25,
    InternalMessage = 26,
    /// Firmware to host.
    Notification = 27,
}

/// `enum sof_ipc4_module_type`.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
#[repr(u8)]
#[allow(missing_docs)]
pub enum ModuleType {
    InitInstance = 0,
    ConfigGet = 1,
    ConfigSet = 2,
    LargeConfigGet = 3,
    LargeConfigSet = 4,
    Bind = 5,
    Unbind = 6,
    /// Core power states (`struct sof_ipc4_dx_state_info` payload).
    SetDx = 7,
    /// D0i3 entry/exit, flags in the extension.
    SetD0ix = 8,
    EnterModuleRestore = 9,
    ExitModuleRestore = 10,
    DeleteInstance = 11,
}

/// `enum sof_ipc4_base_fw_params`: base firmware large-config parameters.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
#[repr(u8)]
#[allow(missing_docs)]
pub enum BaseFwParam {
    EnableLogs = 6,
    /// The firmware configuration tuples ([`FwConfig`]).
    FwConfig = 7,
    HwConfigGet = 8,
    ModulesInfoGet = 9,
    LibrariesInfoGet = 16,
    SystemTime = 20,
    MicPrivacyStateChange = 35,
}

/// `enum sof_ipc4_notification_type`.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
#[allow(missing_docs)]
pub enum Notification {
    PhraseDetected,
    /// A pipeline or module instance event ([`RESOURCE_EVENT_SIZE`] bytes).
    ResourceEvent,
    /// The debug log buffer of a core changed.
    LogBufferStatus {
        core: u8,
    },
    TimestampCaptured,
    /// Boot finished; `lib_restored` is bit 15 (libraries restored from IMR).
    FwReady {
        lib_restored: bool,
    },
    AudioClassifierResult,
    /// The firmware caught an exception: a crash.
    ExceptionCaught,
    /// A module notification ([`MODULE_NOTIFICATION_SIZE`] bytes and the
    /// event data after).
    ModuleNotification,
    ProbeDataAvailable,
    AsyncMessageService,
    /// A type this host does not know.
    Other(u8),
}

/// `sizeof(struct sof_ipc4_notify_resource_data)`.
pub const RESOURCE_EVENT_SIZE: usize = 40;
/// `sizeof(struct sof_ipc4_notify_module_data)` without the event data.
pub const MODULE_NOTIFICATION_SIZE: usize = 12;

impl Notification {
    /// Decode the notification type of `primary`.
    #[must_use]
    pub const fn decode(primary: u32) -> Self {
        match get(primary, NOTIFICATION_TYPE) as u8 {
            4 => Self::PhraseDetected,
            5 => Self::ResourceEvent,
            6 => Self::LogBufferStatus {
                core: get(primary, LOG_CORE) as u8,
            },
            7 => Self::TimestampCaptured,
            8 => Self::FwReady {
                lib_restored: primary & FW_READY_LIB_RESTORED != 0,
            },
            9 => Self::AudioClassifierResult,
            10 => Self::ExceptionCaught,
            12 => Self::ModuleNotification,
            14 => Self::ProbeDataAvailable,
            15 => Self::AsyncMessageService,
            n => Self::Other(n),
        }
    }

    /// The type number (`SOF_IPC4_NOTIFY_*`).
    #[must_use]
    pub const fn code(self) -> u8 {
        match self {
            Self::PhraseDetected => 4,
            Self::ResourceEvent => 5,
            Self::LogBufferStatus { .. } => 6,
            Self::TimestampCaptured => 7,
            Self::FwReady { .. } => 8,
            Self::AudioClassifierResult => 9,
            Self::ExceptionCaught => 10,
            Self::ModuleNotification => 12,
            Self::ProbeDataAvailable => 14,
            Self::AsyncMessageService => 15,
            Self::Other(n) => n,
        }
    }

    /// The fixed payload `sof_ipc4_rx_msg()` reads from the inbox for this
    /// type (0: the header is the whole message).
    #[must_use]
    pub const fn payload_len(self) -> usize {
        match self {
            Self::ResourceEvent => RESOURCE_EVENT_SIZE,
            Self::ModuleNotification => MODULE_NOTIFICATION_SIZE,
            _ => 0,
        }
    }
}

/// An IPC4 header: the two words the doorbell carries (`struct
/// sof_ipc4_msg`'s `primary` and `extension`).
#[derive(Debug, Clone, Copy, PartialEq, Eq, Default, Hash)]
pub struct Header {
    /// The primary word (bits 30:0; bit 31 is the doorbell's).
    pub primary: u32,
    /// The extension word.
    pub extension: u32,
}

impl Header {
    /// A header from its two words, dropping the doorbell bit.
    #[must_use]
    pub const fn new(primary: u32, extension: u32) -> Self {
        Self {
            primary: primary & MSG_MASK,
            extension,
        }
    }

    /// A global (firmware-generic) request of `ty`; `rest` fills bits 23:0.
    #[must_use]
    pub const fn global(ty: GlobalType, rest: u32, extension: u32) -> Self {
        Self::new(
            put(TYPE, ty as u32) | put(TARGET, Target::FwGen as u32) | (rest & 0x00ff_ffff),
            extension,
        )
    }

    /// A module request of `ty` to `module_id`/`instance`.
    #[must_use]
    pub const fn module(ty: ModuleType, module_id: u16, instance: u8, extension: u32) -> Self {
        Self::new(
            put(TYPE, ty as u32)
                | put(TARGET, Target::Module as u32)
                | put(MOD_INSTANCE, instance as u32)
                | put(MOD_ID, module_id as u32),
            extension,
        )
    }

    /// `LARGE_CONFIG_GET` of `param` from a module, the whole reply in one
    /// block of at most `size` bytes (`sof_ipc4_set_get_data()` for a
    /// payload that fits the mailbox: first and last block).
    #[must_use]
    pub const fn large_config_get(module_id: u16, instance: u8, param: u8, size: u32) -> Self {
        Self::module(
            ModuleType::LargeConfigGet,
            module_id,
            instance,
            put(EXT_MSG_SIZE, size)
                | put(EXT_MSG_PARAM_ID, param as u32)
                | EXT_MSG_FIRST_BLOCK
                | EXT_MSG_LAST_BLOCK,
        )
    }

    /// `LARGE_CONFIG_SET` of `param`, one block of `size` bytes.
    #[must_use]
    pub const fn large_config_set(module_id: u16, instance: u8, param: u8, size: u32) -> Self {
        Self::module(
            ModuleType::LargeConfigSet,
            module_id,
            instance,
            put(EXT_MSG_SIZE, size)
                | put(EXT_MSG_PARAM_ID, param as u32)
                | EXT_MSG_FIRST_BLOCK
                | EXT_MSG_LAST_BLOCK,
        )
    }

    /// `sof_ipc4_query_fw_configuration()`: the base firmware's
    /// `FW_CONFIG` tuples, up to `size` bytes.
    #[must_use]
    pub const fn fw_config(size: u32) -> Self {
        Self::large_config_get(
            BASEFW_MODULE.0,
            BASEFW_MODULE.1,
            BaseFwParam::FwConfig as u8,
            size,
        )
    }

    /// `sof_ipc4_set_core_state()`: `MOD_SET_DX` (payload [`DxState`]).
    #[must_use]
    pub const fn set_dx() -> Self {
        Self::module(ModuleType::SetDx, 0, 0, 0)
    }

    /// `sof_ipc4_set_pm_gate()`: `MOD_SET_D0IX` with the PM flags in the
    /// extension (`HDA_PM_*`).
    #[must_use]
    pub const fn set_d0ix(flags: u32) -> Self {
        Self::module(ModuleType::SetD0ix, 0, 0, flags)
    }

    /// `hda_dsp_ipc4_load_library()` stage 1: prepare host DMA `dma_id`.
    #[must_use]
    pub const fn load_library_prepare(dma_id: u8) -> Self {
        Self::global(
            GlobalType::LoadLibraryPrepare,
            put(LOAD_LIBRARY_DMA_ID, dma_id as u32),
            0,
        )
    }

    /// `hda_dsp_ipc4_load_library()` stage 2: load library `lib_id` from
    /// host DMA `dma_id`.
    #[must_use]
    pub const fn load_library(dma_id: u8, lib_id: u8) -> Self {
        Self::global(
            GlobalType::LoadLibrary,
            put(LOAD_LIBRARY_DMA_ID, dma_id as u32) | put(LOAD_LIBRARY_LIB_ID, lib_id as u32),
            0,
        )
    }

    /// The `FW_READY` notification a firmware sends at the end of boot.
    #[must_use]
    pub const fn fw_ready(lib_restored: bool) -> Self {
        Self::notification(
            8,
            if lib_restored {
                FW_READY_LIB_RESTORED
            } else {
                0
            },
        )
    }

    /// A notification of type `ty` (firmware side); `rest` fills bits 15:0.
    #[must_use]
    pub const fn notification(ty: u8, rest: u32) -> Self {
        Self::new(
            put(TYPE, GlobalType::Notification as u32)
                | put(NOTIFICATION_TYPE, ty as u32)
                | (rest & 0xffff),
            0,
        )
    }

    /// The reply to `self` with `status` (firmware side).
    #[must_use]
    pub const fn reply(self, status: u32, extension: u32) -> Self {
        Self::new(
            (self.primary & (msk(TARGET) | msk(TYPE))) | put(DIR, 1) | put(REPLY_STATUS, status),
            extension,
        )
    }

    /// The target.
    #[must_use]
    pub const fn target(self) -> Target {
        if get(self.primary, TARGET) == 1 {
            Target::Module
        } else {
            Target::FwGen
        }
    }

    /// `SOF_IPC4_MSG_TYPE_GET`.
    #[must_use]
    pub const fn ty(self) -> u8 {
        get(self.primary, TYPE) as u8
    }

    /// Is this a reply (`SOF_IPC4_MSG_DIR_MASK`)?
    #[must_use]
    pub const fn is_reply(self) -> bool {
        get(self.primary, DIR) == 1
    }

    /// Is this a notification (`SOF_IPC4_MSG_IS_NOTIFICATION`)? Only a
    /// firmware-generic request of type `NOTIFICATION` is.
    #[must_use]
    pub const fn is_notification(self) -> bool {
        !self.is_reply()
            && matches!(self.target(), Target::FwGen)
            && self.ty() == GlobalType::Notification as u8
    }

    /// The notification, when this is one.
    #[must_use]
    pub const fn notification_kind(self) -> Option<Notification> {
        if self.is_notification() {
            Some(Notification::decode(self.primary))
        } else {
            None
        }
    }

    /// A reply's status (`SOF_IPC4_REPLY_STATUS`).
    #[must_use]
    pub const fn status(self) -> Status {
        Status(get(self.primary, REPLY_STATUS))
    }

    /// Does `self` answer `request` (same target and type, reply bit set)?
    #[must_use]
    pub const fn answers(self, request: Self) -> bool {
        self.is_reply()
            && get(self.primary, TARGET) == get(request.primary, TARGET)
            && self.ty() == request.ty()
    }

    /// Is this a module `LARGE_CONFIG_GET` (whose reply carries a payload)?
    #[must_use]
    pub const fn is_large_config_get(self) -> bool {
        matches!(self.target(), Target::Module) && self.ty() == ModuleType::LargeConfigGet as u8
    }

    /// The `MOD_EXT_MSG_SIZE` of a large-config message.
    #[must_use]
    pub const fn ext_size(self) -> u32 {
        get(self.extension, EXT_MSG_SIZE)
    }

    /// Is this a PM message (`hda_dsp_ipc4_pm_msg()`: `MOD_SET_DX` or
    /// `MOD_SET_D0IX`), after which Linux does not re-arm D0i3 entry?
    #[must_use]
    pub const fn is_pm(self) -> bool {
        matches!(self.target(), Target::Module)
            && (self.ty() == ModuleType::SetDx as u8 || self.ty() == ModuleType::SetD0ix as u8)
    }
}

/// A reply status (`SOF_IPC4_REPLY_STATUS`): 0 is success, the rest are
/// the firmware's codes (`ipc4_status[]` in `ipc4.c`).
#[derive(Debug, Clone, Copy, PartialEq, Eq, Hash)]
pub struct Status(pub u32);

/// How `sof_ipc4_check_reply_status()` classifies a failed status.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum StatusClass {
    /// `-EOPNOTSUPP` (2, 15).
    Unsupported,
    /// `-ENOENT` (reserved, removed codes).
    Removed,
    /// `-EBUSY` (4, 150, 151).
    Busy,
    /// `-EINVAL` (everything else).
    Invalid,
}

/// `ipc4_status[]`: the firmware's status messages.
const STATUS_TEXT: &[(u32, &str)] = &[
    (0, "The operation was successful"),
    (1, "Invalid parameter specified"),
    (2, "Unknown message type specified"),
    (
        3,
        "Not enough space in the IPC reply buffer to complete the request",
    ),
    (4, "The system or resource is busy"),
    (5, "Replaced ADSP IPC PENDING (unused)"),
    (6, "Unknown error while processing the request"),
    (7, "Unsupported operation requested"),
    (8, "Reserved (ADSP_STAGE_UNINITIALIZED removed)"),
    (9, "Specified resource not found"),
    (
        10,
        "A resource's ID requested to be created is already assigned",
    ),
    (11, "Reserved (ADSP_IPC_OUT_OF_MIPS removed)"),
    (12, "Required resource is in invalid state"),
    (13, "Requested power transition failed to complete"),
    (14, "Manifest of the library being loaded is invalid"),
    (
        15,
        "Requested service or data is unavailable on the target platform",
    ),
    (42, "Library target address is out of storage memory range"),
    (43, "Reserved"),
    (44, "Image verification by CSE failed"),
    (100, "General module management error"),
    (101, "Module loading failed"),
    (102, "Integrity check of the loaded module content failed"),
    (103, "Attempt to unload code of the module in use"),
    (
        104,
        "Other failure of module instance initialization request",
    ),
    (105, "Reserved (ADSP_IPC_OUT_OF_MIPS removed)"),
    (106, "Reserved (ADSP_IPC_CONFIG_GET_ERROR removed)"),
    (107, "Reserved (ADSP_IPC_CONFIG_SET_ERROR removed)"),
    (108, "Reserved (ADSP_IPC_LARGE_CONFIG_GET_ERROR removed)"),
    (109, "Reserved (ADSP_IPC_LARGE_CONFIG_SET_ERROR removed)"),
    (110, "Invalid (out of range) module ID provided"),
    (111, "Invalid module instance ID provided"),
    (112, "Invalid queue (pin) ID provided"),
    (113, "Invalid destination queue (pin) ID provided"),
    (
        114,
        "Reserved (ADSP_IPC_BIND_UNBIND_DST_SINK_UNSUPPORTED removed)",
    ),
    (115, "Reserved (ADSP_IPC_UNLOAD_INST_EXISTS removed)"),
    (116, "Invalid target code ID provided"),
    (
        117,
        "Injection DMA buffer is too small for probing the input pin",
    ),
    (
        118,
        "Extraction DMA buffer is too small for probing the output pin",
    ),
    (120, "Invalid ID of configuration item provided in TLV list"),
    (
        121,
        "Invalid length of configuration item provided in TLV list",
    ),
    (122, "Invalid structure of configuration item provided"),
    (140, "Initialization of DMA Gateway failed"),
    (141, "Invalid ID of gateway provided"),
    (142, "Setting state of DMA Gateway failed"),
    (
        143,
        "DMA_CONTROL message targeting gateway not allocated yet",
    ),
    (150, "Attempt to configure SCLK while I2S port is running"),
    (151, "Attempt to configure MCLK while I2S port is running"),
    (152, "Attempt to stop SCLK that is not running"),
    (153, "Attempt to stop MCLK that is not running"),
    (160, "Reserved (ADSP_IPC_PIPELINE_NOT_INITIALIZED removed)"),
    (161, "Reserved (ADSP_IPC_PIPELINE_NOT_EXIST removed)"),
    (162, "Reserved (ADSP_IPC_PIPELINE_SAVE_FAILED removed)"),
    (163, "Reserved (ADSP_IPC_PIPELINE_RESTORE_FAILED removed)"),
    (165, "Reserved (ADSP_IPC_PIPELINE_ALREADY_EXISTS removed)"),
];

impl Status {
    /// Success.
    pub const OK: Self = Self(0);

    /// Is this success?
    #[must_use]
    pub const fn is_ok(self) -> bool {
        self.0 == 0
    }

    /// The firmware's message for this status, when it is a known one.
    #[must_use]
    pub fn message(self) -> Option<&'static str> {
        STATUS_TEXT
            .iter()
            .find(|(c, _)| *c == self.0)
            .map(|(_, t)| *t)
    }

    /// `sof_ipc4_check_reply_status()`'s classification of a failure.
    #[must_use]
    pub const fn class(self) -> StatusClass {
        match self.0 {
            2 | 15 => StatusClass::Unsupported,
            8 | 11 | 105..=109 | 114..=115 | 160..=163 | 165 => StatusClass::Removed,
            4 | 150 | 151 => StatusClass::Busy,
            _ => StatusClass::Invalid,
        }
    }
}

impl fmt::Display for Status {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        match self.message() {
            Some(t) => write!(f, "{} - {t}", self.0),
            None => write!(f, "{} - Unknown", self.0),
        }
    }
}

/// `struct sof_ipc4_dx_state_info`: the `MOD_SET_DX` payload.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct DxState {
    /// The cores the change applies to.
    pub core_mask: u32,
    /// Per core: 1 puts it in D0, 0 in D3.
    pub dx_mask: u32,
}

impl DxState {
    /// The wire size.
    pub const SIZE: usize = 8;

    /// `sof_ipc4_set_core_state()` for one core.
    #[must_use]
    pub const fn core(core: u8, on: bool) -> Self {
        let bit = 1u32 << (core & 31);
        Self {
            core_mask: bit,
            dx_mask: if on { bit } else { 0 },
        }
    }

    /// Encode.
    #[must_use]
    pub fn to_bytes(self) -> [u8; Self::SIZE] {
        let mut b = [0; Self::SIZE];
        b[..4].copy_from_slice(&self.core_mask.to_le_bytes());
        b[4..].copy_from_slice(&self.dx_mask.to_le_bytes());
        b
    }
}

/// `enum sof_ipc4_fw_config_params`: the tuple types of `FW_CONFIG`
/// this host reads.
pub mod fw_cfg {
    /// `SOF_IPC4_FW_CFG_FW_VERSION`: four `u16`s.
    pub const FW_VERSION: u32 = 0;
    /// `SOF_IPC4_FW_CFG_DL_MAILBOX_BYTES`.
    pub const DL_MAILBOX_BYTES: u32 = 6;
    /// `SOF_IPC4_FW_CFG_UL_MAILBOX_BYTES`.
    pub const UL_MAILBOX_BYTES: u32 = 7;
    /// `SOF_IPC4_FW_CFG_TRACE_LOG_BYTES`.
    pub const TRACE_LOG_BYTES: u32 = 8;
    /// `SOF_IPC4_FW_CFG_MAX_PPL_COUNT`.
    pub const MAX_PPL_COUNT: u32 = 9;
    /// `SOF_IPC4_FW_CFG_MAX_LIBS_COUNT`.
    pub const MAX_LIBS_COUNT: u32 = 17;
}

/// One `struct sof_ipc4_tuple`: a type, and `value` bytes.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct Tuple<'a> {
    /// The tuple type.
    pub ty: u32,
    /// The value bytes (`size` of them).
    pub value: &'a [u8],
}

impl Tuple<'_> {
    /// The first `u32` of the value, if it has one.
    #[must_use]
    pub fn u32(&self) -> Option<u32> {
        self.value
            .get(..4)
            .map(|b| u32::from_le_bytes([b[0], b[1], b[2], b[3]]))
    }
}

/// The tuples of a `FW_CONFIG` (or `HW_CONFIG`) reply, in order. Stops at
/// the end of the bytes, at a header that does not fit, or at a value that
/// would run past the end (`sof_ipc4_query_fw_configuration()` trusts the
/// firmware; this does not).
#[derive(Debug, Clone)]
pub struct Tuples<'a> {
    rest: &'a [u8],
}

impl<'a> Tuples<'a> {
    /// The tuples in `bytes`.
    #[must_use]
    pub const fn new(bytes: &'a [u8]) -> Self {
        Self { rest: bytes }
    }
}

impl<'a> Iterator for Tuples<'a> {
    type Item = Tuple<'a>;

    fn next(&mut self) -> Option<Tuple<'a>> {
        if self.rest.len() < 8 {
            self.rest = &[];
            return None;
        }
        let ty = u32::from_le_bytes([self.rest[0], self.rest[1], self.rest[2], self.rest[3]]);
        let size = u32::from_le_bytes([self.rest[4], self.rest[5], self.rest[6], self.rest[7]]);
        let body = &self.rest[8..];
        if size as usize > body.len() {
            self.rest = &[];
            return None;
        }
        let (value, rest) = body.split_at(size as usize);
        self.rest = rest;
        Some(Tuple { ty, value })
    }
}

/// `struct sof_ipc4_fw_version`.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Default)]
pub struct FwVersion {
    /// Major.
    pub major: u16,
    /// Minor.
    pub minor: u16,
    /// Hotfix.
    pub hotfix: u16,
    /// Build.
    pub build: u16,
}

impl fmt::Display for FwVersion {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        write!(
            f,
            "{}.{}.{}.{}",
            self.major, self.minor, self.hotfix, self.build
        )
    }
}

/// What `sof_ipc4_query_fw_configuration()` keeps from `FW_CONFIG`.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Default)]
pub struct FwConfig {
    /// `FW_VERSION`.
    pub version: Option<FwVersion>,
    /// `DL_MAILBOX_BYTES`.
    pub dl_mailbox_bytes: Option<u32>,
    /// `UL_MAILBOX_BYTES`.
    pub ul_mailbox_bytes: Option<u32>,
    /// `TRACE_LOG_BYTES`.
    pub trace_log_bytes: Option<u32>,
    /// `MAX_PPL_COUNT`.
    pub max_pipelines: Option<u32>,
    /// `MAX_LIBS_COUNT`; Linux treats 0 as 1.
    pub max_libs: Option<u32>,
}

impl FwConfig {
    /// Read the tuples of a `FW_CONFIG` reply.
    #[must_use]
    pub fn parse(bytes: &[u8]) -> Self {
        let mut c = Self::default();
        for t in Tuples::new(bytes) {
            match t.ty {
                fw_cfg::FW_VERSION if t.value.len() >= 8 => {
                    let w = |i: usize| u16::from_le_bytes([t.value[i], t.value[i + 1]]);
                    c.version = Some(FwVersion {
                        major: w(0),
                        minor: w(2),
                        hotfix: w(4),
                        build: w(6),
                    });
                }
                fw_cfg::DL_MAILBOX_BYTES => c.dl_mailbox_bytes = t.u32(),
                fw_cfg::UL_MAILBOX_BYTES => c.ul_mailbox_bytes = t.u32(),
                fw_cfg::TRACE_LOG_BYTES => c.trace_log_bytes = t.u32(),
                fw_cfg::MAX_PPL_COUNT => c.max_pipelines = t.u32(),
                fw_cfg::MAX_LIBS_COUNT => c.max_libs = t.u32().map(|n| n.max(1)),
                _ => {}
            }
        }
        c
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use proptest::prelude::*;
    use std::vec::Vec;

    #[test]
    fn field_positions_match_linux() {
        assert_eq!(TARGET.mask(), 1 << 30);
        assert_eq!(DIR.mask(), 1 << 29);
        assert_eq!(TYPE.mask(), 0x1f00_0000);
        assert_eq!(REPLY_STATUS.mask(), 0x00ff_ffff);
        assert_eq!(NOTIFICATION_TYPE.mask(), 0x00ff_0000);
        assert_eq!(MOD_INSTANCE.mask(), 0x00ff_0000);
        assert_eq!(EXT_MSG_SIZE.mask(), 0x000f_ffff);
        assert_eq!(EXT_MSG_PARAM_ID.mask(), 0x0ff0_0000);
    }

    #[test]
    fn linux_encodings() {
        // sof_ipc4_query_fw_configuration(): MODULE_MSG | REQUEST | mod 0 inst 0,
        // ext = PARAM_ID(FW_CONFIG); the LARGE_CONFIG_GET type and block flags
        // come from sof_ipc4_set_get_data().
        let h = Header::fw_config(4096);
        assert_eq!(h.primary, (1 << 30) | (3 << 24));
        assert_eq!(h.extension, 4096 | (7 << 20) | (1 << 28) | (1 << 29));
        // hda_dsp_ipc4_load_library(): stream tag 1 -> dma id 0, lib 2.
        assert_eq!(Header::load_library_prepare(0).primary, 25 << 24);
        assert_eq!(
            Header::load_library(3, 2).primary,
            (24 << 24) | (2 << 16) | 3
        );
        assert_eq!(Header::set_d0ix(0x4).primary, (1 << 30) | (8 << 24));
        assert_eq!(Header::set_d0ix(0x4).extension, 4);
        assert!(Header::set_dx().is_pm() && Header::set_d0ix(0).is_pm());
        assert!(!Header::fw_config(0).is_pm());
        assert_eq!(DxState::core(0, true).to_bytes(), [1, 0, 0, 0, 1, 0, 0, 0]);
        assert_eq!(DxState::core(2, false).to_bytes(), [4, 0, 0, 0, 0, 0, 0, 0]);
    }

    #[test]
    fn notifications() {
        let r = Header::fw_ready(true);
        assert!(r.is_notification());
        assert_eq!(
            r.notification_kind(),
            Some(Notification::FwReady { lib_restored: true })
        );
        assert_eq!(r.primary, (27 << 24) | (8 << 16) | (1 << 15));
        let log = Header::new((27 << 24) | (6 << 16) | (3 << 12), 0);
        assert_eq!(
            log.notification_kind(),
            Some(Notification::LogBufferStatus { core: 3 })
        );
        assert_eq!(Notification::ResourceEvent.payload_len(), 40);
        assert!(!Header::fw_config(0).is_notification());
        // A reply to a NOTIFICATION-typed request is not a notification.
        assert!(!Header::fw_ready(false).reply(0, 0).is_notification());
    }

    #[test]
    fn statuses() {
        assert_eq!(Status(2).class(), StatusClass::Unsupported);
        assert_eq!(Status(107).class(), StatusClass::Removed);
        assert_eq!(Status(150).class(), StatusClass::Busy);
        assert_eq!(Status(9).class(), StatusClass::Invalid);
        assert_eq!(
            std::format!("{}", Status(9)),
            "9 - Specified resource not found"
        );
        assert_eq!(std::format!("{}", Status(999)), "999 - Unknown");
    }

    #[test]
    fn fw_config_tuples() {
        let mut b = Vec::new();
        let mut t = |ty: u32, v: &[u8]| {
            b.extend_from_slice(&ty.to_le_bytes());
            b.extend_from_slice(&(v.len() as u32).to_le_bytes());
            b.extend_from_slice(v);
        };
        t(0, &[2, 0, 9, 0, 1, 0, 0x34, 0x12]);
        t(6, &4096u32.to_le_bytes());
        t(17, &0u32.to_le_bytes());
        t(99, &[1, 2, 3]);
        t(9, &16u32.to_le_bytes());
        let c = FwConfig::parse(&b);
        assert_eq!(
            c.version,
            Some(FwVersion {
                major: 2,
                minor: 9,
                hotfix: 1,
                build: 0x1234
            })
        );
        assert_eq!(c.dl_mailbox_bytes, Some(4096));
        assert_eq!(c.max_libs, Some(1));
        assert_eq!(c.max_pipelines, Some(16));
        // Truncated value: iteration stops.
        assert_eq!(Tuples::new(&b[..b.len() - 1]).count(), 4);
    }

    proptest! {
        #[test]
        fn reply_answers_its_request(p in any::<u32>(), e in any::<u32>(), s in 0u32..(1 << 24)) {
            let req = Header::new(p & !DIR.mask(), e);
            let rep = req.reply(s, 0);
            prop_assert!(rep.answers(req));
            prop_assert_eq!(rep.status(), Status(s));
            prop_assert_eq!(rep.ty(), req.ty());
            prop_assert_eq!(rep.target(), req.target());
            prop_assert!(!req.answers(req));
        }

        #[test]
        fn module_header_fields_roundtrip(id in any::<u16>(), inst in any::<u8>(), ty in 0u8..12) {
            let types = [ModuleType::InitInstance, ModuleType::ConfigGet, ModuleType::ConfigSet,
                ModuleType::LargeConfigGet, ModuleType::LargeConfigSet, ModuleType::Bind,
                ModuleType::Unbind, ModuleType::SetDx, ModuleType::SetD0ix,
                ModuleType::EnterModuleRestore, ModuleType::ExitModuleRestore,
                ModuleType::DeleteInstance];
            let h = Header::module(types[ty as usize], id, inst, 0);
            prop_assert_eq!(h.ty(), ty);
            prop_assert_eq!(h.target(), Target::Module);
            prop_assert_eq!(get(h.primary, MOD_ID), id as u32);
            prop_assert_eq!(get(h.primary, MOD_INSTANCE), inst as u32);
            prop_assert_eq!(h.primary & !MSG_MASK, 0);
            prop_assert!(!h.is_reply() && !h.is_notification());
        }

        #[test]
        fn tuples_never_overrun(bytes in proptest::collection::vec(any::<u8>(), 0..256)) {
            let mut seen = 0usize;
            for t in Tuples::new(&bytes) {
                seen += 8 + t.value.len();
            }
            prop_assert!(seen <= bytes.len());
        }
    }
}
