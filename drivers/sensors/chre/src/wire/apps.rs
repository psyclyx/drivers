//! Nanoapp traffic, inventory, loading and unloading.
use super::{Item, Sequence, UNSPECIFIED_ENDPOINT, string, text};
use core::ffi::CStr;
use flatbuffers::{Builder, Field, Offset, Result, Table};

/// A message to or from a nanoapp.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Nanoapp<'a> {
    /// Nanoapp ID.
    pub app: u64,
    /// App-defined message number.
    pub kind: u32,
    /// Host endpoint ID.
    pub endpoint: u16,
    /// Application data.
    pub data: &'a [u8],
    /// Permissions covering the payload.
    pub message_permissions: u32,
    /// Grants or declarations covering the sender.
    pub permissions: u32,
    /// The message woke the host.
    pub woke_host: bool,
    /// Recipient should acknowledge.
    pub reliable: bool,
    /// Reliable message sequence number.
    pub sequence: u32,
}
impl<'a> Item<'a> for Nanoapp<'a> {
    fn read(t: Table<'a>) -> Result<Self> {
        Ok(Self {
            app: t.scalar(0, 0)?,
            kind: t.scalar(1, 0)?,
            endpoint: t.scalar(2, UNSPECIFIED_ENDPOINT)?,
            data: t.required_bytes(3)?,
            message_permissions: t.scalar(4, 0)?,
            permissions: t.scalar(5, 0)?,
            woke_host: t.scalar(6, false)?,
            reliable: t.scalar(7, false)?,
            sequence: t.scalar(8, 0)?,
        })
    }
    fn write(self, b: &mut Builder<'_>) -> Result<Offset> {
        let data = b.bytes(self.data)?;
        b.table(&[
            Field::U64(self.app).when(self.app != 0),
            Field::U32(self.kind).when(self.kind != 0),
            Field::U16(self.endpoint).when(self.endpoint != UNSPECIFIED_ENDPOINT),
            data.into(),
            Field::U32(self.message_permissions).when(self.message_permissions != 0),
            Field::U32(self.permissions).when(self.permissions != 0),
            Field::Bool(self.woke_host).when(self.woke_host),
            Field::Bool(self.reliable).when(self.reliable),
            Field::U32(self.sequence).when(self.sequence != 0),
        ])
    }
}

impl<'a> Nanoapp<'a> {
    /// Construct a regular host-to-nanoapp message for one endpoint.
    pub const fn new(app: u64, endpoint: u16, kind: u32, data: &'a [u8]) -> Self {
        Self {
            app,
            kind,
            endpoint,
            data,
            message_permissions: 0,
            permissions: 0,
            woke_host: false,
            reliable: false,
            sequence: 0,
        }
    }
    /// Check that a nanoapp's message permissions are covered by its
    /// declaration. The recipient must additionally enforce the caller's grants.
    pub const fn declared(self) -> bool {
        self.message_permissions & !self.permissions == 0
    }
}
/// One advertised nanoapp RPC interface.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Rpc {
    /// Stable RPC service identifier.
    pub id: u64,
    /// RPC interface version.
    pub version: u32,
}
impl<'a> Item<'a> for Rpc {
    fn read(t: Table<'a>) -> Result<Self> {
        Ok(Self {
            id: t.scalar(0, 0)?,
            version: t.scalar(1, 0)?,
        })
    }
    fn write(self, b: &mut Builder<'_>) -> Result<Offset> {
        b.table(&[
            Field::U64(self.id).when(self.id != 0),
            Field::U32(self.version).when(self.version != 0),
        ])
    }
}

/// One inventory entry.
#[derive(Clone, Copy, Debug)]
pub struct App<'a> {
    /// Nanoapp ID.
    pub id: u64,
    /// App version.
    pub version: u32,
    /// The nanoapp is enabled.
    pub enabled: bool,
    /// Preloaded system nanoapp.
    pub system: bool,
    /// Declared permissions.
    pub permissions: u32,
    /// RPC interfaces.
    pub rpc: Sequence<'a, Rpc>,
}
impl<'a> Item<'a> for App<'a> {
    fn read(t: Table<'a>) -> Result<Self> {
        Ok(Self {
            id: t.scalar(0, 0)?,
            version: t.scalar(1, 0)?,
            enabled: t.scalar(2, true)?,
            system: t.scalar(3, false)?,
            permissions: t.scalar(4, 0)?,
            rpc: Sequence::read(t, 5, false)?,
        })
    }
    fn write(self, b: &mut Builder<'_>) -> Result<Offset> {
        let rpc = self.rpc.write(b)?;
        b.table(&[
            Field::U64(self.id).when(self.id != 0),
            Field::U32(self.version).when(self.version != 0),
            Field::Bool(self.enabled).when(!self.enabled),
            Field::Bool(self.system).when(self.system),
            Field::U32(self.permissions).when(self.permissions != 0),
            rpc.into(),
        ])
    }
}

/// Load request for a file, a full binary or a fragment.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Load<'a> {
    /// Transaction identifier.
    pub transaction: u32,
    /// Nanoapp ID.
    pub app: u64,
    /// App version for the first fragment.
    pub version: u32,
    /// Target CHRE API version.
    pub target_api: u32,
    /// Binary data, empty for a file load.
    pub binary: &'a [u8],
    /// Zero for an unfragmented load, otherwise one-based.
    pub fragment: u32,
    /// Total binary size on the first fragment.
    pub total: u32,
    /// Optional firmware-side file name.
    pub file: Option<&'a CStr>,
    /// Nanoapp header flags.
    pub flags: u32,
    /// Acknowledge final placement before startup.
    pub early: bool,
}
impl<'a> Item<'a> for Load<'a> {
    fn read(t: Table<'a>) -> Result<Self> {
        Ok(Self {
            transaction: t.scalar(0, 0)?,
            app: t.scalar(1, 0)?,
            version: t.scalar(2, 0)?,
            target_api: t.scalar(3, 0)?,
            binary: t.required_bytes(4)?,
            fragment: t.scalar(5, 0)?,
            total: t.scalar(6, 0)?,
            file: string(t, 7)?,
            flags: t.scalar(8, 0)?,
            early: t.scalar(9, false)?,
        })
    }
    fn write(self, b: &mut Builder<'_>) -> Result<Offset> {
        let binary = b.bytes(self.binary)?;
        let file = text(b, self.file)?;
        b.table(&[
            Field::U32(self.transaction).when(self.transaction != 0),
            Field::U64(self.app).when(self.app != 0),
            Field::U32(self.version).when(self.version != 0),
            Field::U32(self.target_api).when(self.target_api != 0),
            binary.into(),
            Field::U32(self.fragment).when(self.fragment != 0),
            Field::U32(self.total).when(self.total != 0),
            file.into(),
            Field::U32(self.flags).when(self.flags != 0),
            Field::Bool(self.early).when(self.early),
        ])
    }
}

/// Load response.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct LoadResult {
    /// Transaction identifier.
    pub transaction: u32,
    /// Hub accepted this fragment.
    pub success: bool,
    /// Echoed one-based fragment, or zero for a whole file.
    pub fragment: u32,
}
impl<'a> Item<'a> for LoadResult {
    fn read(t: Table<'a>) -> Result<Self> {
        Ok(Self {
            transaction: t.scalar(0, 0)?,
            success: t.scalar(1, false)?,
            fragment: t.scalar(2, 0)?,
        })
    }
    fn write(self, b: &mut Builder<'_>) -> Result<Offset> {
        b.table(&[
            Field::U32(self.transaction).when(self.transaction != 0),
            Field::Bool(self.success).when(self.success),
            Field::U32(self.fragment).when(self.fragment != 0),
        ])
    }
}

/// Request to unload one application.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Unload {
    /// Transaction identifier.
    pub transaction: u32,
    /// Nanoapp ID.
    pub app: u64,
    /// Explicitly permit unloading a system application.
    pub allow_system: bool,
}
impl<'a> Item<'a> for Unload {
    fn read(t: Table<'a>) -> Result<Self> {
        Ok(Self {
            transaction: t.scalar(0, 0)?,
            app: t.scalar(1, 0)?,
            allow_system: t.scalar(2, false)?,
        })
    }
    fn write(self, b: &mut Builder<'_>) -> Result<Offset> {
        b.table(&[
            Field::U32(self.transaction).when(self.transaction != 0),
            Field::U64(self.app).when(self.app != 0),
            Field::Bool(self.allow_system).when(self.allow_system),
        ])
    }
}

/// Unload response.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct UnloadResult {
    /// Transaction identifier.
    pub transaction: u32,
    /// Hub unloaded the application.
    pub success: bool,
}
impl<'a> Item<'a> for UnloadResult {
    fn read(t: Table<'a>) -> Result<Self> {
        Ok(Self {
            transaction: t.scalar(0, 0)?,
            success: t.scalar(1, false)?,
        })
    }
    fn write(self, b: &mut Builder<'_>) -> Result<Offset> {
        b.table(&[
            Field::U32(self.transaction).when(self.transaction != 0),
            Field::Bool(self.success).when(self.success),
        ])
    }
}

/// Location of an application's token database.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Database {
    /// Running instance.
    pub instance: u32,
    /// Nanoapp ID.
    pub app: u64,
    /// Offset in bytes.
    pub offset: u32,
    /// Database length in bytes.
    pub size: u32,
}
impl<'a> Item<'a> for Database {
    fn read(t: Table<'a>) -> Result<Self> {
        Ok(Self {
            instance: t.scalar(0, 0)?,
            app: t.scalar(1, 0)?,
            offset: t.scalar(2, 0)?,
            size: t.scalar(3, 0)?,
        })
    }
    fn write(self, b: &mut Builder<'_>) -> Result<Offset> {
        b.table(&[
            Field::U32(self.instance).when(self.instance != 0),
            Field::U64(self.app).when(self.app != 0),
            Field::U32(self.offset).when(self.offset != 0),
            Field::U32(self.size).when(self.size != 0),
        ])
    }
}
