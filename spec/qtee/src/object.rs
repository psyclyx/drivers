//! Object identifiers, methods and monitor results.
use crate::{Error, Result};
/// Firmware service providing feature versions.
pub const FEATURE_VERSION: u32 = 2033;
/// Feature identifier for QTEE itself.
pub const FEATURE_QTEE_ID: u32 = 10;
/// Wire object identifier. Check the caller's own live object table
/// before accepting a value read from shared memory.
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq)]
#[repr(transparent)]
pub struct Object(pub u32);
/// Object namespace.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Role {
    /// No object passed.
    Null,
    /// Static trusted-world root.
    Root,
    /// Dynamic trusted-world handle.
    Remote,
    /// Non-secure object. The downstream ABI divides the local ID
    /// between a server and a 15-bit object index.
    Host {
        /// Server number, including the kernel's reserved servers.
        server: u16,
        /// Local object index.
        index: u16,
    },
}
impl Object {
    /// Absent reference.
    pub const NULL: Self = Self(0);
    /// Trusted-world root.
    pub const ROOT: Self = Self(1);
    /// Host kernel's primordial callback object.
    pub const KERNEL: Self = Self(1 << 31);
    /// Downstream memory region server.
    pub const REGION: u16 = 1;
    /// Downstream memory mapping server.
    pub const MAP: u16 = 2;
    /// First dynamically assigned callback server.
    pub const CALLBACK: u16 = 16;
    /// Encode a downstream non-secure identifier.
    pub const fn host(server: u16, index: u16) -> Result<Self> {
        if index > 0x7fff {
            return Err(Error::Object);
        }
        Ok(Self(0x8000_0000 | ((index as u32) << 16) | (server as u32)))
    }
    /// Whether the high bit designates a non-secure object.
    pub const fn local(self) -> bool {
        self.0 & (1 << 31) != 0
    }
    /// Decode the identity without granting or consuming a reference.
    pub const fn role(self) -> Role {
        match self.0 {
            0 => Role::Null,
            1 => Role::Root,
            v if self.local() => Role::Host {
                server: v as u16,
                index: ((v >> 16) & 0x7fff) as u16,
            },
            _ => Role::Remote,
        }
    }
}
/// Method number excluding the transport's reserved upper 16 bits.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
#[repr(transparent)]
pub struct Operation(pub u16);
impl Operation {
    /// Decrement the receiving object's reference count.
    pub const RELEASE: Self = Self(0xffff);
    /// Increment the receiving object's reference count.
    pub const RETAIN: Self = Self(0xfffe);
    /// Register a kernel client environment on the root object.
    pub const REGISTER: Self = Self(5);
    /// Open a service on the client environment.
    pub const OPEN: Self = Self(0);
    /// Map a registered memory region on the host kernel object.
    pub const MAP_REGION: Self = Self(0);
    /// Yield to the host scheduler.
    pub const YIELD: Self = Self(1);
    /// Request a bounded host sleep.
    pub const SLEEP: Self = Self(2);
    /// Feature version service query.
    pub const VERSION: Self = Self(0);
    /// Reference management operations are reserved on every object.
    pub const fn reference(self) -> bool {
        self.0 >= Self::RETAIN.0
    }
}
/// Signed per-operation return code, independent of transport status.
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq)]
#[repr(transparent)]
pub struct Status(pub i32);
impl Status {
    /// Success.
    pub const OK: Self = Self(0);
    /// Generic failure.
    pub const ERROR: Self = Self(1);
    /// Unknown request.
    pub const INVALID: Self = Self(2);
    /// Input too large.
    pub const SIZE_IN: Self = Self(3);
    /// Output too small.
    pub const SIZE_OUT: Self = Self(4);
    /// First user-defined service failure.
    pub const USER_BASE: Self = Self(10);
    /// Object no longer exists.
    pub const DEFUNCT: Self = Self(-90);
    /// Invoking thread must exit.
    pub const ABORT: Self = Self(-91);
    /// Invalid object context.
    pub const BAD_OBJECT: Self = Self(-92);
    /// Object table exhausted.
    pub const NO_SLOTS: Self = Self(-93);
    /// Excess arguments.
    pub const MAX_ARGS: Self = Self(-94);
    /// Excess buffer data.
    pub const MAX_DATA: Self = Self(-95);
    /// Request cannot be processed.
    pub const UNAVAILABLE: Self = Self(-96);
    /// Kernel allocation failed.
    pub const MEMORY: Self = Self(-97);
    /// Local method sent to remote object.
    pub const REMOTE: Self = Self(-98);
    /// Object busy.
    pub const BUSY: Self = Self(-99);
    /// Callback timeout.
    pub const TIMEOUT: Self = Self(-103);
    /// Return value denotes success.
    pub const fn success(self) -> bool {
        self.0 == 0
    }
}
/// Response to a direct invocation or callback submission.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Response {
    /// The original operation completed.
    Complete(Status),
    /// A callback request occupies the outbound buffer.
    Callback,
    /// QSEE listener assistance is required before continuing.
    Listener {
        /// Request is blocked behind another listener invocation.
        blocked: bool,
        /// Application or reentrant session discriminator.
        context: u32,
        /// Listener identifier.
        listener: u32,
    },
    /// QSEE failed the request at the service boundary.
    Failed(Status),
}
pub(crate) const fn low(word: u64) -> Result<u32> {
    if word <= u32::MAX as u64 || word >= 0xffff_ffff_8000_0000 {
        Ok(word as u32)
    } else {
        Err(Error::Result)
    }
}
impl Response {
    /// Interpret SCM service words a1 through a3.
    pub fn parse(words: [u64; 3]) -> Result<Self> {
        let ret = low(words[0])?;
        match ret {
            0 => Ok(Self::Complete(Status(low(words[1])?.cast_signed()))),
            1 | 2 => Ok(Self::Listener {
                blocked: ret == 2,
                context: low(words[1])?,
                listener: low(words[2])?,
            }),
            3 => Ok(Self::Callback),
            u32::MAX => Ok(Self::Failed(Status(low(words[1])?.cast_signed()))),
            _ => Err(Error::Result),
        }
    }
}
/// Feature-version service response.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Version(pub u32);
impl Version {
    /// Major feature version.
    pub const fn major(self) -> u8 {
        (self.0 >> 22) as u8
    }
    /// Minor feature version.
    pub const fn minor(self) -> u8 {
        (self.0 >> 12) as u8
    }
    /// Patch number.
    pub const fn patch(self) -> u16 {
        (self.0 & 0xfff) as u16
    }
}
/// Packed kernel map-region response.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Mapping {
    /// Physical base of a registered contiguous extent.
    pub base: u64,
    /// Number of authorized bytes.
    pub size: u64,
    /// Read, write and execute bits.
    pub permissions: u32,
}

impl Mapping {
    /// Size of the packed information fields, excluding any caller padding.
    pub const BYTES: usize = 20;
    fn validate(self) -> Result<Self> {
        if self.base == 0
            || self.size == 0
            || self.base.checked_add(self.size).is_none()
            || self.permissions == 0
            || self.permissions > 7
        {
            return Err(Error::Mapping);
        }
        Ok(self)
    }
    /// Serialize the address, length and permission mask.
    pub fn encode(self) -> Result<[u8; Self::BYTES]> {
        self.validate()?;
        let mut bytes = [0; Self::BYTES];
        bytes[..8].copy_from_slice(&self.base.to_le_bytes());
        bytes[8..16].copy_from_slice(&self.size.to_le_bytes());
        bytes[16..].copy_from_slice(&self.permissions.to_le_bytes());
        Ok(bytes)
    }
    /// Read the packed fields from a map-region output buffer.
    pub fn read(src: &(impl hw::ByteSource + ?Sized)) -> Result<Self> {
        if src.len() < Self::BYTES {
            return Err(Error::Length);
        }
        Self {
            base: src.u64_at(0),
            size: src.u64_at(8),
            permissions: src.u32_at(16),
        }
        .validate()
    }
}
