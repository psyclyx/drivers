//! QSEE application and listener protocol. Linux references:
//! drivers/misc/qseecom.c and include/soc/qcom/qseecom{_scm,i}.h.
use crate::{Buffer, Error, Result, object::low};

/// Alignment of kernel client commands and responses.
pub const ALIGN: u32 = 64;
/// Space for the complete NUL-terminated app name.
pub const NAME_BYTES: usize = 64;
/// Feature identifier for scatter/gather allowlists.
pub const FEATURE_ALLOWLIST: u32 = 15;
/// Four allowlist entries of two 32-bit fields each. Ordinary
/// kernel send and listener calls have no additional grants.
pub const TABLE_BYTES: u32 = 4 * 8;
/// Application identifier response type.
pub const APP_ID: u32 = 0xee01;
/// Listener identifier response type.
pub const LISTENER_ID: u32 = 0xee02;

/// Validate a length-delimited application name before copying it
/// into a zeroed `NAME_BYTES` region.
pub fn name(bytes: &[u8]) -> Result<u32> {
    if bytes.is_empty() || bytes.len() >= NAME_BYTES || bytes.contains(&0) {
        return Err(Error::Name);
    }
    Ok(bytes.len() as u32)
}

/// Pointer representation of the application or secure OS.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Width {
    /// Legacy OS and ELF32 applications.
    Bits32,
    /// OS 4.0 and newer, ELF64 applications.
    Bits64,
}
impl Width {
    /// The kernel checks the exclusive end as well as the base.
    pub const fn contains(self, base: u64, len: u64) -> bool {
        let Some(end) = base.checked_add(len) else {
            return false;
        };
        base != 0 && len != 0 && (matches!(self, Self::Bits64) || end <= u32::MAX as u64)
    }
}
/// Feature responses from INFO GET_FEATURE_VERSION.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Features {
    /// Operating system version, feature 10.
    pub os: u32,
    /// Scatter/gather allowlist version, feature 15.
    pub allowlist: u32,
}
impl Features {
    /// Physical address width of QSEE service arguments.
    pub const fn width(self) -> Width {
        if self.os >= 0x0100_0000 {
            Width::Bits64
        } else {
            Width::Bits32
        }
    }
    /// Allowlist version 1.0.0 and above use the extended ABI.
    pub const fn tables(self) -> bool {
        self.allowlist >= 1 << 22
    }
}
/// Validate an INFO feature result. Negative service errors are
/// never interpreted as a feature revision.
pub fn feature(word: u64) -> Result<u32> {
    let value = low(word)?;
    if value.cast_signed() < 0 {
        return Err(Error::Version);
    }
    Ok(value)
}
/// Kernel command and response wire lengths.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Format {
    /// Pad both lengths to 64 bytes as in QSEECOM_ALIGN.
    Padded,
    /// Report the exact lengths, reserving alignment between the buffers.
    Exact,
}
/// A contiguous request/response pair with disjoint aligned ranges.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Layout {
    request: u32,
    offset: u32,
    response: u32,
    total: u32,
}
/// Round a nonempty command length to the next kernel buffer boundary.
pub fn padded(len: u32) -> Result<u32> {
    if len == 0 {
        return Err(Error::Length);
    }
    len.checked_next_multiple_of(ALIGN).ok_or(Error::Length)
}
impl Layout {
    /// Compute a pair given unrounded lengths. `request` includes the
    /// application's leading 32-bit command ID.
    pub fn plan(format: Format, request: u32, response: u32) -> Result<Self> {
        if request < 4 {
            return Err(Error::Length);
        }
        let offset = padded(request)?;
        let rounded = padded(response)?;
        let total = offset.checked_add(rounded).ok_or(Error::Length)?;
        let (request, response) = match format {
            Format::Padded => (offset, rounded),
            Format::Exact => (request, response),
        };
        Ok(Self {
            request,
            offset,
            response,
            total,
        })
    }
    /// Request range passed to firmware.
    pub const fn request(self) -> Buffer {
        Buffer {
            offset: 0,
            size: self.request,
        }
    }
    /// Response range passed to firmware.
    pub const fn response(self) -> Buffer {
        Buffer {
            offset: self.offset,
            size: self.response,
        }
    }
    /// Total reserved bytes including both padding areas.
    pub const fn used(self) -> u32 {
        self.total
    }
}
/// Listener handoff shared by QSEE and SMCINVOKE.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Listener {
    /// A prior transaction is still using the listener.
    pub blocked: bool,
    /// Context to return when unblocking a reentrant request.
    pub context: u32,
    /// Requested service number.
    pub id: u32,
}
/// Secondary result registers a2 and a3.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Details {
    /// Usually a response type or an application-specific status.
    pub kind: u32,
    /// Result data.
    pub data: u32,
}
impl Details {
    /// Lookup requires an application response and a live ID. Some
    /// firmwares return an untyped ID after authenticating a new app.
    pub fn application(self, after_authentication: bool) -> Result<u32> {
        if self.data != 0 && (self.kind == APP_ID || (after_authentication && self.kind == 0)) {
            Ok(self.data)
        } else {
            Err(Error::Result)
        }
    }
}
/// Result of an application or listener service call.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Response {
    /// Service complete.
    Success(Details),
    /// Listener work or a continuation is required.
    Listener(Listener),
    /// Return the result to the suspended SMCINVOKE call.
    Callback,
    /// The secure service reported an error.
    Failure {
        /// Signed error value. Lookup uses -1 to signal an absent app.
        code: i32,
        /// Additional service-specific results.
        details: Details,
    },
}
impl Response {
    /// Decode SCM a1 through a3. These are service results after the
    /// transport has completed. The caller handles monitor busy separately.
    pub fn parse(words: [u64; 3]) -> Result<Self> {
        let result = low(words[0])?.cast_signed();
        if result == 3 {
            return Ok(Self::Callback);
        }
        let kind = low(words[1])?;
        let data = low(words[2])?;
        let details = Details { kind, data };
        match result {
            0 => Ok(Self::Success(details)),
            1 | 2 => Ok(Self::Listener(Listener {
                blocked: result == 2,
                context: kind,
                id: data,
            })),
            code if code < 0 => Ok(Self::Failure { code, details }),
            _ => Err(Error::Result),
        }
    }
}
