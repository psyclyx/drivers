//! Messages between the machines. linux: qti-smmu-proxy-msgq.h.
use crate::{Fault, Invalid, Result};
use hw::ByteSource;
/// Longest message of the queue. linux: GH_MSGQ_MAX_MSG_SIZE_BYTES.
pub const MESSAGE: usize = 240;
/// Longest request, with [`MACHINES`] machines.
pub const REQUEST: usize = 20 + 4 * MACHINES;
/// Machines in one request. Linux names one or two.
pub const MACHINES: usize = 4;
const HEADER: usize = 12;
const MAPPED: usize = HEADER + 16;
/// Generic failure of any request. linux: SMMU_PROXY_ERR_RESP.
pub const ERROR: u32 = 4;
/// Context bank by the number in `qti,smmu-proxy-cb-id`.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Bank(pub u32);
impl Bank {
    /// Camera.
    pub const CAMERA: Self = Self(0);
    /// Display.
    pub const DISPLAY: Self = Self(1);
    /// Vision engine.
    pub const EVA: Self = Self(2);
    /// Display rotator.
    pub const ROTATOR: Self = Self(3);
}
/// One machine that can use the memory.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Access {
    /// Machine number.
    pub vm: u16,
    /// Gunyah rights, 4 to read and 2 to write.
    pub rights: u8,
}
impl Access {
    /// The trusted user interface machine, to read and write.
    pub const TRUSTED: Self = Self {
        vm: 0x2d,
        rights: 6,
    };
    /// The manufacturer's machine, to read and write.
    pub const OEM: Self = Self {
        vm: 0x31,
        rights: 6,
    };
    /// The machines that the camera application of version 2.5 names. Its
    /// last number is 1 when there is an OEM machine too.
    /// linux: smmu_proxy_map.
    pub const fn for_camera(minor: u32) -> &'static [Self] {
        if minor == 1 {
            &[Self::TRUSTED, Self::OEM]
        } else {
            &[Self::TRUSTED]
        }
    }
}
/// What to do with the stream IDs of a context bank.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Direction {
    /// The trusted machine takes them.
    Acquire = 0,
    /// It gives them back.
    Release = 1,
}
/// A request to the trusted machine.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Request<'a> {
    /// Map a lent parcel.
    Map {
        /// Handle of the memory parcel.
        handle: u32,
        /// Where to map it.
        bank: Bank,
        /// Everyone the parcel was lent to.
        access: &'a [Access],
    },
    /// Remove a parcel from all context banks, zero and release it.
    Unmap {
        /// Handle of the memory parcel.
        handle: u32,
    },
    /// Move the stream IDs of a context bank.
    Switch {
        /// The bank.
        bank: Bank,
        /// Which way.
        direction: Direction,
    },
}
impl Request<'_> {
    const fn id(self) -> u32 {
        match self {
            Self::Map { .. } => 0,
            Self::Unmap { .. } => 2,
            Self::Switch { .. } => 5,
        }
    }
    /// Type of the matching response.
    #[must_use]
    pub const fn response(self) -> u32 {
        self.id() + 1
    }
    /// Compose the message and return its length.
    pub fn write(self, dst: &mut [u8; REQUEST]) -> Result<usize> {
        let mut put = |i: usize, v: u32| dst[i * 4..i * 4 + 4].copy_from_slice(&v.to_le_bytes());
        let n = match self {
            Self::Map {
                handle,
                bank,
                access,
            } => {
                if access.is_empty() || access.len() > MACHINES {
                    return Err(Invalid::Access.into());
                }
                put(2, handle);
                put(3, bank.0);
                put(4, access.len() as u32);
                for (i, a) in access.iter().enumerate() {
                    put(5 + i, u32::from(a.vm) | u32::from(a.rights) << 16);
                }
                20 + 4 * access.len()
            }
            Self::Unmap { handle } => {
                put(2, handle);
                12
            }
            Self::Switch { bank, direction } => {
                put(2, bank.0);
                put(3, direction as u32);
                16
            }
        };
        put(0, self.id());
        put(1, n as u32);
        Ok(n)
    }
}
/// Where the devices of a context bank see the memory.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Mapping {
    /// First address.
    pub address: u64,
    /// Length in bytes.
    pub len: u64,
}
/// A response as it came in.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Response {
    /// Message type.
    pub id: u32,
    /// Zero, or a Linux error code.
    pub status: i32,
    /// Present in a successful answer to a map request.
    pub mapping: Option<Mapping>,
}
impl Response {
    /// Decode one message.
    pub fn parse(raw: &[u8]) -> Result<Self> {
        if raw.len() < HEADER || raw.u32_at(4) as usize != raw.len() {
            return Err(Fault::Wire.into());
        }
        let (id, status) = (raw.u32_at(0), raw.u32_at(8).cast_signed());
        let mapping = if id == 1 && status == 0 {
            if raw.len() != MAPPED {
                return Err(Fault::Wire.into());
            }
            let wide = |i| u64::from(raw.u32_at(i)) | u64::from(raw.u32_at(i + 4)) << 32;
            let m = Mapping {
                address: wide(12),
                len: wide(20),
            };
            if m.len == 0 || m.address.checked_add(m.len).is_none() {
                return Err(Fault::Wire.into());
            }
            Some(m)
        } else {
            None
        };
        Ok(Self {
            id,
            status,
            mapping,
        })
    }
}
