//! SLIMbus elemental addresses and byte-based element codes.
//!
//! linux: `include/linux/slimbus.h` slim_eaddr and
//! `drivers/slimbus/messaging.c` slim_val_inf_sanity, slim_slicesize.
use crate::{Invalid, Result};

/// Manager's reserved address.
pub const MANAGER: u8 = 0xff;
/// First offset past the end of either element space.
pub const END: u16 = 0xc00;
/// Lengths in ascending slice-code order.
pub const LENGTHS: [u8; 8] = [1, 2, 3, 4, 6, 8, 12, 16];

/// A 48-bit address in wire order, least significant byte first.
#[derive(Debug, Clone, Copy, PartialEq, Eq, PartialOrd, Ord, Hash)]
pub struct Elemental(pub [u8; 6]);
impl Elemental {
    /// Assemble the four identification fields.
    #[must_use]
    pub const fn new(manufacturer: u16, product: u16, device: u8, instance: u8) -> Self {
        let [m0, m1] = manufacturer.to_le_bytes();
        let [p0, p1] = product.to_le_bytes();
        Self([instance, device, p0, p1, m0, m1])
    }
    /// Manufacturer ID.
    #[must_use]
    pub const fn manufacturer(self) -> u16 {
        u16::from_le_bytes([self.0[4], self.0[5]])
    }
    /// Product code.
    #[must_use]
    pub const fn product(self) -> u16 {
        u16::from_le_bytes([self.0[2], self.0[3]])
    }
    /// Device index.
    #[must_use]
    pub const fn device(self) -> u8 {
        self.0[1]
    }
    /// Instance index.
    #[must_use]
    pub const fn instance(self) -> u8 {
        self.0[0]
    }
}

/// Unicast address valid for one enumeration.
#[derive(Debug, Clone, Copy, PartialEq, Eq, PartialOrd, Ord, Hash)]
pub struct Logical(u8);
impl Logical {
    /// Reject the manager's reserved address.
    pub fn new(address: u8) -> Result<Self> {
        if address == MANAGER {
            return Err(Invalid::Address.into());
        }
        Ok(Self(address))
    }
    /// Wire value.
    #[must_use]
    pub const fn get(self) -> u8 {
        self.0
    }
}

/// Check an entire transfer before touching the first byte.
pub fn range(offset: u16, bytes: usize) -> Result<()> {
    if bytes == 0 {
        return Err(Invalid::Length.into());
    }
    if bytes > usize::from(END.saturating_sub(offset)) {
        return Err(Invalid::Range.into());
    }
    Ok(())
}

/// Byte access. Bit-slice access uses a different encoding.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct Element(u16);
impl Element {
    /// Encode the exact length. Do not round up across register boundaries.
    pub fn new(offset: u16, bytes: usize) -> Result<Self> {
        range(offset, bytes)?;
        let index = LENGTHS
            .iter()
            .position(|&n| usize::from(n) == bytes)
            .ok_or(Invalid::Length)?;
        Ok(Self(offset << 4 | 8 | index as u16))
    }
    /// Check an incoming element code.
    pub fn decode(code: u16) -> Result<Self> {
        if code & 8 == 0 {
            return Err(Invalid::Code.into());
        }
        let element = Self(code);
        range(element.offset(), element.bytes())?;
        Ok(element)
    }
    /// Little-endian element code before serialization.
    #[must_use]
    pub const fn code(self) -> u16 {
        self.0
    }
    /// First byte.
    #[must_use]
    pub const fn offset(self) -> u16 {
        self.0 >> 4
    }
    /// Exact slice length.
    #[must_use]
    pub const fn bytes(self) -> usize {
        LENGTHS[(self.0 & 7) as usize] as usize
    }
}

/// Independent byte-addressed spaces.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum Space {
    /// Device-specific value elements.
    Value,
    /// Information elements, written with a clear mask.
    Information,
}

/// Core type request message codes.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
#[repr(u8)]
pub enum Operation {
    /// Read information.
    RequestInformation = 0x20,
    /// Read information and clear selected bits.
    RequestClearInformation = 0x21,
    /// Clear selected information bits.
    ClearInformation = 0x28,
    /// Read a value.
    RequestValue = 0x60,
    /// Read a value and replace it.
    RequestChangeValue = 0x61,
    /// Replace a value.
    ChangeValue = 0x68,
}
impl Operation {
    /// Decode the core message code of an element operation.
    pub fn decode(code: u8) -> Result<Self> {
        Ok(match code {
            0x20 => Self::RequestInformation,
            0x21 => Self::RequestClearInformation,
            0x28 => Self::ClearInformation,
            0x60 => Self::RequestValue,
            0x61 => Self::RequestChangeValue,
            0x68 => Self::ChangeValue,
            _ => return Err(Invalid::Code.into()),
        })
    }
    /// Which address space is affected.
    #[must_use]
    pub const fn space(self) -> Space {
        if self as u8 & 0x40 == 0 {
            Space::Information
        } else {
            Space::Value
        }
    }
    /// Expected core reply. Requests expecting a reply carry a transaction ID.
    #[must_use]
    pub const fn reply(self) -> Option<u8> {
        if self as u8 & 8 == 0 {
            Some((self as u8 & !1) | 4)
        } else {
            None
        }
    }
    /// Whether the request carries data after its element code.
    #[must_use]
    pub const fn writes(self) -> bool {
        self as u8 & 9 != 0
    }
}

/// One core element operation with correctly sized buffers.
#[derive(Debug)]
pub struct Access<'a> {
    element: Element,
    op: Operation,
    tx: &'a [u8],
    rx: Option<&'a mut [u8]>,
}
impl<'a> Access<'a> {
    /// Read one exact slice.
    pub fn read(space: Space, offset: u16, dst: &'a mut [u8]) -> Result<Self> {
        let op = match space {
            Space::Value => Operation::RequestValue,
            Space::Information => Operation::RequestInformation,
        };
        Ok(Self {
            element: Element::new(offset, dst.len())?,
            op,
            tx: &[],
            rx: Some(dst),
        })
    }
    /// Write a value or clear the indicated information bits.
    pub fn write(space: Space, offset: u16, src: &'a [u8]) -> Result<Self> {
        let op = match space {
            Space::Value => Operation::ChangeValue,
            Space::Information => Operation::ClearInformation,
        };
        Ok(Self {
            element: Element::new(offset, src.len())?,
            op,
            tx: src,
            rx: None,
        })
    }
    /// Read and modify one slice in a single bus operation.
    pub fn exchange(space: Space, offset: u16, src: &'a [u8], dst: &'a mut [u8]) -> Result<Self> {
        if src.len() != dst.len() {
            return Err(Invalid::Length.into());
        }
        let op = match space {
            Space::Value => Operation::RequestChangeValue,
            Space::Information => Operation::RequestClearInformation,
        };
        Ok(Self {
            element: Element::new(offset, src.len())?,
            op,
            tx: src,
            rx: Some(dst),
        })
    }
    /// Address and slice length.
    #[must_use]
    pub const fn element(&self) -> Element {
        self.element
    }
    /// Core request code.
    #[must_use]
    pub const fn operation(&self) -> Operation {
        self.op
    }
    /// Request data, empty for reads.
    #[must_use]
    pub const fn data(&self) -> &'a [u8] {
        self.tx
    }
    /// Caller-owned space for the exact response.
    #[must_use]
    pub fn response(&mut self) -> Option<&mut [u8]> {
        self.rx.as_deref_mut()
    }
}
